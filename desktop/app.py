"""
moink 桌面端 —— 选图、预览、一键推到墨水屏。

界面线程只做显示；渲染和串口各走自己的线程，鼠标不会卡。

关键约束（写死在 MoinkLink 里，这里只负责调用）：
  每次推送都必须是一个完整会话 —— 打开端口会复位设备、自锁脚归零、
  面板断电，所以「先连上再慢慢点」不成立。
"""
from __future__ import annotations

import os
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
# 渲染模块 pc_upload.py 与本文件同级，同目录永久优先；
# 找不到才回退到旧仓库结构（../moink/tools），仅开发时可能命中。
_ml_tools = HERE.parent / "moink" / "tools"
if _ml_tools.is_dir():
    sys.path.insert(0, str(_ml_tools))
sys.path.insert(0, str(HERE))          # 必须最后插入，保证本目录优先级最高

import numpy as np
from PIL import Image
import pc_upload as IMG                     # 渲染链路（warm_map/quantize/pack_idx）

import moinklink as ML

from PySide6.QtCore import Qt, QThread, QTimer, Signal
from PySide6.QtGui import QImage, QPixmap, QGuiApplication, QKeySequence, QShortcut
from PySide6.QtWidgets import (
    QApplication, QMainWindow, QWidget, QLabel, QPushButton, QComboBox,
    QVBoxLayout, QHBoxLayout, QGridLayout, QGroupBox, QFileDialog,
    QProgressBar, QPlainTextEdit, QSizePolicy, QFrame, QMessageBox,
    QRadioButton, QButtonGroup, QSpinBox, QCheckBox, QSlider,
)

PALETTE = np.array([[0, 0, 0], [255, 255, 255], [255, 216, 0], [204, 20, 20]], np.uint8)
COLOR_NAMES = {0: "黑", 1: "白", 2: "黄", 3: "红"}


# ------------------------------------------------------------------ 渲染线程

class RenderWorker(QThread):
    """把 PIL 图渲染成屏上观感 + 2bpp 载荷。"""

    done = Signal(object, object, str)      # QImage, payload, err

    def __init__(self, pil_img: Image.Image, cfg: dict):
        super().__init__()
        self.pil = pil_img
        self.cfg = cfg

    def run(self):
        try:
            canvas = IMG.fit_to_panel(self.pil, self.cfg)
            rgb = np.asarray(canvas, dtype=np.float32).reshape(-1, 3)
            mapped = IMG.warm_map(rgb, ML.PANEL_W, ML.PANEL_H, self.cfg)
            idx = IMG.quantize(mapped, ML.PANEL_W, ML.PANEL_H, self.cfg)
            payload = IMG.pack_idx(idx)

            rgb_out = np.ascontiguousarray(PALETTE[idx])
            h, w, _ = rgb_out.shape
            qimg = QImage(rgb_out.data, w, h, 3 * w, QImage.Format_RGB888).copy()
            self.done.emit(qimg, payload.tobytes(), "")
        except Exception as e:                       # 渲染失败不能让界面死掉
            self.done.emit(None, None, "%s: %s" % (type(e).__name__, e))


# ------------------------------------------------------------------ 推送线程

class PushWorker(QThread):
    progress = Signal(float, str)
    finished_ok = Signal(str)
    failed = Signal(str)

    def __init__(self, port: str, payload: bytes, blind_ms: int, panel_id: int = 0):
        super().__init__()
        self.port = port
        self.payload = payload
        self.blind_ms = blind_ms
        self.panel_id = panel_id

    def run(self):
        try:
            frame = ML.build_frame(self.payload, panel_id=self.panel_id)
            with ML.MoinkLink(self.port) as link:
                link.push_frame(frame, self.blind_ms,
                                lambda f, s: self.progress.emit(f, s))
            self.finished_ok.emit("已推送到屏幕")
        except Exception as e:
            self.failed.emit("%s: %s" % (type(e).__name__, e))


class QuickWorker(QThread):
    """自检类短命令：填色 / 查状态。"""

    finished_ok = Signal(str)
    failed = Signal(str)

    def __init__(self, port: str, action: str, arg=None):
        super().__init__()
        self.port = port
        self.action = action
        self.arg = arg

    def run(self):
        try:
            with ML.MoinkLink(self.port) as link:
                if self.action == "fill":
                    ok = link.fill(int(self.arg), wait=60)
                    self.finished_ok.emit("填色完成" if ok else "填色失败")
                elif self.action == "status":
                    st = link.status()
                    txt = " | ".join("%s=%s" % (k, v) for k, v in st.items())
                    self.finished_ok.emit(txt)
                else:
                    self.finished_ok.emit(link.cmd(self.action, 3.0).strip())
        except Exception as e:
            self.failed.emit("%s: %s" % (type(e).__name__, e))


# ------------------------------------------------------------------ 主窗口

class MainWindow(QMainWindow):
    def __init__(self):
        super().__init__()
        self.setWindowTitle("MoInk 桌面端 — 768×552 四色墨水屏")
        self.resize(1180, 800)

        self.pil: Image.Image | None = None
        self.payload: bytes | None = None
        self.preview_qimg: QImage | None = None
        self.render_worker: RenderWorker | None = None
        self.push_worker: PushWorker | None = None
        self.quick_worker: QuickWorker | None = None
        self.spin_value = 0
        self._last_ports: list[str] = []

        self._build_ui()
        self._refresh_ports()

        self.debounce = QTimer(self)
        self.debounce.setSingleShot(True)
        self.debounce.setInterval(260)
        self.debounce.timeout.connect(self._do_render)

        # 端口在线监控：设备空闲进深睡会让 USB-Serial/JTAG 整个断电，
        # 主机侧看到的是「COM 口凭空消失」，和拔线一模一样。
        # 每 3 秒静默复查，掉了立刻在日志里说清楚，别让人以为程序坏了。
        self.port_timer = QTimer(self)
        self.port_timer.setInterval(3000)
        self.port_timer.timeout.connect(self._poll_ports)
        self.port_timer.start()

        QShortcut(QKeySequence("Ctrl+V"), self, self._paste_clipboard)

    # -------------------------------------------------------------- 界面

    def _build_ui(self):
        central = QWidget()
        self.setCentralWidget(central)
        root = QVBoxLayout(central)
        root.setContentsMargins(14, 12, 14, 12)
        root.setSpacing(10)

        root.addLayout(self._build_toolbar())

        mid = QHBoxLayout()
        mid.setSpacing(12)
        mid.addWidget(self._build_preview(), 1)
        mid.addWidget(self._build_controls(), 0)
        root.addLayout(mid, 1)

        root.addWidget(self._build_bottom())

    def _build_toolbar(self) -> QHBoxLayout:
        bar = QHBoxLayout()
        bar.setSpacing(8)

        bar.addWidget(QLabel("设备端口"))
        self.cb_port = QComboBox()
        self.cb_port.setMinimumWidth(260)
        bar.addWidget(self.cb_port)

        btn_scan = QPushButton("刷新")
        btn_scan.clicked.connect(self._refresh_ports)
        bar.addWidget(btn_scan)

        self.btn_status = QPushButton("检测")
        self.btn_status.clicked.connect(self._on_status)
        bar.addWidget(self.btn_status)

        self.lbl_dev = QLabel("未连接")
        self.lbl_dev.setStyleSheet("color:#666;")
        bar.addWidget(self.lbl_dev)

        bar.addStretch(1)
        self.lbl_geom = QLabel("面板 768 × 552 · 四色（黑/白/黄/红）")
        self.lbl_geom.setStyleSheet("color:#888;")
        bar.addWidget(self.lbl_geom)
        return bar

    def _build_preview(self) -> QWidget:
        box = QGroupBox("屏上效果预览")
        lay = QVBoxLayout(box)
        lay.setContentsMargins(10, 14, 10, 10)

        self.lbl_preview = QLabel("把图片拖到这里\n或点右侧「选择图片」\n（也支持 Ctrl+V 粘贴）")
        self.lbl_preview.setAlignment(Qt.AlignCenter)
        self.lbl_preview.setMinimumSize(640, 460)
        self.lbl_preview.setStyleSheet(
            "border:1px solid #d8d8d8; border-radius:6px;"
            "background:#fafafa; color:#999; font-size:14px;")
        self.lbl_preview.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        lay.addWidget(self.lbl_preview, 1)

        self.lbl_hint = QLabel(" ")
        self.lbl_hint.setStyleSheet("color:#888; font-size:12px;")
        lay.addWidget(self.lbl_hint)
        return box

    def _build_controls(self) -> QWidget:
        panel = QWidget()
        panel.setFixedWidth(310)
        lay = QVBoxLayout(panel)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(10)

        # --- 图片 ---
        g1 = QGroupBox("图片")
        v1 = QVBoxLayout(g1)
        btn_pick = QPushButton("选择图片…")
        btn_pick.setMinimumHeight(34)
        btn_pick.clicked.connect(self._pick_file)
        v1.addWidget(btn_pick)
        self.lbl_file = QLabel("未选择")
        self.lbl_file.setWordWrap(True)
        self.lbl_file.setStyleSheet("color:#777; font-size:12px;")
        v1.addWidget(self.lbl_file)

        rot_row = QHBoxLayout()
        rot_row.addWidget(QLabel("旋转"))
        self.cb_rot = QComboBox()
        for t in ("0°（横看）", "90°（竖看）", "180°（倒着看）", "270°（竖看，反方向）", "自动"):
            self.cb_rot.addItem(t)
        self.cb_rot.setCurrentIndex(4)
        self.cb_rot.currentIndexChanged.connect(self._schedule_render)
        rot_row.addWidget(self.cb_rot, 1)
        v1.addLayout(rot_row)
        lay.addWidget(g1)

        # --- 排布 ---
        g2 = QGroupBox("排布")
        v2 = QVBoxLayout(g2)
        self.rb_cover = QRadioButton("铺满屏幕（推荐，裁掉超出部分）")
        self.rb_contain = QRadioButton("完整显示（全图不裁，留白）")
        self.rb_cover.setChecked(True)          # 默认铺满：用户直觉就是要满屏
        bg = QButtonGroup(self)
        bg.addButton(self.rb_cover)
        bg.addButton(self.rb_contain)
        self.rb_cover.toggled.connect(self._schedule_render)
        self.rb_contain.toggled.connect(self._schedule_render)
        v2.addWidget(self.rb_cover)
        v2.addWidget(self.rb_contain)

        # 取景位置：屏幕是 768×552 的横屏，任何非 1.39:1 的图铺满都必然要裁掉
        # 上边或下边。默认居中裁，竖构图的半身像经常把头顶砍掉，得能自己挪。
        row_ay = QHBoxLayout()
        row_ay.addWidget(QLabel("取景位置"))
        self.sl_anchor = QSlider(Qt.Horizontal)
        self.sl_anchor.setRange(0, 100)
        self.sl_anchor.setValue(50)
        self.sl_anchor.setToolTip("往左=保留画面上部（人脸），往右=保留下部")
        self.sl_anchor.valueChanged.connect(self._schedule_render)
        row_ay.addWidget(self.sl_anchor, 1)
        self.lbl_anchor = QLabel("居中")
        self.lbl_anchor.setMinimumWidth(46)
        self.lbl_anchor.setStyleSheet("color:#666; font-size:12px;")
        row_ay.addWidget(self.lbl_anchor)
        v2.addLayout(row_ay)

        self.lbl_ratio = QLabel("")
        self.lbl_ratio.setWordWrap(True)
        self.lbl_ratio.setStyleSheet("color:#888; font-size:11px;")
        v2.addWidget(self.lbl_ratio)
        lay.addWidget(g2)

        # --- 画质 ---
        g3 = QGroupBox("色彩与抖动")
        v3 = QVBoxLayout(g3)
        row_d = QHBoxLayout()
        row_d.addWidget(QLabel("抖动算法"))
        self.cb_dither = QComboBox()
        self.cb_dither.addItems(["误差扩散（细腻）", "无（纯色块）", "有序（规则网点）"])
        self.cb_dither.currentIndexChanged.connect(self._schedule_render)
        row_d.addWidget(self.cb_dither, 1)
        v3.addLayout(row_d)

        row_s = QHBoxLayout()
        row_s.addWidget(QLabel("饱和度"))
        self.sl_sat = QSpinBox()
        self.sl_sat.setRange(0, 200)
        self.sl_sat.setValue(100)
        self.sl_sat.setSuffix(" %")
        self.sl_sat.valueChanged.connect(self._schedule_render)
        row_s.addWidget(self.sl_sat, 1)
        v3.addLayout(row_s)

        row_b = QHBoxLayout()
        row_b.addWidget(QLabel("亮度"))
        self.sl_bri = QSpinBox()
        self.sl_bri.setRange(-40, 40)
        self.sl_bri.setValue(0)
        self.sl_bri.valueChanged.connect(self._schedule_render)
        row_b.addWidget(self.sl_bri, 1)
        v3.addLayout(row_b)
        lay.addWidget(g3)

        # --- 推送 ---
        g4 = QGroupBox("推送")
        v4 = QVBoxLayout(g4)
        row_t = QHBoxLayout()
        row_t.addWidget(QLabel("刷新等待"))
        self.sp_blind = QSpinBox()
        self.sp_blind.setRange(8000, 40000)
        self.sp_blind.setSingleStep(1000)
        self.sp_blind.setValue(ML.BLIND_MS_DEFAULT)
        self.sp_blind.setSuffix(" ms")
        row_t.addWidget(self.sp_blind, 1)
        v4.addLayout(row_t)
        self.chk_auto = QCheckBox("推送完成后自动关闭端口")
        self.chk_auto.setChecked(True)
        v4.addWidget(self.chk_auto)
        lay.addWidget(g4)

        lay.addStretch(1)
        return panel

    def _build_bottom(self) -> QWidget:
        box = QWidget()
        lay = QVBoxLayout(box)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(6)

        prog_row = QHBoxLayout()
        self.progress = QProgressBar()
        self.progress.setRange(0, 1000)
        self.progress.setValue(0)
        self.progress.setTextVisible(True)
        self.progress.setFormat("待命")
        prog_row.addWidget(self.progress, 1)
        lay.addLayout(prog_row)

        btn_row = QHBoxLayout()
        btn_row.setSpacing(8)

        self.btn_push = QPushButton("推送到屏幕")
        self.btn_push.setMinimumHeight(44)
        self.btn_push.setStyleSheet(
            "QPushButton{background:#1a6dd4;color:#fff;border:none;border-radius:6px;"
            "font-size:15px;font-weight:600;}"
            "QPushButton:hover{background:#1560bd;}"
            "QPushButton:disabled{background:#c2c2c2;}")
        self.btn_push.clicked.connect(self._on_push)
        btn_row.addWidget(self.btn_push, 2)

        for name, code in (("全红", 3), ("全白", 1), ("全黑", 0), ("全黄", 2)):
            b = QPushButton(name)
            b.setMinimumHeight(44)
            b.clicked.connect(lambda _=False, c=code: self._on_fill(c))
            btn_row.addWidget(b)
        lay.addLayout(btn_row)

        self.log = QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumHeight(110)
        self.log.setStyleSheet(
            "font-family:Consolas,'Courier New',monospace; font-size:12px;"
            "background:#fbfbfb; border:1px solid #e0e0e0; border-radius:4px;")
        lay.addWidget(self.log)
        return box

    # -------------------------------------------------------------- 行为

    def _log(self, s: str):
        self.log.appendPlainText(s)

    def _poll_ports(self):
        """定时复查端口，仅在集合发生变化时才动界面（避免每次清空重建）。"""
        cur = [p.device for p in ML.list_ports_all()]
        if cur == self._last_ports:
            return
        gone = [d for d in self._last_ports if d not in cur]
        self._refresh_ports(quiet=True)
        if gone:
            self._log("⚠ %s 已离线 —— 设备在空闲时进了深睡（USB 外设整体掉电），"
                      "或者 USB 线松了。拔插一次 USB 就能恢复。" % "、".join(gone))
            self._set_port_hint("设备离线，拔插 USB")
        elif cur:
            self._log("✔ 检测到设备：%s" % "、".join(cur))
            self._set_port_hint("")

    def _set_port_hint(self, text: str):
        """端口下拉框描边提示：有文字=红色告警，空=恢复正常。"""
        if text:
            self.cb_port.setStyleSheet("QComboBox{border:1px solid #d33;background:#fff2f2}")
            self.cb_port.setToolTip(text)
        else:
            self.cb_port.setStyleSheet("")
            self.cb_port.setToolTip("")

    def _refresh_ports(self, quiet: bool = False):
        keep = self.cb_port.currentData()
        self.cb_port.blockSignals(True)
        self.cb_port.clear()
        ports = ML.list_ports_all()
        for p in ports:
            label = "%s  —  %s%s" % (p.device, p.desc or "未知设备",
                                     "   [ESP32-C3]" if p.is_moink else "")
            self.cb_port.addItem(label, p.device)
        if not ports:
            self.cb_port.addItem("（未发现串口 —— 拔插一次 USB）", "")
        # 重建后把原选择恢复回去，否则定时刷新会把用户选的端口冲掉
        if keep:
            idx = self.cb_port.findData(keep)
            if idx >= 0:
                self.cb_port.setCurrentIndex(idx)
        self.cb_port.blockSignals(False)
        self._last_ports = [p.device for p in ports]
        if not quiet:
            self._log("发现 %d 个串口" % len(ports))

    def _cur_port(self) -> str:
        data = self.cb_port.currentData()
        if not data:
            QMessageBox.warning(self, "没有设备", "没检测到串口，请确认 USB 线已插好、且不是纯充电线。")
        return data or ""

    def _pick_file(self):
        path, _ = QFileDialog.getOpenFileName(
            self, "选择图片", "",
            "图片 (*.png *.jpg *.jpeg *.bmp *.webp *.gif *.tif *.tiff)")
        if not path:
            return
        self._load_path(path)

    def _load_path(self, path: str):
        try:
            im = IMG.load_image(path)
        except Exception as e:
            QMessageBox.critical(self, "打不开图片", str(e))
            return
        self.pil = im
        self.lbl_file.setText("%s\n%d × %d" % (os.path.basename(path), im.width, im.height))
        self._log("载入 %s (%dx%d)" % (os.path.basename(path), im.width, im.height))
        self._schedule_render()

    def _paste_clipboard(self):
        cb = QGuiApplication.clipboard()
        img = cb.image()
        if not img.isNull():
            qimg = img.convertToFormat(QImage.Format_RGB888)
            w, h = qimg.width(), qimg.height()
            ptr = qimg.constBits()
            arr = np.frombuffer(ptr, np.uint8).reshape(h, qimg.bytesPerLine())[:, :w * 3]
            self.pil = Image.fromarray(arr.reshape(h, w, 3).copy(), "RGB")
            self.lbl_file.setText("来自剪贴板 %d × %d" % (w, h))
            self._log("粘贴剪贴板图片 %dx%d" % (w, h))
            self._schedule_render()
            return
        mime = cb.mimeData()
        if mime.hasUrls():
            for u in mime.urls():
                if u.isLocalFile():
                    self._load_path(u.toLocalFile())
                    return
        self._log("剪贴板里没有图片")

    def dragEnterEvent(self, e):
        if e.mimeData().hasUrls() or e.mimeData().hasImage():
            e.acceptProposedAction()

    def dropEvent(self, e):
        md = e.mimeData()
        if md.hasUrls():
            for u in md.urls():
                if u.isLocalFile():
                    self._load_path(u.toLocalFile())
                    return
        elif md.hasImage():
            self._paste_clipboard()

    def _auto_rotate(self, im: Image.Image) -> Image.Image:
        """图片朝向和面板不一致时转一下，省得用户每次手动点。"""
        idx = self.cb_rot.currentIndex()
        if idx == 4:
            land = im.width >= im.height
            if land:
                return im
            return im.rotate(-90, expand=True)
        ang = (0, 90, 180, 270)[idx]
        return im.rotate(ang, expand=True) if ang else im

    def _make_cfg(self) -> dict:
        dither = ("fs", "none", "ordered")[self.cb_dither.currentIndex()]
        return IMG.cfg_from_request({
            "dither": dither,
            "mode": "natural",
            "fit": "cover" if self.rb_cover.isChecked() else "contain",
            "anchor_x": 0.5,
            "anchor_y": self.sl_anchor.value() / 100.0,
            "border": 0.0,
            "polaroid": False,
            "saturation": self.sl_sat.value() / 100.0,
            "brightness": float(self.sl_bri.value()),
            "autoLevels": 1,
        })

    def _update_layout_hint(self, im: Image.Image):
        """把「铺满会裁掉多少」算出来写在界面上，别让人靠猜。

        屏幕是 768×552（1.39:1）的横屏。任何不是这个比例的图，铺满就必然
        裁掉一条边，完整显示就必然留白 —— 这是几何决定的，不是软件偷懒。
        把具体百分比摆出来，用户一眼就知道自己该选哪个模式。
        """
        iw, ih = im.size
        W, H = ML.PANEL_W, ML.PANEL_H
        r_img = iw / ih
        r_scr = W / H

        if self.rb_cover.isChecked():
            s = max(W / iw, H / ih)
            nw, nh = iw * s, ih * s
            cut_x = max(0.0, 1.0 - W / nw)
            cut_y = max(0.0, 1.0 - H / nh)
            if cut_x > 0.001:
                txt = "铺满将裁掉左右各 %.0f%%" % (cut_x * 50)
            elif cut_y > 0.001:
                txt = "铺满将裁掉上下共 %.0f%%（用「取景位置」调裁哪边）" % (cut_y * 100)
            else:
                txt = "比例刚好，铺满无损"
        else:
            s = min(W / iw, H / ih)
            nw, nh = iw * s, ih * s
            side = (1.0 - nw / W) * 50 if nw < W else (1.0 - nh / H) * 50
            txt = "完整显示：%s留白 %.0f%%" % ("左右各" if nw < W else "上下各", max(0.0, side))

        self.lbl_ratio.setText("原图 %d×%d（%.2f:1） · 屏幕 %d×%d（1.39:1）\n%s"
                               % (iw, ih, r_img, W, H, txt))

        v = self.sl_anchor.value()
        self.lbl_anchor.setText("保留上部" if v < 16 else "偏上" if v < 43 else
                                "居中" if v <= 57 else "偏下" if v <= 84 else "保留下部")

    def _schedule_render(self, *_):
        if self.pil is None:
            return
        self._update_layout_hint(self._auto_rotate(self.pil))
        self.debounce.start()

    def _do_render(self):
        if self.pil is None:
            return
        im = self._auto_rotate(self.pil)
        cfg = self._make_cfg()
        self.lbl_hint.setText("渲染中…")
        w = RenderWorker(im, cfg)
        w.done.connect(self._on_rendered)
        self.render_worker = w
        w.start()

    def _on_rendered(self, qimg, payload, err):
        if err:
            self.lbl_hint.setText("渲染失败：" + err)
            self._log("渲染失败 " + err)
            return
        self.preview_qimg = qimg
        self.payload = payload
        pm = QPixmap.fromImage(qimg).scaled(
            self.lbl_preview.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation)
        self.lbl_preview.setPixmap(pm)
        self.lbl_hint.setText("已就绪 · %d × %d · 载荷 %d 字节"
                             % (qimg.width(), qimg.height(), len(payload)))

    def resizeEvent(self, e):
        super().resizeEvent(e)
        if self.preview_qimg is not None:
            pm = QPixmap.fromImage(self.preview_qimg).scaled(
                self.lbl_preview.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation)
            self.lbl_preview.setPixmap(pm)

    def _busy(self, on: bool):
        self.btn_push.setEnabled(not on)
        self.btn_status.setEnabled(not on)
        self.btn_push.setText("推送中…" if on else "推送到屏幕")

    def _on_push(self):
        port = self._cur_port()
        if not port:
            return
        if self.payload is None:
            QMessageBox.information(self, "还没有图片", "先选一张图片，等预览出来再推送。")
            return
        if self.push_worker and self.push_worker.isRunning():
            return

        self._busy(True)
        self.progress.setValue(0)
        self._log("--- 开始推送 %s ---" % port)

        w = PushWorker(port, self.payload, self.sp_blind.value())
        w.progress.connect(self._on_progress)
        w.finished_ok.connect(self._on_push_ok)
        w.failed.connect(self._on_push_err)
        self.push_worker = w
        w.start()

    def _on_progress(self, frac: float, text: str):
        self.progress.setValue(int(max(0.0, min(1.0, frac)) * 1000))
        self.progress.setFormat("%s  %d%%" % (text, int(frac * 100)))

    def _on_push_ok(self, msg: str):
        self._busy(False)
        self.progress.setValue(1000)
        self.progress.setFormat("完成")
        self._log("✓ " + msg)
        self.lbl_dev.setText("上次推送成功")
        self.lbl_dev.setStyleSheet("color:#1a8f3c;")

    def _on_push_err(self, msg: str):
        self._busy(False)
        self.progress.setValue(0)
        self.progress.setFormat("失败")
        self._log("✗ " + msg)
        self.lbl_dev.setText("推送失败")
        self.lbl_dev.setStyleSheet("color:#c0392b;")

    def _on_fill(self, code: int):
        port = self._cur_port()
        if not port:
            return
        if self.quick_worker and self.quick_worker.isRunning():
            return
        self._busy(True)
        self.progress.setFormat("正在填%s…" % COLOR_NAMES[code])
        self._log("--- 自检：整屏%s ---" % COLOR_NAMES[code])

        w = QuickWorker(port, "fill", code)
        w.finished_ok.connect(lambda m: (self._busy(False),
                                         self.progress.setFormat("完成"),
                                         self._log("✓ " + m)))
        w.failed.connect(lambda m: (self._busy(False),
                                    self.progress.setFormat("失败"),
                                    self._log("✗ " + m)))
        self.quick_worker = w
        w.start()

    def _on_status(self):
        port = self._cur_port()
        if not port:
            return
        if self.quick_worker and self.quick_worker.isRunning():
            return
        w = QuickWorker(port, "status")
        w.finished_ok.connect(lambda m: self._log("设备：" + m))
        w.failed.connect(lambda m: self._log("检测失败：" + m))
        self.quick_worker = w
        w.start()


def main():
    app = QApplication(sys.argv)
    app.setApplicationName("MoInk")
    win = MainWindow()
    win.show()
    return app.exec()


if __name__ == "__main__":
    sys.exit(main())
