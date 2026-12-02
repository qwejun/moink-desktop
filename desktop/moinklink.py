"""
moinklink.py —— MoInk 设备层。

只干一件事：把「一帧图送到屏上」封装成一个不可分割的事务。

为什么必须是事务：ESP32-C3 的 USB 是 USB-Serial/JTAG，主机打开端口时
DTR/RTS 的抖动会把芯片复位一次。复位后 power_lock_boot() 判定 USB 供电、
把自锁脚 GPIO2 置 0 → MOS 断开 → 面板 VCC 断电。所以「先连上、再慢慢操作」
是不成立的：必须每次推送都重新走一遍「上电 → 配盲等 → 传帧 → 刷新」。

顺序错了的表现和接线断掉一模一样（总线全浮空、BUSY 恒高、怎么刷都不动），
以前在这上面浪费了很多时间，所以固化在这里，上层不要再自己拼。

对外只有 MoinkLink 一个类，push_frame() 一次完成全部动作。
"""
from __future__ import annotations

import struct
import time
from dataclasses import dataclass
from typing import Callable, Optional

import serial
from serial.tools import list_ports

# ESP32-C3 原生 USB-Serial/JTAG
USB_VID = 0x303A
USB_PID = 0x1001

PANEL_W, PANEL_H = 768, 552
PAYLOAD_LEN = (PANEL_W // 4) * PANEL_H          # 105984
FRAME_MAGIC = b"\xA5\x5A"

# 这块屏整屏刷新实测 15 s 左右，留余量。BUSY 线没接通时只能靠硬等，
# 接好之后可以改成按 BUSY 判据（本模块暂统一走盲等，稳定优先）。
BLIND_MS_DEFAULT = 18000

# 分块大小。固件侧的 RX FIFO 只有 64 字节，但轮询已经提到 200 µs 级，
# 实测 4096 字节/块最稳（≈145 KB/s）。再大没有收益，再小空转变多。
CHUNK = 4096


class MoinkError(RuntimeError):
    pass


@dataclass
class PortInfo:
    device: str
    desc: str
    is_moink: bool


def crc16_ccitt_false(data: bytes) -> int:
    """CRC-16/CCITT-FALSE，poly 0x1021，init 0xFFFF。黄金向量 b'123456789' -> 0x29B1。"""
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if (crc & 0x8000) else (crc << 1) & 0xFFFF
    return crc


def list_ports_all() -> list[PortInfo]:
    """列出所有串口，标出哪个是 ESP32-C3 原生 USB。"""
    out = []
    for p in list_ports.comports():
        is_moink = (p.vid == USB_VID and p.pid == USB_PID)
        out.append(PortInfo(p.device, p.description or "", is_moink))
    # 目标设备排前面
    out.sort(key=lambda x: (not x.is_moink, x.device))
    return out


def build_frame(payload: bytes, panel_id: int = 0,
                w: int = PANEL_W, h: int = PANEL_H) -> bytes:
    """16 字节大端头 + 2bpp 载荷。字段与固件 frame.h 逐项对齐。"""
    if len(payload) != (w // 4) * h:
        raise MoinkError("载荷长度 %d 与几何 %dx%d 不符" % (len(payload), w, h))
    hdr = struct.pack(">2sBBHHIHH", FRAME_MAGIC, 1, panel_id, w, h,
                      len(payload), crc16_ccitt_false(payload), 0)
    return hdr + payload


class MoinkLink:
    """一次连接 = 一次完整推送。close() 之后再 push 会重新打开端口。"""

    def __init__(self, port: str, baud: int = 115200):
        self.port = port
        self.baud = baud
        self.ser: Optional[serial.Serial] = None

    # ---------------------------------------------------------------- 底层

    def open(self, settle: float = 1.4) -> None:
        """打开端口。注意：这一步本身会让设备复位，settle 是等它起来。"""
        self.close()
        ser = serial.Serial(self.port, self.baud, timeout=0.2)
        # DTR/RTS 都放开，否则芯片会被按在复位/下载模式里
        ser.dtr = False
        ser.rts = False
        time.sleep(settle)
        ser.reset_input_buffer()
        self.ser = ser

    def close(self) -> None:
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None

    def __enter__(self):
        self.open()
        return self

    def __exit__(self, *a):
        self.close()

    def _require(self) -> serial.Serial:
        if self.ser is None:
            raise MoinkError("串口未打开")
        return self.ser

    def _drain(self, secs: float, until: tuple[str, ...] = ()) -> str:
        ser = self._require()
        t0 = time.time()
        buf = b""
        while time.time() - t0 < secs:
            buf += ser.read(8192)
            txt = buf.decode("utf-8", "replace")
            if until and any(k in txt for k in until):
                break
        return txt

    def cmd(self, text: str, wait: float = 1.5,
            until: tuple[str, ...] = ()) -> str:
        """发一条 !命令 并收回应答。"""
        ser = self._require()
        ser.reset_input_buffer()
        ser.write(b"!" + text.encode("utf-8") + b"\n")
        ser.flush()
        return self._drain(wait, until).replace("\r", "")

    # ---------------------------------------------------------------- 高层

    def ping(self) -> bool:
        return "PONG" in self.cmd("PING", 1.0, ("PONG", "ERR"))

    def status(self) -> dict:
        """读 !EPD 的引脚与画像信息。"""
        txt = self.cmd("EPD", 1.8)
        info = {}
        for line in txt.splitlines():
            line = line.strip()
            if not line.startswith("EPD:"):
                continue
            body = line[4:].strip()
            if "preset=" in body:
                for kv in body.split():
                    if "=" in kv:
                        k, v = kv.split("=", 1)
                        info[k] = v
            elif body.startswith("SCK="):
                for kv in body.split():
                    if "=" in kv:
                        k, v = kv.split("=", 1)
                        info[k] = v
            elif "busy" in body:
                info["busy_line"] = body
        return info

    def panel_power(self, on: bool = True) -> None:
        """强制驱动自锁脚。刷屏前必须开，否则面板没电。"""
        self.cmd("LOCK:%d" % (1 if on else 0), 0.8)

    def set_blind(self, ms: int = BLIND_MS_DEFAULT) -> None:
        """盲等：refresh 不看 BUSY，发完 0x12 死等 ms 毫秒。"""
        self.cmd("BLIND:%d" % ms, 0.9)

    def set_panel(self, which: int) -> str:
        """0 = A0（这块屏用这个），1 = A1。运行时生效，不重启。"""
        return self.cmd("PANEL:%d" % which, 1.2)

    def fill(self, code: int, wait: float = 60.0) -> bool:
        """固件内填满单色并刷新。0=黑 1=白 2=黄 3=红。用于自检。"""
        txt = self.cmd("FILL:%d" % code, wait, ("FILL:done", "FILL:ERR"))
        return "FILL:done r=0" in txt

    def push_frame(self, frame: bytes, blind_ms: int = BLIND_MS_DEFAULT,
                   progress: Optional[Callable[[float, str], None]] = None,
                   timeout: float = 120.0) -> None:
        """完整推送：上电 → 配盲等 → 传帧 → 刷新 → 校验。

        progress(0..1, 文字) 会被调用若干次，供 UI 更新。
        """
        ser = self.ser
        if ser is None:
            self.open()
            ser = self.ser

        def note(f: float, s: str):
            if progress:
                progress(f, s)

        note(0.02, "面板上电…")
        self.panel_power(True)
        time.sleep(0.15)

        note(0.05, "配置刷新窗口…")
        self.set_blind(blind_ms)

        # ---- 传帧（占整体进度 5% ~ 35%，实测 0.7 s 左右）----
        note(0.08, "传输中…")
        mv = memoryview(frame)
        total = len(mv)
        t0 = time.time()
        for off in range(0, total, CHUNK):
            ser.write(mv[off:off + CHUNK])
            done = min(off + CHUNK, total) / total
            note(0.08 + 0.27 * done, "传输中 %d%%" % int(done * 100))
        ser.flush()
        tx = time.time() - t0

        # ---- 刷新（占 35% ~ 98%，固件里硬等 blind_ms）----
        note(0.36, "刷新中（约 %.0f 秒）…" % (blind_ms / 1000.0))
        deadline = time.time() + timeout
        buf = b""
        while time.time() < deadline:
            buf += ser.read(8192)
            txt = buf.decode("utf-8", "replace")
            if "SF:OK" in txt or "SF:ERR" in txt:
                break
            # 用已过时间粗略推进进度：刷新占绝对大头
            frac = min(0.98, 0.36 + 0.62 * min(1.0, (time.time() - t0) / (blind_ms / 1000.0 + tx)))
            note(frac, "刷新中…")
            time.sleep(0.2)

        txt = buf.decode("utf-8", "replace")
        if "SF:OK" not in txt:
            tail = txt.strip().splitlines()[-3:]
            raise MoinkError("刷新未确认：%s" % (" | ".join(tail) if tail else "无应答"))
        note(1.0, "完成")
