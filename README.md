# MoInk 桌面端

> 用 USB 数据线把图片推到 ESP32-C3 四色墨水屏。不连 WiFi、不用手机、不装 App。

给 [atunverse/moink](https://github.com/atunverse/moink) 这套硬件做的**桌面替代方案**。原项目的工作流是「手机连设备热点 → 浏览器选图 → 推送」，本仓库把这条链路挪到 PC 上：插上数据线，在桌面窗口里拖一张图进去，屏幕上就出现。同时在固件侧加了一条 USB 串口收帧通道，把整帧传输从 18 秒压到 0.7 秒。

目标硬件：**ESP32-C3 SuperMini + 华为拆机 JD79665AA（768×552，黑/白/黄/红四色）**。

![桌面端界面](docs/images/app.png)

*左侧是屏上真实观感预览（四色量化后的结果，不是原图），右侧是排布与抖动参数，底部一键推送 + 四色自检。*

---

## 特性

| 能力 | 说明 |
|---|---|
| USB 传图 | 走 ESP32-C3 原生 USB-Serial/JTAG，不依赖 WiFi 与宿主网络 |
| 145 KB/s 传输 | 106 KB 整帧 0.7 秒；原固件同链路是 6.4 KB/s（18 秒） |
| 桌面窗口 | PySide6 原生窗口，端口自动识别、拖放/粘贴、后台渲染不卡界面 |
| 屏上观感预览 | 按真实四色配色渲染，不是展示原图 |
| 铺满 / 完整 两种排布 | 铺满自动裁切，带取景位置滑块，界面实时显示裁切百分比 |
| 8 种抖动 | Floyd-Steinberg / Stucki / Jarvis / Burkes / Sierra Lite / Atkinson / Bayer 8×8 / 无 |
| 诊断命令 | `!PING` `!EPD` `!PROBE` `!LOCK` `!BLIND` `!FILL` 等，一条串口就能定位硬件问题 |
| 端口在线监控 | 设备掉线时下拉框描红并写明原因 |

## 这块屏的三个反直觉设计

调试时踩了很久，都在源码里，直接写出来省得重走：

1. **面板 VCC 挂在自锁 MOS 的漏极上，栅极是 GPIO2。** `power_lock_boot()` 判定 USB 供电时把 GPIO2 拉低 → MOS 断开 → **面板没电**。现象是「所有引脚浮空、发什么都没反应」，看起来像接线全断。固件已在刷屏前强制拉高并留 300 ms 爬升时间。
2. **打开串口会复位设备。** DTR/RTS 一抖，MCU 重启，GPIO2 归零，面板又断电。所以「先连上再慢慢发命令」不成立，一次推送必须是一个不可分割的会话。
3. **深睡会让 USB 口整个消失。** `0x07 0xA5` 之后面板所有输出高阻，打 RST 脉冲也叫不醒，必须断 VCC 再上电。固件已改为 USB 供电时永不空闲深睡。

## 硬件

| 件 | 说明 |
|---|---|
| 主控 | ESP32-C3 SuperMini（QFN32，4 MB Flash，原生 USB） |
| 屏幕 | 华为拆机 JD79665AA，768×552 四色墨水屏 |
| 接线 | 6 根信号线 + VCC + GND，见下表 |

### 接线表（固件默认档 `gpio_preset = 0`）

| 信号 | GPIO | 说明 |
|---|---|---|
| SCK | 4 | SPI 时钟 |
| MOSI (DIN) | 6 | SPI 数据 |
| CS | 7 | 片选 |
| DC | 1 | 数据/命令 |
| RST | 3 | 复位 |
| BUSY | 10 | 忙信号，**必须接**（不接只能靠盲等刷新） |
| VCC | 3V3 | 面板供电 |
| GND | GND | 共地 |

固件另有「排线」「整合板」两档预设，可在串口用 `!PANEL` / `!GPIO` 相关命令切换，或改 `settings`。所有信号引脚限定在 `GPIO0..10`（11..17 是片内 flash，18/19 是 USB-JTAG）。

## 快速开始

### 方式一：烧现成固件

从 [Releases](https://github.com/qwejun/moink-desktop/releases) 下载 `moink_merged.bin`（约 1 MB，已合并 bootloader + 分区表 + 固件），从 `0x0` 烧：

```bash
pip install esptool
esptool --chip esp32c3 -p COM6 -b 460800 write_flash 0x0 moink_merged.bin
```

进下载模式：按住 `BOOT` 键再点一下 `RST`，或插线瞬间按住 `BOOT`。

### 方式二：从源码编译

需要 [PlatformIO](https://platformio.org/) 与 ESP-IDF 6.1 工具链。

```bash
cd firmware
pio run -e moink                      # 编译
pio run -e moink -t upload --upload-port COM6
```

> `platformio.ini` 里锁定了 `toolchain-riscv32-esp@15.2.0`。ESP-IDF 6.1 的编译参数含 `-mtune=esp-base`，只有 GCC 15 认识这个 CPU 名；platform-espressif32 的默认主版本还是 14.2.0，用它编译会直接报 `cc1.exe: error: unknown cpu 'esp-base' for '-mtune'`。

实测编译结果：RAM 18.9%（61,948 / 327,680 B），Flash 64.9%（935,798 / 1,441,792 B）。

> `tools/pio_wrap.py` 是给挂了 MITM 代理的环境用的包装器（关证书校验 + 设读超时），正常网络不需要。

### 跑桌面端

```bash
cd desktop
pip install -r requirements.txt
python app.py
```

Windows 下直接双击 `desktop/启动（需装Python）.bat`。脚本会自动找 `py -3` / `python` / 常见安装路径，缺依赖会自己装 —— 系统 PATH 里的 `python` 常常只是应用商店占位符，直接写死 `python app.py` 会弹商店。

启动后：拖图进去（或 `Ctrl+V` 粘贴）→ 调旋转 / 排布 / 抖动 → 点「推送到屏幕」。单张约 19 秒（0.7 秒传输 + 18 秒刷屏）。

## 帧协议

16 字节头 + 2bpp 载荷，小端中的大端（网络序）：

```
struct.pack(">2sBBHHIHH",
    b"\xA5\x5A",   # 魔数
    1,             # 协议版本
    1,             # 载荷几何：1 = 768×552 2bpp
    768, 552,      # 宽 高
    len(payload),  # 105984
    crc,           # CRC-16/CCITT-FALSE，只算载荷
    0)             # 保留
```

载荷 105984 字节 = 768 × 552 × 2 bit / 8。每像素 2 bit，色码 `0` 黑 / `1` 白 / `2` 黄 / `3` 红。缓冲区行序与组序是 180° 翻转的，`desktop/pc_upload.py` 的 `pack_idx()` 负责这层映射。

## 性能

| 项目 | 数值 | 说明 |
|---|---|---|
| USB 传输 | 0.71 s / 106 KB（145 KB/s） | 瓶颈原是收包循环：USB-JTAG RX FIFO 只有 64 字节，主循环 10 ms 读一次 → 硬上限 6.4 KB/s。改为 200 µs 级轮询后解除 |
| 刷屏 | ~18 s | 整屏刷新物理下限，压不掉 |
| 图像量化 | 0.07 s（无抖动）/ 1.6 s（抖动） | 4 色抖动是逐像素循环 |

## 目录结构

```
moink-desktop/
├── desktop/              桌面程序
│   ├── app.py            主窗口：界面 + 渲染线程 + 推送线程
│   ├── moinklink.py      设备层：push_frame() 把上电→配盲等→传帧→刷新 合成一个事务
│   ├── pc_upload.py      图像链路：排布 → 色彩映射 → 量化 → 抖动 → 2bpp 打包
│   └── requirements.txt
├── firmware/             固件（基于 atunverse/moink 修改）
│   ├── src/
│   │   ├── serial_frame.c    ★ USB 串口收帧状态机 + 诊断命令（本项目新增）
│   │   ├── epd_drv.c         ★ 屏驱动（BUSY 上拉、刷屏前强制上电）
│   │   ├── power.c           ★ 供电门控（USB 供电禁深睡）
│   │   └── ...               上游其余模块
│   ├── platformio.ini
│   └── partitions.csv
├── tools/                串口命令行工具
│   ├── moink_cmd.py      发单条命令，如 `python tools/moink_cmd.py COM6 PING`
│   ├── preset_scan.py    三档引脚预设逐档实刷，用刷新时序判定实际接线
│   └── pio_wrap.py       代理环境下的 PlatformIO 包装器
└── docs/
    ├── 使用说明.md       接线、烧录、软件用法、故障排查
    └── 开发者说明.md     踩过的坑、协议细节、代码地图、排查顺序
```

## 排障

**屏幕一点反应都没有** —— 按这个顺序查，每步都能独立确认：

```
python tools/moink_cmd.py COM6 PING      # 有没有回 PONG，确认固件在跑
python tools/moink_cmd.py COM6 EPD       # 看 6 个引脚电平，全是 FLOATING 说明面板没电
python tools/moink_cmd.py COM6 LOCK:1    # 强制给面板上电，再看 EPD
python tools/moink_cmd.py COM6 FILL:3    # 固件内直接填满红色刷新，绕开 PC 端图像处理
```

`FILL:3` 之后整屏变红，说明 SPI、接线、供电、驱动全对，问题只可能在 PC 端图像链路或 BUSY。

**COM 口凭空消失** —— 深睡。断电重插。本仓库固件已禁止 USB 供电时深睡，但如果烧的是原版固件，空闲 180 秒必掉。

**屏幕刷成「中间一条」** —— 不是驱动问题。原版链路会把图 contain 进 552×768 竖版画布，横图转 90° 后就是左右白边。`pc_upload.py` 的 `fit_to_panel()` 已改为直接按 768×552 铺排。

**BUSY 恒高、refresh 在 0 ms 内返回** —— BUSY 线没接好。`epd_wait_busy()` 判据是「LOW = 忙」，浮空被上拉成高电平就会一次循环都不进，直接返回"成功"。可以先用 `!BLIND:<ms>` 盲等绕过去验证数据通路。

更多细节见 [`docs/开发者说明.md`](docs/开发者说明.md)。

## 已知限制

- 只有 **A0** 驱动档在这块屏上有效，A1（顺序寻址整屏直写）刷不动。
- 整屏刷新 18 秒，期间无法交互。想快只能先存 flash 图槽再批量刷。
- 旋转 `90°/270°` 是把画面转 90°，不是把屏幕变成竖的。竖看需要物理立起来 + 选铺满。
- 上游固件的 WiFi / 网页 / 图库轮播功能保留但未针对桌面流优化，`R1.4.0` 页面仍在固件里。

## 致谢

- [atunverse/moink](https://github.com/atunverse/moink) —— 原始固件、屏驱动基线、协议契约文档
- [Cropper.js](https://github.com/fengyuanchen/cropperjs)、[Pillow](https://python-pillow.org/)、[NumPy](https://numpy.org/)、[PySide6](https://doc.qt.io/qtforpython/)

## 许可证

MIT，见 [LICENSE](LICENSE)。固件部分源自上游（上游未声明许可证），修改同样以 MIT 发布。
