"""给 moink 发一条串口命令，把设备回的原始文本打出来。

用法：
  python tools/moink_cmd.py COM6 PING
  python tools/moink_cmd.py COM6 EPD
  python tools/moink_cmd.py COM6 PROBE
  python tools/moink_cmd.py COM6 RSTSCAN
  python tools/moink_cmd.py COM6 BLINK:3      # GPIO3 打 2Hz 方波 15s，供万用表点线
  python tools/moink_cmd.py COM6 LEVEL:10     # 读一次电平
  python tools/moink_cmd.py COM6 GPIO:1       # 切预设并重启（0 默认 1 排线 2 整合板）
  python tools/moink_cmd.py COM6 SW:家里WiFi|密码

注意：打开端口时 DTR/RTS 必须都为 False，否则会把芯片按在复位/下载模式里。
"""
import sys
import time

import serial


def main():
    if len(sys.argv) < 3:
        print(__doc__)
        return 1

    port = sys.argv[1]
    cmd = " ".join(sys.argv[2:])
    wait = 20.0 if cmd.startswith(("BLINK", "RSTSCAN", "PROBE")) else 6.0

    ser = serial.Serial(port, 115200, timeout=0.2)
    ser.dtr = False
    ser.rts = False
    time.sleep(0.3)
    ser.reset_input_buffer()

    ser.write(b"!" + cmd.encode("utf-8", "replace") + b"\n")
    ser.flush()

    t0 = time.time()
    buf = b""
    while time.time() - t0 < wait:
        buf += ser.read(4096)
    ser.close()

    text = buf.decode("utf-8", "replace").replace("\r", "")
    for line in text.splitlines():
        line = line.strip()
        if line and "[hb]" not in line:
            print(line)
    return 0


if __name__ == "__main__":
    sys.exit(main())
