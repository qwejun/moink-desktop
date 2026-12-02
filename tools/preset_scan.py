"""逐档 GPIO 预设跑一次真实刷屏，用刷新时序判定实际接线。

判据（来自 epd_drv.c）：
  · 面板正常：epd_refresh() 发 0x12 后 BUSY 被拉低，等它释放要 ~15 s
  · 面板不在总线：0x12 之后 BUSY 一直是高，refresh 在 0 ms 内返回

用法：python tools/preset_scan.py COM6
"""
import sys
import time
from pathlib import Path

import serial

# pc_upload.py 在 ../desktop/，按脚本位置定位，不依赖当前工作目录
_HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(_HERE.parent / "desktop"))
import pc_upload as M  # noqa: E402
from PIL import Image  # noqa: E402


def read_for(ser, secs):
    t0 = time.time()
    buf = b""
    while time.time() - t0 < secs:
        buf += ser.read(4096)
    return buf.decode("utf-8", "replace")


def send_cmd(ser, cmd, wait=6.0):
    ser.reset_input_buffer()
    ser.write(b"!" + cmd.encode() + b"\n")
    ser.flush()
    return read_for(ser, wait)


def send_frame(ser, frame, chunk=64, gap=0.011, wait_s=90):
    ser.reset_input_buffer()
    mv = memoryview(frame)
    for i in range(0, len(mv), chunk):
        ser.write(mv[i:i + chunk])
        time.sleep(gap)
    ser.flush()

    t0 = time.time()
    buf = b""
    while time.time() - t0 < wait_s:
        buf += ser.read(4096)
        s = buf.decode("utf-8", "replace")
        if "SF:OK" in s or "SF:ERR" in s:
            break
    return s


def relevant(txt):
    out = []
    for line in txt.replace("\r", "").splitlines():
        line = line.strip()
        if not line or "[hb]" in line:
            continue
        if any(k in line for k in ("epd:", "SF:", "GPIO:", "BUSY")):
            out.append(line)
    return out


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else "COM6"

    img = Image.new("RGB", (768, 552), (210, 60, 50))
    cfg = M.cfg_from_request({"dither": "none", "mode": "naive"})
    frame = M.frame_with_header(M.render(img, cfg))

    results = []
    for preset in (0, 1, 2):
        print("\n================ preset %d ================" % preset, flush=True)
        ser = serial.Serial(port, 115200, timeout=0.2)
        ser.dtr = False
        ser.rts = False
        time.sleep(0.2)

        out = send_cmd(ser, "GPIO:%d" % preset, wait=2.0)
        for line in relevant(out):
            print("  " + line)

        # 重启后重新打开端口，等它起来
        ser.close()
        time.sleep(5.0)
        ser = serial.Serial(port, 115200, timeout=0.2)
        ser.dtr = False
        ser.rts = False
        time.sleep(1.0)
        ser.reset_input_buffer()

        out = send_cmd(ser, "EPD", wait=3.0)
        pins = [l for l in relevant(out) if "SCK=" in l]
        print("  " + (pins[0] if pins else "（未取到引脚表）"), flush=True)

        print("  发帧中…", flush=True)
        t0 = time.time()
        txt = send_frame(ser, frame)
        ser.close()

        for line in relevant(txt):
            print("  " + line)
        sf = [l for l in txt.splitlines() if "SF:" in l]
        print("  用时 %.1f s  ->  %s" % (time.time() - t0, sf[-1].strip() if sf else "无应答"),
              flush=True)

        rf = [l for l in txt.splitlines() if "refresh=" in l]
        results.append((preset, rf[-1].strip() if rf else "?", sf[-1].strip() if sf else "?"))

    print("\n================ 汇总 ================")
    for preset, refresh, sf in results:
        print("preset %d: %s | %s" % (preset, refresh, sf))


if __name__ == "__main__":
    main()
