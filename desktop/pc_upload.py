#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
MoInk PC 上传端 —— 在电脑上传图到墨印（ESP32-C3 + JD79665AA 768x552 四色屏）。

链路严格对齐仓库 docs/CONTRACT.md（api = 2）：
  内部画布 552x768 竖版 -> rotateCW -> 768x552 逻辑图 -> packIdx(180° 缓冲) -> 帧头

用法：
  python moink_upload.py                   起本地服务，浏览器自动打开（推荐）
  python moink_upload.py --port 8777       换端口
  python moink_upload.py --dump out.bin --image a.jpg --mode natural --dither fs
                                           只生成帧文件，不联网（用于离线验证）

依赖：pip install pillow numpy
"""

import argparse
import base64
import io
import json
import os
import socket
import struct
import sys
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse, parse_qs

import numpy as np
from PIL import Image, ImageOps

# ---------------------------------------------------------------- 契约常量

PANEL_W, PANEL_H = 768, 552          # 帧几何（唯一合法值，A0/A1 都只收这个）
CANVAS_W, CANVAS_H = 552, 768        # 页面内部渲染画布（竖版），转 90° 后成帧
PAYLOAD_LEN = (PANEL_W // 4) * PANEL_H      # 105984
FRAME_API = 2                        # api 版本（帧头 hdr[2]=1，色码/位序见契约）

# 色码（实测标定，与部分参考实现相反）：00=黑 01=白 10=黄 11=红
C_K, C_W, C_Y, C_R = 0, 1, 2, 3

# ---------------------------------------------------------------- CRC

_CRC_TABLE = []
for _i in range(256):
    _c = _i << 8
    for _ in range(8):
        _c = ((_c << 1) ^ 0x1021) & 0xFFFF if _c & 0x8000 else (_c << 1) & 0xFFFF
    _CRC_TABLE.append(_c)


def crc16_ccitt_false(data: bytes) -> int:
    """CRC-16/CCITT-FALSE：poly 0x1021、init 0xFFFF、无反射、无终异或。
    黄金向量 b"123456789" -> 0x29B1。"""
    crc = 0xFFFF
    t = _CRC_TABLE
    for b in data:
        crc = ((crc << 8) & 0xFFFF) ^ t[((crc >> 8) ^ b) & 0xFF]
    return crc


# ---------------------------------------------------------------- 色彩空间

def _s2l(v):
    v = np.clip(v, 0, 255) / 255.0
    return 255.0 * np.where(v <= 0.04045, v / 12.92, ((v + 0.055) / 1.055) ** 2.4)


S2L_LUT = _s2l(np.arange(256, dtype=np.float32)).astype(np.float32)

# 标准空间：每通道 gamma 1.75 的编码表（对应页面 cfg.space = "std"）
_std_chan = 255.0 * (np.arange(256, dtype=np.float32) / 255.0) ** 1.75
STD_LUT = np.stack([_std_chan, _std_chan, _std_chan], axis=1).astype(np.float32)

PAL_SRGB = np.array([[0, 0, 0], [255, 255, 255], [255, 255, 0], [255, 0, 0]], np.float32)
PAL_LIN = _s2l(PAL_SRGB).astype(np.float32)
STD_PAL = np.array([
    [0.0, 0.0, 0.0],
    [255.0, 255.0, 255.0],
    [255.0, float(_std_chan[230]), 0.0],
    [float(_std_chan[230]), 0.0, 0.0],
], np.float32)

RAMPS = {
    "sunset": [(0.00, (0, 0, 0)), (0.10, (26, 6, 4)), (0.26, (92, 18, 12)), (0.42, (168, 40, 16)),
               (0.56, (214, 86, 18)), (0.70, (236, 140, 26)), (0.84, (248, 200, 60)),
               (0.93, (255, 235, 150)), (1.00, (255, 255, 255))],
    "ember": [(0.00, (0, 0, 0)), (0.12, (40, 4, 0)), (0.28, (120, 10, 4)), (0.44, (196, 28, 6)),
              (0.58, (232, 74, 6)), (0.72, (246, 140, 10)), (0.86, (252, 204, 26)),
              (0.95, (255, 240, 110)), (1.00, (255, 255, 255))],
    "duotone": [(0.00, (0, 0, 0)), (0.30, (150, 20, 10)), (0.55, (235, 80, 10)),
                (0.78, (250, 190, 20)), (1.00, (255, 255, 255))],
    "sepia": [(0.00, (22, 14, 8)), (0.25, (92, 66, 38)), (0.50, (150, 116, 72)),
              (0.72, (202, 172, 124)), (0.88, (232, 212, 172)), (1.00, (255, 250, 236))],
}

_ramp_cache = {}


def ramp_lut(name):
    if name in _ramp_cache:
        return _ramp_cache[name]
    stops = RAMPS.get(name) or RAMPS["sunset"]
    xs = np.array([s[0] for s in stops], np.float32)
    cs = np.array([s[1] for s in stops], np.float32)
    t = np.linspace(0.0, 1.0, 256, dtype=np.float32)
    out = np.empty((256, 3), np.float32)
    for c in range(3):
        out[:, c] = np.interp(t, xs, cs[:, c])
    _ramp_cache[name] = out
    return out


def rgb2hsl(rgb):
    """rgb: (n,3) in 0..1 -> h,s,l 各 (n,)"""
    mx = rgb.max(axis=1)
    mn = rgb.min(axis=1)
    l = (mx + mn) * 0.5
    d = mx - mn
    den = np.where(l > 0.5, 2.0 - mx - mn, mx + mn)
    s = np.where(d > 1e-12, d / np.maximum(den, 1e-12), 0.0)
    s = np.clip(s, 0, 1)
    r, g, b = rgb[:, 0], rgb[:, 1], rgb[:, 2]
    dd = np.where(d > 1e-12, d, 1.0)
    rc = (mx - r) / dd
    gc = (mx - g) / dd
    bc = (mx - b) / dd
    hh = np.where(mx == r, bc - gc, np.where(mx == g, 2.0 + rc - bc, 4.0 + gc - rc))
    h = np.where(d > 1e-12, np.mod(hh / 6.0, 1.0), 0.0)
    return h, s, l


def _hue2rgb(p, q, t):
    t = np.mod(t, 1.0)
    return np.where(t < 1 / 6, p + (q - p) * 6 * t,
                    np.where(t < 0.5, q,
                             np.where(t < 2 / 3, p + (q - p) * (2 / 3 - t) * 6, p)))


def hsl2rgb(h, s, l):
    q = np.where(l < 0.5, l * (1 + s), l + s - l * s)
    p = 2 * l - q
    return np.stack([_hue2rgb(p, q, h + 1 / 3),
                     _hue2rgb(p, q, h),
                     _hue2rgb(p, q, h - 1 / 3)], axis=1)


def warm_affinity(hd):
    t_hi = np.clip((hd - 300) / 50, 0, 1)
    t_lo = np.clip((hd - 60) / 50, 0, 1)
    return np.where(hd > 300, t_hi * t_hi * (3 - 2 * t_hi),
                    np.where(hd < 110, 1 - t_lo * t_lo * (3 - 2 * t_lo), 0.0))


def auto_levels(buf, clipv=0.005):
    """buf: (n,3) float，按 luma 直方图 0.5% 分位拉对比。"""
    n = buf.shape[0]
    lum = buf[:, 0] * 0.2126 + buf[:, 1] * 0.7152 + buf[:, 2] * 0.0722
    hist, _ = np.histogram(np.clip(np.floor(lum + 0.5), 0, 255), bins=256, range=(0, 256))
    c = np.cumsum(hist)
    lo_idx = int(np.searchsorted(c, clipv * n))
    hi_idx = int(np.searchsorted(c, (1 - clipv) * n))
    lo = min(max(lo_idx, 0), 255)
    hi = min(max(hi_idx, 0), 255)
    if hi - lo < 8:
        return buf
    scale = (246 - 18) / (hi - lo)
    return (buf - lo) * scale + 18


def blur3(buf, w, h):
    """3x3 高斯（1-2-1 / 16），与页面 blur3 等价，边界钳位。"""
    a = buf.reshape(h, w, 3)
    p = np.pad(a, ((1, 1), (1, 1), (0, 0)), mode="edge")
    tmp = (p[:, :-2] + 2 * p[:, 1:-1] + p[:, 2:])           # 垂直向 1-2-1
    out = (tmp[:-2] + 2 * tmp[1:-1] + tmp[2:]) * 0.0625      # 水平向 1-2-1
    return out.reshape(-1, 3)


def warm_map(rgb, w, h, cfg):
    """rgb: (n,3) float32 0..255 -> (n,3) float32。移植页面 warmMap。"""
    b = rgb.astype(np.float32).copy()

    if cfg["brightness"]:
        b += cfg["brightness"]
    if cfg["contrast"]:
        b = (b - 128) * (1 + cfg["contrast"] / 100) + 128
    if cfg["gamma"] != 1.0:
        b = 255.0 * np.power(np.clip(b, 0, 255) / 255.0, cfg["gamma"])
    b = np.clip(b, 0, 255)

    if cfg["autoLevels"]:
        b = np.clip(auto_levels(b), 0, 255)

    if cfg["sharpen"] > 0:
        bl = blur3(b, w, h)
        b = np.clip(b + cfg["sharpen"] * (b - bl), 0, 255)

    mode = cfg["mode"]
    if mode == "naive":
        return b
    if mode == "gray":
        lum = np.clip(b[:, 0] * 0.2126 + b[:, 1] * 0.7152 + b[:, 2] * 0.0722, 0, 255)
        return np.stack([lum, lum, lum], axis=1)

    if mode == "natural":
        hh, s, l = rgb2hsl(b / 255.0)
        hd = hh * 360.0
        wa = warm_affinity(hd)
        g = np.clip(cfg["warmBoost"] * wa, 0, 1)
        s2 = np.power(s, 1 - 0.75 * g)
        s2 = s2 * (1 - np.clip(cfg["coolDesat"] * (1 - wa), 0, 1))
        s2 = np.clip(s2 * cfg["saturation"], 0, 1)
        drift = -cfg["coolPull"] * (1 - wa) * (hd - 60)
        drift = np.clip(drift, -cfg["coolCap"], 0)
        d2 = np.mod(cfg["warmCenter"] - hd + 540, 360) - 180
        pull = np.clip(cfg["warmPull"] * d2, -cfg["warmPullCap"], cfg["warmPullCap"])
        h2 = np.mod(hd + drift + wa * pull, 360)
        fin = hsl2rgb(h2 / 360.0, s2, l)
        return np.clip(fin * 255.0, 0, 255)

    # mode == "warm"：整幅压进暖色斜带
    lut = ramp_lut(cfg["castRamp"])
    cast = cfg["warmCast"]
    hh, s, l = rgb2hsl(b / 255.0)
    hda = np.mod(cfg["warmCenter"] + (hh - 0.5) * cfg["warmSpan"], 360)
    ya = hsl2rgb(hda / 360.0, s, l) * 255.0
    lum = ya[:, 0] * 0.2126 + ya[:, 1] * 0.7152 + ya[:, 2] * 0.0722
    lm = np.clip(np.floor(np.clip(lum, 0, 255) + 0.5), 0, 255).astype(np.int32)
    r0 = ya[:, 0] * (1 - cast) + lut[lm, 0] * cast
    g0 = ya[:, 1] * (1 - cast) + lut[lm, 1] * cast
    b0 = ya[:, 2] * (1 - cast) + lut[lm, 2] * cast
    h3, s3, l3 = rgb2hsl(np.clip(np.stack([r0, g0, b0], axis=1), 0, 255) / 255.0)
    s3 = np.clip(s3 * cfg["saturation"], 0, 1)
    return np.clip(hsl2rgb(h3, s3, l3) * 255.0, 0, 255)


# ---------------------------------------------------------------- 量化 / 抖动

KERN = {
    "fs": [(1, 0, 7 / 16), (-1, 1, 3 / 16), (0, 1, 5 / 16), (1, 1, 1 / 16)],
    "atkinson": [(1, 0, 1 / 8), (2, 0, 1 / 8), (-1, 1, 1 / 8), (0, 1, 1 / 8), (1, 1, 1 / 8), (0, 2, 1 / 8)],
    "burkes": [(1, 0, 8 / 32), (2, 0, 4 / 32), (-2, 1, 2 / 32), (-1, 1, 4 / 32),
               (0, 1, 8 / 32), (1, 1, 4 / 32), (2, 1, 2 / 32)],
    "sierra": [(1, 0, 2 / 4), (-1, 1, 1 / 4), (0, 1, 1 / 4)],
    "stucki": [(1, 0, 8 / 42), (2, 0, 4 / 42), (-2, 1, 2 / 42), (-1, 1, 4 / 42),
               (0, 1, 8 / 42), (1, 1, 4 / 42), (2, 1, 2 / 42),
               (-2, 2, 1 / 42), (-1, 2, 2 / 42), (0, 2, 4 / 42), (1, 2, 2 / 42), (2, 2, 1 / 42)],
    "jarvis": [(1, 0, 7 / 48), (2, 0, 5 / 48), (-2, 1, 3 / 48), (-1, 1, 5 / 48),
               (0, 1, 7 / 48), (1, 1, 5 / 48), (2, 1, 3 / 48),
               (-2, 2, 1 / 48), (-1, 2, 3 / 48), (0, 2, 5 / 48), (1, 2, 3 / 48), (2, 2, 1 / 48)],
}

BAYER8 = np.array([
    [0, 32, 8, 40, 2, 34, 10, 42], [48, 16, 56, 24, 50, 18, 58, 26],
    [12, 44, 4, 36, 14, 46, 6, 38], [60, 28, 52, 20, 62, 30, 54, 22],
    [3, 35, 11, 43, 1, 33, 9, 41], [51, 19, 59, 27, 49, 17, 57, 25],
    [15, 47, 7, 39, 13, 45, 5, 37], [63, 31, 55, 23, 61, 29, 53, 21],
], np.float32)


def _prep_space(flat, space):
    """按页面 quantize 的色域分支预处理，返回 (flat, pal)。"""
    if space == "std":
        v = np.clip(flat, 0, 255)
        idx = np.clip((v + 0.5), 0, 255).astype(np.int32)
        out = np.stack([STD_LUT[idx[:, 0], 0], STD_LUT[idx[:, 1], 1], STD_LUT[idx[:, 2], 2]], axis=1)
        return out.astype(np.float32), STD_PAL
    if space == "linear":
        v = np.clip(flat, 0, 255)
        idx = np.clip((v + 0.5), 0, 255).astype(np.int32)
        return S2L_LUT[idx].astype(np.float32), PAL_LIN
    return flat.astype(np.float32), PAL_SRGB


def quantize(mapped, w, h, cfg):
    """(n,3) float -> (h,w) uint8 色码图。逐像素误差扩散，蛇形扫描，与页面一致。"""
    space = cfg["space"]
    flat, pal = _prep_space(mapped, space)
    mode = cfg["dither"]
    strength = float(cfg["ditherStrength"])

    out = np.zeros(w * h, np.uint8)

    # 四色拆成标量，避免逐像素 numpy 小数组开销
    p0 = (float(pal[0][0]), float(pal[0][1]), float(pal[0][2]))
    p1 = (float(pal[1][0]), float(pal[1][1]), float(pal[1][2]))
    p2 = (float(pal[2][0]), float(pal[2][1]), float(pal[2][2]))
    p3 = (float(pal[3][0]), float(pal[3][1]), float(pal[3][2]))

    if mode == "none":
        # 纯最近邻，可整体向量化
        d = np.empty((w * h, 4), np.float32)
        for k, p in enumerate((p0, p1, p2, p3)):
            dr = flat[:, 0] - p[0]
            dg = flat[:, 1] - p[1]
            db = flat[:, 2] - p[2]
            d[:, k] = dr * dr + dg * dg + db * db
        return np.argmin(d, axis=1).astype(np.uint8).reshape(h, w)

    if mode == "bayer":
        amp = strength * 128.0
        tile = (BAYER8 / 64.0 - 0.5) * amp
        off = np.tile(tile, (h // 8 + 1, w // 8 + 1))[:h, :w].reshape(-1, 1)
        f2 = np.clip(flat + off, 0, 255)
        d = np.empty((w * h, 4), np.float32)
        for k, p in enumerate((p0, p1, p2, p3)):
            dr = f2[:, 0] - p[0]
            dg = f2[:, 1] - p[1]
            db = f2[:, 2] - p[2]
            d[:, k] = dr * dr + dg * dg + db * db
        return np.argmin(d, axis=1).astype(np.uint8).reshape(h, w)

    kernel = KERN.get(mode) or KERN["fs"]
    f = flat.astype(np.float32).copy()
    o = out.reshape(h, w)

    for y in range(h):
        ltr = (y % 2 == 0)
        base = y * w
        rng = range(w) if ltr else range(w - 1, -1, -1)
        for x in rng:
            i = base + x
            r = float(f[i, 0]); g = float(f[i, 1]); b = float(f[i, 2])

            d0 = r * r + g * g + b * b
            d1 = (r - 255.0) ** 2 + (g - 255.0) ** 2 + (b - 255.0) ** 2
            d2 = (r - p2[0]) ** 2 + (g - p2[1]) ** 2 + (b - p2[2]) ** 2
            d3 = (r - p3[0]) ** 2 + (g - p3[1]) ** 2 + (b - p3[2]) ** 2

            best = 0
            bd = d0
            if d1 < bd: bd = d1; best = 1
            if d2 < bd: bd = d2; best = 2
            if d3 < bd: best = 3
            o[y, x] = best

            if strength <= 0:
                continue
            pp = (p0, p1, p2, p3)[best]
            er = (r - pp[0]) * strength
            eg = (g - pp[1]) * strength
            eb = (b - pp[2]) * strength
            for dx, dy, wg in kernel:
                nx = x + (dx if ltr else -dx)
                ny = y + dy
                if 0 <= nx < w and ny < h:
                    j = ny * w + nx
                    f[j, 0] += er * wg
                    f[j, 1] += eg * wg
                    f[j, 2] += eb * wg
    return o.astype(np.uint8)


# ---------------------------------------------------------------- 打包

def pack_idx(idx, W=PANEL_W, H=PANEL_H):
    """逻辑 768x552 色码图 -> 2bpp 缓冲（180° 契约）。

    缓冲第 r 行 = 逻辑第 H-1-r 行；每 4 像素一组，组序自右向左，组内倒序，
    于是逻辑 (0,0) 落在缓冲最后一个字节的低 2 bit。"""
    RB = W // 4
    a = idx.reshape(H, W)[::-1, :]           # 行序倒置
    g = a.reshape(H, RB, 4)[:, ::-1, ::-1]   # 组序倒置 + 组内倒置
    out = np.bitwise_or.reduce(g.astype(np.uint8) << np.array([6, 4, 2, 0], np.uint8), axis=2)
    return out.reshape(-1).astype(np.uint8)  # 一维载荷，长度 RB*H


def frame_with_header(payload, panel_id=0, W=PANEL_W, H=PANEL_H):
    """16 字节大端头 + 载荷。字段与契约 §1 逐项对齐。"""
    crc = crc16_ccitt_false(payload.tobytes())
    hdr = struct.pack(">2sBBHHIHH", b"\xA5\x5A", 1, panel_id, W, H,
                      len(payload), crc, 0)
    return hdr + payload.tobytes()


# ---------------------------------------------------------------- 图像预处理

def load_image(data):
    """bytes / path -> PIL RGB（自动摆正 EXIF 方向）。"""
    if isinstance(data, (bytes, bytearray)):
        im = Image.open(io.BytesIO(data))
    else:
        im = Image.open(data)
    im = ImageOps.exif_transpose(im)
    if im.mode != "RGB":
        im = im.convert("RGB")
    return im


def fit_to_canvas(im, cfg):
    """等比铺进 552x768 竖版画布。border 是四周留白占短边的比例，拍立得式底边加厚。"""
    cw, ch = CANVAS_W, CANVAS_H
    border = max(0.0, min(0.30, float(cfg.get("border", 0.0))))
    pl = int(cw * border)
    pr = pl
    pt = pl
    pb = int(pt * 1.6) if cfg.get("polaroid", True) else pt
    avail_w = max(1, cw - pl - pr)
    avail_h = max(1, ch - pt - pb)

    scale_mode = cfg.get("fit", "contain")
    iw, ih = im.size
    if scale_mode == "cover":
        s = max(avail_w / iw, avail_h / ih)
    else:
        s = min(avail_w / iw, avail_h / ih)
    nw, nh = max(1, int(round(iw * s))), max(1, int(round(ih * s)))

    canvas = Image.new("RGB", (cw, ch), (255, 255, 255))

    if scale_mode == "cover":
        # 铺满后从中心裁掉溢出部分
        big = im.resize((nw, nh), Image.LANCZOS)
        left = max(0, (nw - avail_w) // 2)
        top = max(0, (nh - avail_h) // 2)
        big = big.crop((left, top, left + avail_w, top + avail_h))
        canvas.paste(big, (pl, pt))
    else:
        small = im.resize((nw, nh), Image.LANCZOS)
        canvas.paste(small, (pl + (avail_w - nw) // 2, pt + (avail_h - nh) // 2))

    if cfg.get("ditherDraw"):
        pass
    return canvas


def fit_to_panel(im, cfg, W=PANEL_W, H=PANEL_H):
    """等比铺进面板横版 W x H（默认 768x552）。

    与 fit_to_canvas 的区别：不再借道 552x768 竖版画布 + rot90。
    那条路是为手机竖拍设计的，横图在 contain 下会被缩到画布中间上下留白，
    转成横版后就是**左右两条白边** —— 表现为「图只刷了中间一条」。
    这里直接按面板真实朝向铺排，横图 1:1 铺满、竖图按高度贴合。
    """
    border = max(0.0, min(0.30, float(cfg.get("border", 0.0))))
    pl = int(W * border)
    pr = pl
    pt = pl
    pb = int(pt * 1.6) if cfg.get("polaroid", True) else pt
    avail_w = max(1, W - pl - pr)
    avail_h = max(1, H - pt - pb)

    scale_mode = cfg.get("fit", "contain")
    # 取景锚点：0 = 贴顶/贴左，0.5 = 居中，1 = 贴底/贴右。
    # cover 裁切时全靠它决定「裁掉哪一边」—— 竖构图的半身像要保住脸，
    # 就得把锚点上移，否则居中裁切永远先砍头顶。
    ax = min(1.0, max(0.0, float(cfg.get("anchor_x", 0.5))))
    ay = min(1.0, max(0.0, float(cfg.get("anchor_y", 0.5))))
    iw, ih = im.size
    if scale_mode == "cover":
        s = max(avail_w / iw, avail_h / ih)
    else:
        s = min(avail_w / iw, avail_h / ih)
    nw, nh = max(1, int(round(iw * s))), max(1, int(round(ih * s)))

    canvas = Image.new("RGB", (W, H), (255, 255, 255))
    if scale_mode == "cover":
        big = im.resize((nw, nh), Image.LANCZOS)
        left = int(max(0, (nw - avail_w) * ax))
        top = int(max(0, (nh - avail_h) * ay))
        big = big.crop((left, top, left + avail_w, top + avail_h))
        canvas.paste(big, (pl, pt))
    else:
        small = im.resize((nw, nh), Image.LANCZOS)
        canvas.paste(small, (pl + int((avail_w - nw) * ax),
                             pt + int((avail_h - nh) * ay)))
    return canvas


def render(im, cfg):
    """完整链路：PIL 图 -> 768x552 色码图 -> 2bpp 载荷。直接按面板横版处理。"""
    canvas = fit_to_panel(im, cfg)

    rgb = np.asarray(canvas, dtype=np.float32).reshape(-1, 3)
    mapped = warm_map(rgb, PANEL_W, PANEL_H, cfg)
    idx = quantize(mapped, PANEL_W, PANEL_H, cfg)      # (552, 768) 逻辑色码
    return pack_idx(idx)                                # 180° 缓冲


DEFAULT_CFG = {
    "mode": "natural", "brightness": 0.0, "contrast": 0.0, "gamma": 1.0, "saturation": 1.0,
    "warmCast": 0.40, "castRamp": "sunset", "warmCenter": 30.0, "warmSpan": 58.0,
    "warmBoost": 0.60, "coolPull": 0.25, "coolCap": 60.0, "coolDesat": 0.25,
    "warmPull": 0.12, "warmPullCap": 18.0,
    "autoLevels": 1, "sharpen": 0.30,
    "dither": "fs", "ditherStrength": 0.85, "space": "std",
    "border": 0.0, "polaroid": True, "fit": "contain",
    # 取景锚点：铺满裁切时决定保留画面哪一部分（0=上/左，0.5=中，1=下/右）。
    # 必须在这里登记，cfg_from_request 是白名单式合并，没登记的键会被静默丢掉。
    "anchor_x": 0.5, "anchor_y": 0.5,
}

CACHE = {}
_CACHE_LOCK = threading.Lock()


def cfg_from_request(d):
    cfg = dict(DEFAULT_CFG)
    for k, v in (d or {}).items():
        if k in cfg and v is not None:
            cfg[k] = v
    cfg["autoLevels"] = 1 if cfg["autoLevels"] else 0
    cfg["polaroid"] = bool(cfg["polaroid"])
    return cfg


def preview_png(idx_v):
    """把 552x768 色码图转换成可显示的 PNG（按屏上实际观感配色）。"""
    pal = np.array([[0, 0, 0], [255, 255, 255], [255, 216, 0], [204, 20, 20]], np.uint8)
    rgb = pal[idx_v]
    return Image.fromarray(rgb, "RGB")


# ---------------------------------------------------------------- 设备通信

try:
    import serial
    import serial.tools.list_ports as _list_ports
    HAS_SERIAL = True
except Exception:
    HAS_SERIAL = False


def serial_ports():
    """列出串口，ESP32-C3 原生 USB (VID 0x303A) 排在最前。"""
    if not HAS_SERIAL:
        return []
    out = []
    for p in _list_ports.comports():
        out.append({
            "dev": p.device,
            "desc": p.description or "",
            "vid": ("%04X" % p.vid) if p.vid else "",
        })
    out.sort(key=lambda x: (0 if x["vid"] == "303A" else 1, x["dev"]))
    return out


def send_over_serial(port, frame, chunk=64, gap=0.011, wait_s=100):
    """经 USB-Serial/JTAG 推一帧。

    C3 的 USB-JTAG 把 RTS 接 EN、DTR 接 GPIO9，pyserial 打开时默认两者为 True
    —— 等于一直按住复位，芯片不跑，一个字节都进不去。必须先置 False。

    ★ gap 必须是 11 ms：设备端的收帧任务是「读一次 → vTaskDelay(1)」，
    1 tick = 10 ms。发得比这快，RX FIFO（64 B）就会溢出丢字节，
    表现是 SF:ERR crc FFFF!=xxxx，重发也不会好。
    按 64 B / 11 ms 算，105 KB 一帧约 17 秒，比屏刷新本身还短。
    """
    if not HAS_SERIAL:
        return {"ok": False, "status": 0, "body": "pyserial 未安装：pip install pyserial"}
    t0 = time.time()
    try:
        ser = serial.Serial(port, 115200, timeout=0.2, write_timeout=10)
    except Exception as e:
        return {"ok": False, "status": 0, "body": "打开 %s 失败：%s" % (port, e)}

    try:
        ser.dtr = False
        ser.rts = False
        time.sleep(0.15)
        ser.reset_input_buffer()

        mv = memoryview(frame)
        for i in range(0, len(mv), chunk):
            ser.write(mv[i:i + chunk])
            if gap:
                time.sleep(gap)
        ser.flush()
    except Exception as e:
        try:
            ser.close()
        except Exception:
            pass
        return {"ok": False, "status": 0, "body": "写入失败：%s" % e}

    # 等设备刷完屏：commit_display 是同步的，四色全屏刷新可能十几秒
    buf = b""
    line = None
    deadline = time.time() + wait_s
    while time.time() < deadline:
        try:
            b = ser.read(4096)
        except Exception as e:
            buf += ("\n[read error] %s" % e).encode()
            break
        if b:
            buf += b
            txt = buf.decode("utf-8", "replace")
            for ln in txt.replace("\r", "\n").splitlines():
                if "SF:OK" in ln or "SF:ERR" in ln:
                    line = ln.strip()
                    break
            if line:
                break
    try:
        ser.close()
    except Exception:
        pass

    ms = int((time.time() - t0) * 1000)
    if line is None:
        tail = buf.decode("utf-8", "replace")[-200:]
        return {"ok": False, "status": 0, "ms": ms,
                "body": "设备无应答（%d 秒超时）。串口尾部：%s" % (wait_s, tail or "（空）")}
    ok = "SF:OK" in line
    return {"ok": ok, "status": 200 if ok else 500, "body": line, "ms": ms}


def http_post(host, path, body, timeout=40):
    import urllib.request
    import urllib.error
    url = "http://%s%s" % (host, path)
    req = urllib.request.Request(url, data=body, method="POST",
                                 headers={"Content-Type": "application/octet-stream",
                                          "Content-Length": str(len(body))})
    t0 = time.time()
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return {"ok": True, "status": r.status, "body": r.read().decode("utf-8", "replace"),
                    "ms": int((time.time() - t0) * 1000)}
    except urllib.error.HTTPError as e:
        return {"ok": False, "status": e.code, "body": e.read().decode("utf-8", "replace"),
                "ms": int((time.time() - t0) * 1000)}
    except Exception as e:
        return {"ok": False, "status": 0, "body": "%s: %s" % (type(e).__name__, e),
                "ms": int((time.time() - t0) * 1000)}


def local_subnets():
    """枚举本机所有 IPv4 网段，返回 [(网络地址整数, 前缀长度)]，去重。

    设备在 STA 模式下是当局域网普通主机，所以必须扫本机所在网段。
    用 socket 拿地址比解析 ipconfig 输出可靠（不依赖系统语言）。
    """
    import socket
    import struct
    nets = []
    # 主路由出口地址
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("223.5.5.5", 53))          # 不实际发包，只为拿到本地出口地址
        ip = s.getsockname()[0]
        s.close()
        if not ip.startswith("127."):
            nets.append(ip)
    except Exception:
        pass
    # getaddrinfo 拿全部本机地址（多网卡/有线+蓝牙都能覆盖）
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ip = info[4][0]
            if not ip.startswith("127."):
                nets.append(ip)
    except Exception:
        pass
    out, seen = [], set()
    for ip in nets:
        if ip in seen:
            continue
        seen.add(ip)
        out.append(ip)
    return out


def _probe_device(ip, timeout=0.45):
    """请求 /api/info 判断是不是 MoInk。只认 JSON 里有 panel + ver 的。"""
    import urllib.request
    try:
        with urllib.request.urlopen("http://%s/api/info" % ip, timeout=timeout) as r:
            if r.status != 200:
                return None
            txt = r.read(4096).decode("utf-8", "replace")
    except Exception:
        return None
    if '"panel"' not in txt or '"ver"' not in txt:
        return None
    try:
        d = json.loads(txt)
    except Exception:
        return None
    return {"ip": ip, "ver": d.get("ver"), "panel": d.get("panel"),
            "ssid": d.get("ssid"), "sta": d.get("sta_connected"),
            "sta_ip": d.get("sta_ip"), "heap": d.get("heap"),
            "clients": d.get("clients"), "usb": d.get("usb")}


def discover(timeout=3.0):
    """扫本机各网段的 /api/info，找出在线的 MoInk 设备。

    并发 256 线程，单个 0.45 s 超时，整轮约 1~2 s。
    只扫 /24 的最后一段 —— 家用网段没有跨 /24 的。
    """
    from concurrent.futures import ThreadPoolExecutor
    bases = local_subnets()
    if not bases:
        return {"ok": False, "body": "本机没有任何 IPv4 地址（网线没插或未获取到 IP）", "found": []}
    cand = []
    for b in bases:
        pre = b.rsplit(".", 1)[0]
        for h in range(1, 255):
            cand.append("%s.%d" % (pre, h))
    found = []
    with ThreadPoolExecutor(max_workers=128) as ex:
        for r in ex.map(_probe_device, cand):
            if r:
                found.append(r)
    # AP 默认地址也顺带试一下（万一电脑接了别的网卡能到 192.168.4.1）
    return {"ok": True, "scanned": len(cand), "bases": bases,
            "found": found, "ms": int(timeout * 1000)}


def ping(host, timeout=5):
    import urllib.request
    t0 = time.time()
    try:
        with urllib.request.urlopen("http://%s/" % host, timeout=timeout) as r:
            n = 0
            while True:
                b = r.read(65536)
                if not b:
                    break
                n += len(b)
                if n > 300000:
                    break
            return {"ok": True, "status": r.status, "bytes": n,
                    "ms": int((time.time() - t0) * 1000)}
    except Exception as e:
        return {"ok": False, "status": 0, "body": "%s: %s" % (type(e).__name__, e),
                "ms": int((time.time() - t0) * 1000)}


# ---------------------------------------------------------------- 本地 HTTP 服务

INDEX_HTML = r"""<!doctype html>
<html lang="zh"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>MoInk 电脑上传</title>
<style>
:root{--bg:#0f1114;--panel:#171a1f;--line:#272c34;--fg:#e6e9ee;--dim:#8b95a5;
--acc:#ffb400;--ok:#3ddc84;--err:#ff5a5a}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--fg);font:14px/1.6 -apple-system,"Segoe UI",system-ui,sans-serif}
header{padding:14px 20px;border-bottom:1px solid var(--line);display:flex;gap:14px;align-items:center;flex-wrap:wrap}
h1{font-size:16px;margin:0;font-weight:600;letter-spacing:.02em}
.dot{width:8px;height:8px;border-radius:50%;background:var(--dim);display:inline-block;margin-right:6px}
.dot.on{background:var(--ok);box-shadow:0 0 8px var(--ok)}
.dot.bad{background:var(--err)}
.wrap{display:grid;grid-template-columns:1fr 340px;gap:16px;padding:16px;max-width:1280px;margin:0 auto}
@media(max-width:900px){.wrap{grid-template-columns:1fr}}
.card{background:var(--panel);border:1px solid var(--line);border-radius:10px;padding:14px}
.drop{border:2px dashed var(--line);border-radius:10px;min-height:260px;display:flex;align-items:center;
justify-content:center;text-align:center;color:var(--dim);cursor:pointer;transition:.15s;padding:18px}
.drop.hi{border-color:var(--acc);color:var(--acc);background:#1d1a12}
.thumbs{display:grid;grid-template-columns:1fr 1fr;gap:14px;margin-top:14px}
.thumb{background:#0b0d10;border:1px solid var(--line);border-radius:8px;padding:10px;text-align:center}
.thumb img{max-width:100%;max-height:420px;display:block;margin:0 auto;image-rendering:auto}
.cap{font-size:12px;color:var(--dim);margin-bottom:8px}
label{display:block;font-size:12px;color:var(--dim);margin:10px 0 4px}
select,input[type=text],input[type=number]{width:100%;background:#0b0d10;border:1px solid var(--line);
color:var(--fg);border-radius:6px;padding:7px 9px;font:inherit}
input[type=range]{width:100%;accent-color:var(--acc)}
button{background:var(--acc);color:#111;border:0;border-radius:7px;padding:10px 16px;font:inherit;
font-weight:600;cursor:pointer;width:100%;margin-top:10px}
button.ghost{background:#22262e;color:var(--fg)}
button:disabled{opacity:.45;cursor:not-allowed}
.row{display:flex;gap:10px}
.row>*{flex:1}
#log{background:#0b0d10;border:1px solid var(--line);border-radius:8px;padding:10px;height:150px;
overflow:auto;font:12px/1.55 ui-monospace,Consolas,monospace;white-space:pre-wrap;word-break:break-all;margin-top:10px}
.ok{color:var(--ok)}.err{color:var(--err)}.dim{color:var(--dim)}.warn{color:var(--acc)}
.meta{font-size:12px;color:var(--dim);margin-top:8px}
</style></head><body>
<header>
  <h1>MoInk · 电脑上传</h1>
  <span><span id="dot" class="dot"></span><span id="devst" class="dim">未检测</span></span>
</header>
<div class="wrap">
  <div>
    <div class="card">
      <div id="drop" class="drop">拖图片到这里，或点击选择<br><span class="dim">JPG / PNG / WEBP / HEIC</span></div>
      <input type="file" id="file" accept="image/*" style="display:none">
      <div class="thumbs" id="thumbs" style="display:none">
        <div class="thumb"><div class="cap">原图</div><img id="srcImg"></div>
        <div class="thumb"><div class="cap">四色预览（屏上效果）</div><img id="prevImg"></div>
      </div>
      <div class="meta" id="info"></div>
    </div>
  </div>
  <div>
    <div class="card">
      <label>传输方式</label>
      <select id="transport">
        <option value="serial">USB 串口（不需要网络）</option>
        <option value="wifi">网络（设备热点 / 局域网）</option>
      </select>

      <div id="serialBox">
        <label>串口　<a href="javascript:void(0)" id="rePorts" style="color:var(--acc);text-decoration:none">↻ 刷新</a></label>
        <select id="port"><option value="">正在检测…</option></select>
      </div>

      <div id="wifiBox" style="display:none">
        <label>设备地址</label>
        <input type="text" id="ip" value="192.168.4.1">
        <div class="row">
          <button class="ghost" id="scanBtn">扫描局域网</button>
          <button class="ghost" id="pingBtn">检测连接</button>
        </div>
        <div id="hitList" style="font-size:11px;line-height:1.7;color:var(--dim);margin-top:4px"></div>
      </div>

      <label>风格</label>
      <select id="mode">
        <option value="natural">自然暖调（推荐）</option>
        <option value="warm">全面暖色</option>
        <option value="gray">纯灰度</option>
        <option value="naive">原色直出</option>
      </select>

      <label>抖动算法</label>
      <select id="dither">
        <option value="fs">Floyd-Steinberg</option>
        <option value="stucki">Stucki</option>
        <option value="jarvis">Jarvis</option>
        <option value="burkes">Burkes</option>
        <option value="sierra">Sierra Lite</option>
        <option value="atkinson">Atkinson</option>
        <option value="bayer">Bayer 8×8</option>
        <option value="none">无抖动</option>
      </select>

      <label>抖动强度 <b id="dstrv">85%</b></label>
      <input type="range" id="dstr" min="0" max="100" value="85">

      <label>色域</label>
      <select id="space">
        <option value="std">标准</option>
        <option value="linear">线性光</option>
        <option value="srgb">sRGB</option>
      </select>

      <label>留白 <b id="borderv">0%</b></label>
      <input type="range" id="border" min="0" max="20" value="0">

      <label>亮度 <b id="briv">0</b></label>
      <input type="range" id="bri" min="-60" max="60" value="0">

      <label>对比度 <b id="conv">0</b></label>
      <input type="range" id="con" min="-50" max="80" value="0">

      <label>铺放</label>
      <select id="fit">
        <option value="contain">完整显示（留白）</option>
        <option value="cover">裁切铺满</option>
      </select>

      <div class="row" style="margin-top:14px">
        <button class="ghost" id="prevBtn">刷新预览</button>
      </div>
      <button id="sendBtn" disabled>上传并刷屏</button>
      <button class="ghost" id="saveBtn" disabled>只存图库</button>
      <div id="log"></div>
    </div>
  </div>
</div>
<script>
var fileData = null, lastName = "", busy = false;
var $ = function(id){ return document.getElementById(id); };
function log(s, cls){
  var el = $("log");
  var t = new Date().toTimeString().slice(0,8);
  el.innerHTML += '<span class="dim">'+t+'</span> <span class="'+(cls||'')+'">'+s+'</span>\n';
  el.scrollTop = el.scrollHeight;
}
function opts(){
  return {
    mode: $("mode").value, dither: $("dither").value,
    ditherStrength: +$("dstr").value/100, space: $("space").value,
    border: +$("border").value/100, brightness: +$("bri").value,
    contrast: +$("con").value, fit: $("fit").value
  };
}
var drop = $("drop"), fileEl = $("file");
drop.onclick = function(){ fileEl.click(); };
fileEl.onchange = function(){ if (fileEl.files[0]) takeFile(fileEl.files[0]); };
["dragenter","dragover"].forEach(function(e){
  drop.addEventListener(e, function(ev){ ev.preventDefault(); drop.classList.add("hi"); });
});
["dragleave","drop"].forEach(function(e){
  drop.addEventListener(e, function(ev){ ev.preventDefault(); drop.classList.remove("hi"); });
});
drop.addEventListener("drop", function(ev){
  var f = ev.dataTransfer.files[0]; if (f) takeFile(f);
});
function takeFile(f){
  if (!/^image\//.test(f.type) && !/\.(jpe?g|png|webp|bmp)$/i.test(f.name)){ log("不是图片文件", "err"); return; }
  var r = new FileReader();
  r.onload = function(){
    fileData = r.result; lastName = f.name;
    $("srcImg").src = fileData;
    $("thumbs").style.display = "grid";
    $("sendBtn").disabled = false; $("saveBtn").disabled = false;
    log("已载入 " + f.name + "（" + (f.size/1024).toFixed(0) + " KB）");
    doPreview();
  };
  r.readAsDataURL(f);
}
function doPreview(){
  if (!fileData) return;
  log("渲染中…");
  var t0 = performance.now();
  fetch("/api/preview", { method:"POST", headers:{"Content-Type":"application/json"},
    body: JSON.stringify({ img: fileData, opt: opts() }) })
  .then(function(r){ return r.json(); })
  .then(function(j){
    if (!j.ok){ log("预览失败：" + j.err, "err"); return; }
    $("prevImg").src = j.preview;
    $("info").textContent = j.note;
    log("预览完成 " + Math.round(performance.now()-t0) + " ms", "ok");
  })
  .catch(function(e){ log("预览请求失败：" + e, "err"); });
}
$("prevBtn").onclick = doPreview;
["mode","dither","space","fit"].forEach(function(id){ $(id).onchange = doPreview; });
["dstr","border","bri","con"].forEach(function(id){
  $(id).oninput = function(){
    var map = {dstr:"dstrv", border:"borderv", bri:"briv", con:"conv"};
    $(map[id]).textContent = (id==="dstr"||id==="border") ? ($(id).value+"%") : $(id).value;
  };
  $(id).onchange = doPreview;
});
$("scanBtn").onclick = function(){
  var el = $("hitList");
  el.textContent = "扫描本机网段…";
  $("scanBtn").disabled = true;
  fetch("/api/discover")
  .then(function(r){ return r.json(); })
  .then(function(j){
    $("scanBtn").disabled = false;
    if (!j.ok){ el.textContent = j.body || "扫描失败"; return; }
    var f = j.found || [];
    if (!f.length){
      el.textContent = "扫了 " + j.scanned + " 个地址（网段 " + (j.bases||[]).join(", ") + "），没找到设备。设备没连上路由器？";
      return;
    }
    el.innerHTML = "";
    f.forEach(function(d){
      var a = document.createElement("a");
      a.href = "javascript:void(0)";
      a.style.cssText = "display:block;color:var(--acc);text-decoration:none;padding:2px 0";
      a.textContent = d.ip + "  " + d.ver + "  " + d.panel + (d.sta ? "  已连路由" : "");
      a.onclick = function(){
        $("ip").value = d.ip;
        el.innerHTML = "已选 " + d.ip;
        log("选中设备 " + d.ip + "  " + d.ver + " / " + d.panel, "ok");
      };
      el.appendChild(a);
    });
    if (f.length === 1){ $("ip").value = f[0].ip; el.textContent = "已选 " + f[0].ip + "（" + f[0].ver + "）"; }
    log("扫到 " + f.length + " 台设备", "ok");
  })
  .catch(function(e){ $("scanBtn").disabled = false; el.textContent = "扫描异常：" + e; });
};
$("pingBtn").onclick = function(){
  var ip = $("ip").value.trim();
  $("devst").textContent = "检测中…"; $("dot").className = "dot";
  fetch("/api/ping?ip=" + encodeURIComponent(ip))
  .then(function(r){ return r.json(); })
  .then(function(j){
    if (j.ok){
      $("dot").className = "dot on";
      $("devst").textContent = "在线 " + j.ms + " ms";
      log("设备在线：HTTP " + j.status + "，首页 " + (j.bytes/1024).toFixed(0) + " KB，耗时 " + j.ms + " ms", "ok");
    } else {
      $("dot").className = "dot bad";
      $("devst").textContent = "连不上";
      log("连不上 " + ip + " → " + (j.body || ("HTTP " + j.status)), "err");
    }
  });
};
function send(save){
  if (!fileData || busy) return;
  var t = $("transport").value;
  var target = (t === "serial") ? $("port").value : $("ip").value.trim();
  if (!target){ log(t === "serial" ? "先选一个串口" : "先填设备地址", "err"); return; }
  busy = true;
  $("sendBtn").disabled = $("saveBtn").disabled = true;
  log((save ? "发送到图库…" : "上传并刷屏…") + " → " + (t === "serial" ? "串口 " : "WiFi ") + target);
  var url = (t === "serial") ? "/api/send_serial" : "/api/send";
  var body = (t === "serial")
    ? { img: fileData, opt: opts(), port: target, chunk: 64, gap: 0.0015 }
    : { img: fileData, opt: opts(), ip: target, save: !!save };
  fetch(url, { method:"POST", headers:{"Content-Type":"application/json"},
    body: JSON.stringify(body) })
  .then(function(r){ return r.json(); })
  .then(function(j){
    busy = false;
    $("sendBtn").disabled = $("saveBtn").disabled = false;
    if (j.ok){
      log("成功：" + j.body, "ok");
      log("帧 " + j.bytes + " B，CRC 0x" + j.crc.toString(16).toUpperCase() + "，耗时 " + j.ms + " ms", "dim");
    } else {
      log("失败：" + (j.body || ("HTTP " + j.status)), "err");
      if (t === "wifi" && j.status === 500) log("设备忙（上一帧还在刷），等 20 秒再试", "warn");
      if (t === "wifi" && j.status === 0) log("网络不通：这台电脑没有无线网卡就连不上 192.168.4.1", "warn");
      if (t === "serial" && /无应答/.test(j.body || ""))
        log("串口没回 SF: 应答 —— 板子上还是原版固件（没烧带串口通道的版本），或者串口被其他程序占用", "warn");
    }
  })
  .catch(function(e){
    busy = false;
    $("sendBtn").disabled = $("saveBtn").disabled = false;
    log("请求异常：" + e, "err");
  });
}
function loadPorts(){
  $("port").innerHTML = '<option value="">检测中…</option>';
  fetch("/api/ports").then(function(r){ return r.json(); }).then(function(j){
    var sel = $("port");
    sel.innerHTML = "";
    if (!j.has_serial){ sel.innerHTML = '<option value="">pyserial 未安装</option>'; return; }
    if (!j.ports.length){ sel.innerHTML = '<option value="">没发现串口（插好 USB 线再刷新）</option>'; return; }
    j.ports.forEach(function(p){
      var o = document.createElement("option");
      o.value = p.dev;
      o.textContent = p.dev + "　" + p.desc + (p.vid ? "　VID " + p.vid : "");
      sel.appendChild(o);
    });
    log("发现 " + j.ports.length + " 个串口", "dim");
  }).catch(function(){ $("port").innerHTML = '<option value="">读取失败</option>'; });
}
$("rePorts").onclick = loadPorts;
$("transport").onchange = function(){
  var s = $("transport").value === "serial";
  $("serialBox").style.display = s ? "block" : "none";
  $("wifiBox").style.display = s ? "none" : "block";
  $("saveBtn").style.display = s ? "none" : "block";
};
loadPorts();
$("sendBtn").onclick = function(){ send(false); };
$("saveBtn").onclick = function(){ send(true); };
log("就绪。先点「检测连接」确认能通到设备。");
</script></body></html>
"""


class Handler(BaseHTTPRequestHandler):
    server_version = "MoInkPC/1.0"

    def log_message(self, fmt, *args):
        pass

    def _send(self, code, body, ctype="application/json; charset=utf-8"):
        if isinstance(body, str):
            body = body.encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _json(self, obj, code=200):
        self._send(code, json.dumps(obj, ensure_ascii=False))

    def do_GET(self):
        u = urlparse(self.path)
        if u.path in ("/", "/index.html"):
            self._send(200, INDEX_HTML, "text/html; charset=utf-8")
            return
        if u.path == "/api/ping":
            q = parse_qs(u.query)
            ip = (q.get("ip", ["192.168.4.1"])[0] or "192.168.4.1").strip()
            self._json(ping(ip))
            return
        if u.path == "/api/discover":
            self._json(discover())
            return
        if u.path == "/api/ports":
            self._json({"ok": True, "has_serial": HAS_SERIAL, "ports": serial_ports()})
            return
        self._send(404, "not found", "text/plain; charset=utf-8")

    def do_POST(self):
        u = urlparse(self.path)
        n = int(self.headers.get("Content-Length") or 0)
        raw = self.rfile.read(n) if n else b""
        try:
            j = json.loads(raw.decode("utf-8")) if raw else {}
        except Exception as e:
            self._json({"ok": False, "err": "bad json: %s" % e}, 400)
            return

        if u.path == "/api/preview":
            self._handle_preview(j)
        elif u.path == "/api/send":
            self._handle_send(j)
        elif u.path == "/api/send_serial":
            self._handle_send_serial(j)
        else:
            self._send(404, "not found", "text/plain; charset=utf-8")

    # ---- 共用：base64 -> PIL -> 色码图
    def _decode(self, j):
        data = j.get("img") or ""
        if "," in data and data.startswith("data:"):
            data = data.split(",", 1)[1]
        return load_image(base64.b64decode(data))

    def _render_cached(self, j):
        im = self._decode(j)
        cfg = cfg_from_request(j.get("opt"))
        key = (hash(im.tobytes()), hash(tuple(sorted((k, str(v)) for k, v in cfg.items()))))
        with _CACHE_LOCK:
            hit = CACHE.get(key)
        if hit:
            return hit, cfg, True
        t0 = time.time()
        payload = render(im, cfg)
        # 预览用竖版色码图（转回竖版以便直观对照）
        idx_v = np.rot90(_unpack_to_idx(payload), k=1)
        png = preview_png(idx_v)
        buf = io.BytesIO()
        png.save(buf, format="PNG", optimize=False)
        b64 = "data:image/png;base64," + base64.b64encode(buf.getvalue()).decode("ascii")
        res = {"payload": payload, "preview": b64, "ms": int((time.time() - t0) * 1000)}
        with _CACHE_LOCK:
            if len(CACHE) > 8:
                CACHE.clear()
            CACHE[key] = res
        return res, cfg, False

    def _handle_preview(self, j):
        try:
            res, cfg, cached = self._render_cached(j)
        except Exception as e:
            import traceback
            traceback.print_exc()
            self._json({"ok": False, "err": "%s: %s" % (type(e).__name__, e)})
            return
        note = "%d×%d 逻辑图 → %d B 载荷 · %s + %s · %s%s" % (
            PANEL_W, PANEL_H, len(res["payload"]),
            cfg["dither"], cfg["mode"], cfg["space"],
            "（缓存）" if cached else "（%d ms）" % res["ms"])
        self._json({"ok": True, "preview": res["preview"], "note": note})

    def _handle_send(self, j):
        ip = (j.get("ip") or "192.168.4.1").strip()
        save = bool(j.get("save"))
        try:
            res, cfg, _ = self._render_cached(j)
        except Exception as e:
            import traceback
            traceback.print_exc()
            self._json({"ok": False, "status": 0, "body": "%s: %s" % (type(e).__name__, e)})
            return

        payload = res["payload"]
        frame = frame_with_header(payload)
        crc = crc16_ccitt_false(payload.tobytes())
        path = "/api/frame?save=1&noshow=1" if save else "/api/frame"
        r = http_post(ip, path, frame, timeout=40)
        r["bytes"] = len(frame)
        r["crc"] = crc
        self._json(r)

    def _handle_send_serial(self, j):
        port = (j.get("port") or "").strip()
        if not port:
            self._json({"ok": False, "status": 0, "body": "没指定串口"})
            return
        try:
            res, cfg, _ = self._render_cached(j)
        except Exception as e:
            import traceback
            traceback.print_exc()
            self._json({"ok": False, "status": 0, "body": "%s: %s" % (type(e).__name__, e)})
            return

        payload = res["payload"]
        frame = frame_with_header(payload)
        crc = crc16_ccitt_false(payload.tobytes())
        r = send_over_serial(port, frame,
                             chunk=int(j.get("chunk") or 64),
                             gap=float(j.get("gap") if j.get("gap") is not None else 0.011),
                             wait_s=int(j.get("wait") or 100))
        r["bytes"] = len(frame)
        r["crc"] = crc
        self._json(r)


def _unpack_to_idx(payload, W=PANEL_W, H=PANEL_H):
    """pack_idx 的逆运算，仅用于预览回显（不改契约）。"""
    RB = W // 4
    p = payload.reshape(H, RB)
    bits = (p[:, :, None] >> np.array([6, 4, 2, 0], np.uint8)) & 0x03   # (H,RB,4) 组内
    g = bits[:, ::-1, ::-1]                                            # 还原组序
    a = g.reshape(H, W)
    return a[::-1, :]


# ---------------------------------------------------------------- 命令行

def cli(args):
    im = load_image(args.image)
    cfg = cfg_from_request({})
    for k in ("mode", "dither", "space", "fit"):
        if getattr(args, k, None):
            cfg[k] = getattr(args, k)
    if args.border is not None:
        cfg["border"] = args.border
    if args.strength is not None:
        cfg["ditherStrength"] = args.strength

    t0 = time.time()
    payload = render(im, cfg)
    frame = frame_with_header(payload)
    crc = crc16_ccitt_false(payload.tobytes())
    dt = int((time.time() - t0) * 1000)

    print("逻辑图 %dx%d → 载荷 %d B，帧 %d B，CRC 0x%04X，渲染 %d ms"
          % (PANEL_W, PANEL_H, len(payload), len(frame), crc, dt))

    if args.dump:
        with open(args.dump, "wb") as f:
            f.write(frame)
        print("已写出 %s" % os.path.abspath(args.dump))
        return 0

    if not args.ip:
        print("未指定 --ip，也没有 --dump；没有可做的事。")
        return 2

    print("探测 %s …" % args.ip)
    p = ping(args.ip)
    print("  首页：%s" % ("HTTP %d，%d KB，%d ms" % (p["status"], p.get("bytes", 0) // 1024, p["ms"])
                        if p["ok"] else "失败 " + str(p.get("body"))))
    if not p["ok"]:
        print("设备不可达。电脑需要连上 MoInk-XXXX 热点，或设备已接入同一路由器。")
        return 1

    path = "/api/frame?save=1&noshow=1" if args.save else "/api/frame"
    r = http_post(args.ip, path, frame, timeout=40)
    print("上传 %s：HTTP %s，%d ms，%s" % (path, r["status"], r["ms"], r["body"]))
    return 0 if r["ok"] else 1


def main():
    ap = argparse.ArgumentParser(description="MoInk 电脑上传端")
    ap.add_argument("--port", type=int, default=8777, help="本地服务端口（默认 8777）")
    ap.add_argument("--no-browser", action="store_true", help="不自动开浏览器")
    ap.add_argument("--image", help="离线模式：直接处理这张图")
    ap.add_argument("--dump", help="离线模式：输出帧文件")
    ap.add_argument("--ip", help="离线模式：直接发到设备")
    ap.add_argument("--mode", choices=["natural", "warm", "gray", "naive"])
    ap.add_argument("--dither", choices=list(KERN.keys()) + ["bayer", "none"])
    ap.add_argument("--space", choices=["std", "linear", "srgb"])
    ap.add_argument("--fit", choices=["contain", "cover"])
    ap.add_argument("--border", type=float)
    ap.add_argument("--strength", type=float)
    ap.add_argument("--save", action="store_true", help="存进图库而不是立即刷屏")
    a = ap.parse_args()

    if a.image:
        return cli(a)

    srv = ThreadingHTTPServer(("127.0.0.1", a.port), Handler)
    url = "http://127.0.0.1:%d/" % a.port
    print("MoInk 电脑上传端已启动：%s" % url)
    print("设备默认地址 192.168.4.1（MoInk 热点网关）")
    print("Ctrl+C 退出")
    if not a.no_browser:
        threading.Timer(0.6, lambda: webbrowser.open(url)).start()
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        print("\n已退出")
    return 0


if __name__ == "__main__":
    sys.exit(main())
