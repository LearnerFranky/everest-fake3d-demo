#!/usr/bin/env python3
"""
ESP-VoCat V1.0 (360x360 圆形 IPS) 珠穆朗玛峰 V3 (EVST v3) Multi-Plane 视觉资产离线打包与预览工具

功能（零第三方依赖；若安装 Pillow 自动加速，否则自动调用 Windows .NET 无损解码）：
1. 读取 assets/src_v3/ 中 3 张 Nano Banana 3 真实摄影级 1024x1024 原画：
   - v3_layer1_everest_peak.jpg       (远景哈苏实拍珠峰日照金山)
   - v3_layer2_clouds.jpg             (纯黑底实拍高空积云带)
   - v3_layer3_foreground_ridge.jpg   (纯绿幕实拍昆布冰川 V 型峡谷)
2. 远景主峰：高质量面积滤波至 720x720，实测主峰尖 (peak_x, peak_y) 与纯天空底界 peak_sky_row，
   使用非周期 IGN 轻抖动编码为 RGB565 大端 (1,036,800 B)，高空零色带、任意倍率零莫尔纹。
3. 近景峡谷：1024x1024 全分辨率色差抠像 + 1px JPEG 边缘收缩 + 严格 0 绿溢 Despill + 电影级暖金晨光调和
   （回调冷暗 35%，左上受光雪脊补暖金晨光反光与远处珠峰统一太阳，底部平滑沉入暗黑），
   Premultiplied Alpha 下采样至 460x460 后裁剪有效下半区 460x280 (fg_y_offset=180)，
   编码 RGB565 大端 (257,600 B) + 抗锯齿 Alpha8 (128,800 B)。
4. 中景实拍流云：提取有效云带经 160px 超宽余弦交叉羽化拼接为 100% 横向无缝循环 512x220，
   亮度提取丝滑 Alpha + 去黑底反乘 (Unpremultiply)，编码 RGB565 大端 (225,280 B) + Alpha8 (112,640 B)。
5. 严格按 64 字节小端 EVST v3 协议封装 assets/everest_assets.bin（总大小 1,761,184 B，5 段连续排布 + 全数据区 IEEE CRC32 自校验）。
6. 直接从打包后的 EVST v3 RGB565 大端数据渲染 1:1 真实 360x360 四宫格预览图 assets/v3_lens_diorama_preview.png
   （含暗黑镜头深筒 3 阶消光暗环、调和光影近景峡谷、谷底 20% 轻雾前溢衔接、流云边缘 8px+ 径向柔化与推镜山顶 HUD）。
"""

import argparse
import math
import os
import shutil
import struct
import subprocess
import sys
import tempfile
import time
import zlib

try:
    from PIL import Image as _PILImage  # type: ignore
    HAS_PIL = True
except ImportError:
    HAS_PIL = False

# ==================== EVST v3 二进制协议常量 ====================
EVST_MAGIC = 0x54535645  # "EVST" little-endian
EVST_VERSION = 3
HEADER_SIZE = 64

PEAK_W, PEAK_H = 720, 720
FG_FULL_SZ = 460
FG_W, FG_H = 460, 280
FG_Y_OFFSET = 180        # 近景有效下半区在 460x460 全景坐标系中的起始 Y (180..459)
CLOUD_W, CLOUD_H = 512, 220
CLOUD_Y_OFFSET = 136     # 中景实拍云海在 360 圆屏全景零倾角下的 1:1 基准起始 Y (136..355)

# 4x4 Bayer 有序抖动矩阵（用于暗黑镜头消光筒壁 0 色带 0 格栅）
BAYER_4X4 = (
    (0 / 16.0 - 0.5, 8 / 16.0 - 0.5, 2 / 16.0 - 0.5, 10 / 16.0 - 0.5),
    (12 / 16.0 - 0.5, 4 / 16.0 - 0.5, 14 / 16.0 - 0.5, 6 / 16.0 - 0.5),
    (3 / 16.0 - 0.5, 11 / 16.0 - 0.5, 1 / 16.0 - 0.5, 9 / 16.0 - 0.5),
    (15 / 16.0 - 0.5, 7 / 16.0 - 0.5, 13 / 16.0 - 0.5, 5 / 16.0 - 0.5),
)

FONT_5X7 = {
    ' ': (0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00),
    '-': (0x00, 0x00, 0x00, 0x1F, 0x00, 0x00, 0x00),
    '+': (0x00, 0x04, 0x04, 0x1F, 0x04, 0x04, 0x00),
    '.': (0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x0C),
    ':': (0x00, 0x0C, 0x0C, 0x00, 0x0C, 0x0C, 0x00),
    '/': (0x01, 0x02, 0x04, 0x04, 0x08, 0x10, 0x00),
    '(': (0x02, 0x04, 0x08, 0x08, 0x08, 0x04, 0x02),
    ')': (0x08, 0x04, 0x02, 0x02, 0x02, 0x04, 0x08),
    '=': (0x00, 0x00, 0x1F, 0x00, 0x1F, 0x00, 0x00),
    ',': (0x00, 0x00, 0x00, 0x00, 0x04, 0x04, 0x08),
    '|': (0x04, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04),
    '°': (0x06, 0x09, 0x09, 0x06, 0x00, 0x00, 0x00),
    '·': (0x00, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00),
    '0': (0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E),
    '1': (0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E),
    '2': (0x0E, 0x11, 0x01, 0x06, 0x08, 0x10, 0x1F),
    '3': (0x0E, 0x11, 0x01, 0x06, 0x01, 0x11, 0x0E),
    '4': (0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02),
    '5': (0x1F, 0x10, 0x1E, 0x01, 0x01, 0x11, 0x0E),
    '6': (0x06, 0x08, 0x10, 0x1E, 0x11, 0x11, 0x0E),
    '7': (0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08),
    '8': (0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E),
    '9': (0x0E, 0x11, 0x11, 0x0F, 0x01, 0x02, 0x0C),
    'A': (0x0E, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11),
    'B': (0x1E, 0x11, 0x11, 0x1E, 0x11, 0x11, 0x1E),
    'C': (0x0E, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0E),
    'D': (0x1C, 0x12, 0x11, 0x11, 0x11, 0x12, 0x1C),
    'E': (0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F),
    'F': (0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10),
    'G': (0x0E, 0x11, 0x10, 0x17, 0x11, 0x11, 0x0F),
    'H': (0x11, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11),
    'I': (0x0E, 0x04, 0x04, 0x04, 0x04, 0x04, 0x0E),
    'J': (0x07, 0x02, 0x02, 0x02, 0x02, 0x12, 0x0C),
    'K': (0x11, 0x12, 0x14, 0x18, 0x14, 0x12, 0x11),
    'L': (0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1F),
    'M': (0x11, 0x1B, 0x15, 0x15, 0x11, 0x11, 0x11),
    'N': (0x11, 0x19, 0x15, 0x13, 0x11, 0x11, 0x11),
    'O': (0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E),
    'P': (0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10),
    'Q': (0x0E, 0x11, 0x11, 0x11, 0x15, 0x12, 0x0D),
    'R': (0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11),
    'S': (0x0F, 0x10, 0x10, 0x0E, 0x01, 0x01, 0x1E),
    'T': (0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04),
    'U': (0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E),
    'V': (0x11, 0x11, 0x11, 0x11, 0x11, 0x0A, 0x04),
    'W': (0x11, 0x11, 0x11, 0x15, 0x15, 0x1B, 0x11),
    'X': (0x11, 0x11, 0x0A, 0x04, 0x0A, 0x11, 0x11),
    'Y': (0x11, 0x11, 0x0A, 0x04, 0x04, 0x04, 0x04),
    'Z': (0x1F, 0x01, 0x02, 0x04, 0x08, 0x10, 0x1F),
}


def _clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else (hi if v > hi else v)


def _mix(a: float, b: float, t: float) -> float:
    return a + (b - a) * t


def _smoothstep(e0: float, e1: float, x: float) -> float:
    t = _clamp((x - e0) / (e1 - e0), 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


# ==================== 原生 PNG 写入与无损 JPG 解码 ====================
def _png_chunk(ctype: bytes, payload: bytes) -> bytes:
    crc = zlib.crc32(ctype + payload) & 0xFFFFFFFF
    return struct.pack(">I", len(payload)) + ctype + payload + struct.pack(">I", crc)


def write_png(filepath: str, w: int, h: int, channels: int, pixels: bytes):
    """写入 8-bit PNG（channels=1 灰度 / 3 RGB / 4 RGBA）。"""
    ctype_map = {1: 0, 3: 2, 4: 6}
    color_type = ctype_map[channels]
    ihdr = struct.pack(">IIBBBBB", w, h, 8, color_type, 0, 0, 0)
    stride = w * channels
    raw = bytearray(h * (1 + stride))
    for y in range(h):
        row_off = y * (1 + stride)
        raw[row_off] = 0
        src_off = y * stride
        raw[row_off + 1:row_off + 1 + stride] = pixels[src_off:src_off + stride]
    idat = zlib.compress(bytes(raw), level=6)
    os.makedirs(os.path.dirname(os.path.abspath(filepath)), exist_ok=True)
    with open(filepath, "wb") as f:
        f.write(b"\x89PNG\r\n\x1a\n")
        f.write(_png_chunk(b"IHDR", ihdr))
        f.write(_png_chunk(b"IDAT", idat))
        f.write(_png_chunk(b"IEND", b""))


def _read_bmp24(filepath: str) -> tuple[int, int, bytearray]:
    with open(filepath, "rb") as f:
        data = f.read()
    if data[:2] != b"BM":
        raise ValueError(f"非有效 BMP 文件: {filepath}")
    pixel_off = struct.unpack_from("<I", data, 10)[0]
    w, h_signed = struct.unpack_from("<ii", data, 18)
    bpp = struct.unpack_from("<H", data, 28)[0]
    if bpp != 24:
        raise ValueError(f"仅支持 24-bit BMP，实际 bpp={bpp}")
    top_down = h_signed < 0
    h = abs(h_signed)
    row_stride = (w * 3 + 3) & ~3
    out = bytearray(w * h * 3)
    for y in range(h):
        src_y = y if top_down else (h - 1 - y)
        s_off = pixel_off + src_y * row_stride
        d_off = y * w * 3
        row = data[s_off:s_off + w * 3]
        out[d_off:d_off + w * 3:3] = row[2::3]
        out[d_off + 1:d_off + w * 3:3] = row[1::3]
        out[d_off + 2:d_off + w * 3:3] = row[0::3]
    return w, h, out


def load_image_rgb(filepath: str) -> tuple[int, int, bytearray]:
    """无损解码任意 JPG/PNG 为 (w, h, RGB bytearray)。"""
    if HAS_PIL:
        im = _PILImage.open(filepath).convert("RGB")
        return im.width, im.height, bytearray(im.tobytes())

    with tempfile.TemporaryDirectory() as td:
        bmp_path = os.path.join(td, "decoded.bmp")
        ps_cmd = (
            "Add-Type -AssemblyName System.Drawing; "
            f"$src = [System.Drawing.Bitmap]::FromFile('{filepath}'); "
            "$dst = New-Object System.Drawing.Bitmap($src.Width, $src.Height, [System.Drawing.Imaging.PixelFormat]::Format24bppRgb); "
            "$g = [System.Drawing.Graphics]::FromImage($dst); "
            "$g.DrawImage($src, 0, 0, $src.Width, $src.Height); "
            "$g.Dispose(); $src.Dispose(); "
            f"$dst.Save('{bmp_path}', [System.Drawing.Imaging.ImageFormat]::Bmp); "
            "$dst.Dispose()"
        )
        res = subprocess.run(["powershell", "-NoProfile", "-Command", ps_cmd], capture_output=True, text=True)
        if res.returncode != 0:
            raise RuntimeError(f"图片解码失败 ({filepath}): {res.stderr}")
        return _read_bmp24(bmp_path)


def resize_rgb_area(src: bytearray, sw: int, sh: int, dw: int, dh: int) -> bytearray:
    """高质量面积盒滤波重采样（零高频摩尔纹）。"""
    if sw == dw and sh == dh:
        return bytearray(src)
    out = bytearray(dw * dh * 3)
    rx = sw / float(dw)
    ry = sh / float(dh)
    for y in range(dh):
        sy0 = y * ry
        sy1 = (y + 1) * ry
        iy0 = int(math.floor(sy0))
        iy1 = min(sh - 1, int(math.ceil(sy1)) - 1)
        if iy1 < iy0:
            iy1 = iy0
        y_weights = []
        for iy in range(iy0, iy1 + 1):
            wy = min(sy1, iy + 1.0) - max(sy0, float(iy))
            if wy > 0.0:
                y_weights.append((iy * sw * 3, wy))
        dst_row = y * dw * 3
        for x in range(dw):
            sx0 = x * rx
            sx1 = (x + 1) * rx
            ix0 = int(math.floor(sx0))
            ix1 = min(sw - 1, int(math.ceil(sx1)) - 1)
            if ix1 < ix0:
                ix1 = ix0
            sr = sg = sb = sw_sum = 0.0
            for r_off, wy in y_weights:
                for ix in range(ix0, ix1 + 1):
                    wx = min(sx1, ix + 1.0) - max(sx0, float(ix))
                    if wx <= 0.0:
                        continue
                    w_tot = wx * wy
                    idx = r_off + ix * 3
                    sr += src[idx] * w_tot
                    sg += src[idx + 1] * w_tot
                    sb += src[idx + 2] * w_tot
                    sw_sum += w_tot
            inv = 1.0 / max(1e-6, sw_sum)
            di = dst_row + x * 3
            out[di] = int(sr * inv + 0.5)
            out[di + 1] = int(sg * inv + 0.5)
            out[di + 2] = int(sb * inv + 0.5)
    return out


def resize_rgba_premul_area(src_rgba: bytearray, sw: int, sh: int, dw: int, dh: int) -> bytearray:
    """Premultiplied Alpha 面积盒滤波重采样，100% 杜绝透明绿幕背景向前景边缘渗色。"""
    if sw == dw and sh == dh:
        return bytearray(src_rgba)
    out = bytearray(dw * dh * 4)
    rx = sw / float(dw)
    ry = sh / float(dh)
    for y in range(dh):
        sy0 = y * ry
        sy1 = (y + 1) * ry
        iy0 = int(math.floor(sy0))
        iy1 = min(sh - 1, int(math.ceil(sy1)) - 1)
        if iy1 < iy0:
            iy1 = iy0
        y_weights = []
        for iy in range(iy0, iy1 + 1):
            wy = min(sy1, iy + 1.0) - max(sy0, float(iy))
            if wy > 0.0:
                y_weights.append((iy * sw * 4, wy))
        dst_row = y * dw * 4
        for x in range(dw):
            sx0 = x * rx
            sx1 = (x + 1) * rx
            ix0 = int(math.floor(sx0))
            ix1 = min(sw - 1, int(math.ceil(sx1)) - 1)
            if ix1 < ix0:
                ix1 = ix0
            sr = sg = sb = sa = sw_sum = 0.0
            for r_off, wy in y_weights:
                for ix in range(ix0, ix1 + 1):
                    wx = min(sx1, ix + 1.0) - max(sx0, float(ix))
                    if wx <= 0.0:
                        continue
                    w_tot = wx * wy
                    idx = r_off + ix * 4
                    a = src_rgba[idx + 3] / 255.0
                    wa = w_tot * a
                    sr += src_rgba[idx] * wa
                    sg += src_rgba[idx + 1] * wa
                    sb += src_rgba[idx + 2] * wa
                    sa += wa
                    sw_sum += w_tot
            di = dst_row + x * 4
            a_out = sa / max(1e-6, sw_sum)
            if sa > 1e-5 and a_out > 0.004:
                inv_a = 1.0 / sa
                r_u = sr * inv_a
                g_u = sg * inv_a
                b_u = sb * inv_a
                # 严守 0 绿溢铁律：G <= max(R, B)
                g_lim = r_u if r_u >= b_u else b_u
                if g_u > g_lim:
                    g_u = g_lim
                out[di] = 255 if r_u > 255.0 else int(r_u + 0.5)
                out[di + 1] = 255 if g_u > 255.0 else int(g_u + 0.5)
                out[di + 2] = 255 if b_u > 255.0 else int(b_u + 0.5)
                out[di + 3] = 255 if a_out >= 1.0 else int(a_out * 255.0 + 0.5)
            else:
                out[di] = 0
                out[di + 1] = 0
                out[di + 2] = 0
                out[di + 3] = 0
    return out


# ==================== RGB888 -> RGB565 大端编码 (IGN 非周期抗莫尔抖动) ====================
def encode_rgb565_be(rgb: bytearray, w: int, h: int, dither_strength: float = 0.85, alpha_mask: bytearray | None = None) -> bytearray:
    """
    编码为 RGB565 大端字节序 (Big-Endian)，施加非周期 Interleaved Gradient Noise (IGN) 轻抖动：
    - 消除高空深海蓝渐变与云海在 16-bit RGB565 下的阶梯色带；
    - 非周期分布确保 3:2 区域滤波或 1:1 渲染均零莫尔网格；
    - 若提供 alpha_mask，全透明像素 (a==0) 清零为 0x0000。
    """
    out = bytearray(w * h * 2)
    dst = 0
    s_rb = 7.5 * dither_strength
    s_g = 3.5 * dither_strength
    for y in range(h):
        row3 = y * w * 3
        row1 = y * w
        y_term = 0.00583715 * y
        for x in range(w):
            if alpha_mask is not None and alpha_mask[row1 + x] == 0:
                out[dst] = 0
                out[dst + 1] = 0
                dst += 2
                continue
            d = (52.9829189 * ((0.06711056 * x + y_term) % 1.0)) % 1.0 - 0.5
            idx = row3 + x * 3
            r = rgb[idx] + d * s_rb
            g = rgb[idx + 1] + d * s_g
            b = rgb[idx + 2] + d * s_rb
            ri = 0 if r < 0 else (255 if r > 255 else int(r + 0.5))
            gi = 0 if g < 0 else (255 if g > 255 else int(g + 0.5))
            bi = 0 if b < 0 else (255 if b > 255 else int(b + 0.5))
            val = ((ri & 0xF8) << 8) | ((gi & 0xFC) << 3) | (bi >> 3)
            out[dst] = (val >> 8) & 0xFF
            out[dst + 1] = val & 0xFF
            dst += 2
    return out


def decode_rgb565_be_to_rgb(buf_be: bytearray, w: int, h: int) -> bytearray:
    out = bytearray(w * h * 3)
    for i in range(w * h):
        v = (buf_be[i * 2] << 8) | buf_be[i * 2 + 1]
        out[i * 3] = ((v >> 11) & 0x1F) * 255 // 31
        out[i * 3 + 1] = ((v >> 5) & 0x3F) * 255 // 63
        out[i * 3 + 2] = (v & 0x1F) * 255 // 31
    return out


# ==================== 段 1: 远景哈苏珠峰分析 (峰尖锚点 + 纯天空底界 + 天际线) ====================
def analyze_everest_peak(rgb: bytearray, w: int, h: int) -> tuple[int, int, int, list]:
    """
    分析远景哈苏珠峰 720x720 原画，返回：
    (peak_x, peak_y, peak_sky_row, sky_y_per_col)
    """
    sky_profile = []
    for y in range(h):
        r_acc = g_acc = b_acc = 0.0
        cnt = 0
        for x in (10, 22, 36, w - 37, w - 23, w - 11):
            idx = (y * w + x) * 3
            r, g, b = rgb[idx], rgb[idx + 1], rgb[idx + 2]
            if b > r + 25 and r < 65:
                r_acc += r
                g_acc += g
                b_acc += b
                cnt += 1
        if cnt > 0:
            sky_profile.append((r_acc / cnt, g_acc / cnt, b_acc / cnt))
        elif sky_profile:
            sky_profile.append(sky_profile[-1])
        else:
            sky_profile.append((4.0, 26.0, 62.0))

    sky_y = [int(h * 0.65)] * w
    for x in range(w):
        found = int(h * 0.70)
        for y in range(int(h * 0.16), int(h * 0.78)):
            sr, sg, sb = sky_profile[y]
            idx = (y * w + x) * 3
            r, g, b = rgb[idx], rgb[idx + 1], rgb[idx + 2]
            if (r - sr > 24) or (abs(r - sr) + abs(g - sg) + abs(b - sb) > 65):
                found = y
                break
        sky_y[x] = found

    x_lo, x_hi = int(w * 0.35), int(w * 0.65)
    min_y = min(sky_y[x_lo:x_hi])
    peak_xs = [x for x in range(x_lo, x_hi) if sky_y[x] <= min_y + 1]
    peak_x = int(round(sum(peak_xs) / max(1, len(peak_xs))))
    peak_y = min_y
    # 纯天空底界安全行（留 7px 裕量，保证 0..peak_sky_row 100% 为纯净深海蓝高空）
    peak_sky_row = max(0, min(sky_y) - 7)
    return peak_x, peak_y, peak_sky_row, sky_y


# ==================== 段 2 & 3: 近景峡谷绿幕抠像 + 0 绿溢 + 暖金晨光前后调和 ====================
def build_foreground_ridge_v3(
    src_rgb: bytearray,
    sw: int,
    sh: int,
    full_sz: int = FG_FULL_SZ,
    y_offset: int = FG_Y_OFFSET,
    out_h: int = FG_H,
) -> tuple[bytearray, bytearray, dict]:
    """
    1024x1024 全分辨率专业绿幕抠像 + 0 绿溢 + 电影级暖金晨光调和：
    1. Color-Difference Keying + 1px 边界收缩消除 JPEG 4:2:0 绿振铃；
    2. 严格 Despill (G <= max(R, B))，彻底清除 1px 绿毛边；
    3. 电影级前后光影调和：
       - 将原过狠冷暗回调 ~35% (0.80 / 0.82 / 0.85)，保留“近略沉、远亮金”的大气纵深同时不再冷黑跳脱；
       - 向左上受光雪坡与高耸岩脊高光面轻度补一抹同源日出暖金晨光反光（Warm Alpenglow Rim & Highlight Tint），
         令前后山峰真正沐浴在同一个日出太阳下；
       - 底部最下 13% 平滑沉入暗黑，无缝衔接最外圈物理黑框！
    4. Premultiplied Alpha 面积滤波下采样至 460x460 后裁剪有效下半区 460x280 (y=180..459)。
    """
    n_pix = sw * sh
    alpha_raw = bytearray(n_pix)
    rgba = bytearray(n_pix * 4)

    # Pass 1: 全分辨率色差抠像
    for i in range(n_pix):
        i3 = i * 3
        r = src_rgb[i3]
        g = src_rgb[i3 + 1]
        b = src_rgb[i3 + 2]
        rb_max = r if r >= b else b
        g_ex = g - rb_max
        if g_ex >= 52:
            alpha_raw[i] = 0
        elif g_ex <= 14:
            alpha_raw[i] = 255
        else:
            t = (52 - g_ex) / 38.0
            alpha_raw[i] = int((t * t * (3.0 - 2.0 * t)) * 255.0 + 0.5)

    # Pass 2: 1px 边缘安全收缩（消除 JPEG 8x8 绿幕块振铃）
    alpha_clean = bytearray(alpha_raw)
    for y in range(1, sh - 1):
        row = y * sw
        for x in range(1, sw - 1):
            a_c = alpha_raw[row + x]
            if a_c == 0:
                continue
            a_min = min(
                alpha_raw[row + x - 1], alpha_raw[row + x + 1],
                alpha_raw[row - sw + x], alpha_raw[row + sw + x],
                alpha_raw[row - sw + x - 1], alpha_raw[row - sw + x + 1],
                alpha_raw[row + sw + x - 1], alpha_raw[row + sw + x + 1],
            )
            if a_min < 255:
                if a_min == 0 and a_c < 220:
                    alpha_clean[row + x] = 0
                else:
                    a_new = int(a_c * 0.35 + a_min * 0.65)
                    alpha_clean[row + x] = 0 if a_new < 20 else a_new

    # Pass 3: 严格 Despill + 电影级暖金晨光前后调和
    for y in range(sh):
        vy = y / float(sh)
        # 底部最下 13% 平滑沉入近黑暗影，无缝融入最外缘 #030508 物理黑框
        bot_shade = 1.0 - 0.68 * _smoothstep(0.86, 1.00, vy)
        # 高度受光衰减（山脊上部更容易沐浴到日出暖金晨光，谷底保留柔和大气阴影）
        upper_sun = _smoothstep(0.92, 0.42, vy)
        # 回调冷暗 ~35%：基础明度通透自然 (0.80 / 0.82 / 0.85)，仍比远处主峰低 ~16% 维持强烈立体纵深
        r_gain = 0.80 * bot_shade
        g_gain = 0.82 * bot_shade
        b_gain = 0.86 * bot_shade

        row = y * sw
        for x in range(sw):
            idx = row + x
            a = alpha_clean[idx]
            if a == 0:
                continue
            i3 = idx * 3
            r = src_rgb[i3]
            g = src_rgb[i3 + 1]
            b = src_rgb[i3 + 2]

            # 1) 严格 0 绿溢 Despill
            rb_max = r if r >= b else b
            spill = g - rb_max
            if spill > 0:
                g = rb_max
                if spill > 6:
                    rb_avg = (r + b) >> 1
                    g = int(g * 0.45 + rb_avg * 0.55)

            # 2) 半透明山脊边轻微去亮边（带暖灰中性过渡，不再发死蓝边）
            if a < 245:
                et = a / 245.0
                r = int(r * et + 26.0 * (1.0 - et))
                g = int(g * et + 28.0 * (1.0 - et))
                b = int(b * et + 36.0 * (1.0 - et))

            # 3) 电影级前后统一光影调和：同源日出暖金晨光反光（Warm Alpenglow Rim & Highlight Tint）
            vx = x / float(sw)
            lum = (0.30 * r + 0.59 * g + 0.11 * b) / 255.0
            # 左上主朝阳方向（与哈苏珠峰日照方向一致：左侧雪脊受光更暖、右侧高脊顶部微暖！）
            sun_dir_w = 1.0 - 0.34 * vx
            # 亮雪面与受光岩脊自然染上柔和的琥珀暖金反光，暗岩裂隙保留清冽微冷阴影
            warm_hi = _smoothstep(0.24, 0.78, lum) * upper_sun * sun_dir_w * bot_shade
            # 高脊外缘紧贴天空的一抹柔和暖金轮廓晨光 (Rim Glow)
            is_upper_rim = 1.0 if (y >= 4 and alpha_clean[idx - 4 * sw] == 0) else 0.0
            rim_warm = is_upper_rim * upper_sun * (0.45 + 0.55 * sun_dir_w) * 0.45

            warm_tot = warm_hi + rim_warm
            rf = r * r_gain + warm_tot * 38.0
            gf = g * g_gain + warm_tot * 17.0
            bf = b * b_gain - warm_tot * 9.0

            rf = _clamp(rf, 0.0, 255.0)
            gf = _clamp(gf, 0.0, 255.0)
            bf = _clamp(bf, 0.0, 255.0)
            # 二次严守 0 绿溢铁律
            gl = rf if rf >= bf else bf
            if gf > gl:
                gf = gl

            i4 = idx * 4
            rgba[i4] = int(rf + 0.5)
            rgba[i4 + 1] = int(gf + 0.5)
            rgba[i4 + 2] = int(bf + 0.5)
            rgba[i4 + 3] = a

    # Pass 4: Premultiplied Alpha 面积滤波下采样至 460x460
    fg_460 = resize_rgba_premul_area(rgba, sw, sh, full_sz, full_sz)

    # 校验 y_offset 以上全部透明（确保裁剪 460x280 零有效像素丢失）
    top_non_zero = full_sz
    for y in range(full_sz):
        row = y * full_sz * 4
        if any(fg_460[row + x * 4 + 3] > 0 for x in range(full_sz)):
            top_non_zero = y
            break
    if top_non_zero < y_offset:
        raise RuntimeError(f"近景非零顶行 {top_non_zero} 小于 fg_y_offset={y_offset}，请调整裁剪偏移")

    # 裁剪有效下半区 460x280 -> 分离 RGB888 与 Alpha8
    fg_rgb = bytearray(full_sz * out_h * 3)
    fg_alpha = bytearray(full_sz * out_h)
    spill_cnt = 0
    solid_cnt = 0
    for y in range(out_h):
        src_row = (y + y_offset) * full_sz * 4
        dst_r3 = y * full_sz * 3
        dst_r1 = y * full_sz
        for x in range(full_sz):
            si = src_row + x * 4
            a = fg_460[si + 3]
            fg_alpha[dst_r1 + x] = a
            if a > 0:
                solid_cnt += 1
                r, g, b = fg_460[si], fg_460[si + 1], fg_460[si + 2]
                if g > (r if r >= b else b):
                    spill_cnt += 1
                di3 = dst_r3 + x * 3
                fg_rgb[di3] = r
                fg_rgb[di3 + 1] = g
                fg_rgb[di3 + 2] = b

    stats = {"top_non_zero_y": top_non_zero, "solid_pixels": solid_cnt, "spill_pixels": spill_cnt}
    return fg_rgb, fg_alpha, stats


# ==================== 段 4 & 5: 中景 100% 横向无缝循环实拍云海 (512x220) ====================
def build_seamless_clouds_v3(
    src_rgb: bytearray,
    sw: int,
    sh: int,
    out_w: int = CLOUD_W,
    out_h: int = CLOUD_H,
    blend_w: int = 160,
) -> tuple[bytearray, bytearray, float]:
    """
    将纯黑底实拍积云原画预处理为 512x220 (RGB888 + Alpha8) 横向 100% 无缝循环云带：
    - 适配真机 1:1 行映射 (cloud_y_offset=136 -> 屏幕 y=136..355)：
      顶部柔和归 0 不挡金顶、中段饱满蓬松环绕珠峰山腰、底部自然柔散衔接谷底轻雾！
    - 160px 超宽余弦交叉羽化拼接，100% 无缝循环；
    - 亮度提取丝滑 Alpha + 去黑底反乘 (Unpremultiply)，薄纱云边透亮不发灰发黑。
    """
    # 裁剪有效云带并垂直预留顶部柔和羽化与底部柔散缓冲，适配 1:1 220px 垂直构图
    y0 = int(sh * 0.21)
    y1 = int(sh * 0.96)
    ch_crop = y1 - y0
    cropped = src_rgb[y0 * sw * 3:y1 * sw * 3]

    ext_w = out_w + blend_w
    scaled = resize_rgb_area(cropped, sw, ch_crop, ext_w, out_h)

    seamless_rgb = bytearray(out_w * out_h * 3)
    cos_lut = [0.5 - 0.5 * math.cos(math.pi * (x / float(blend_w))) for x in range(blend_w)]
    for y in range(out_h):
        s_row = y * ext_w * 3
        d_row = y * out_w * 3
        for x in range(out_w):
            di = d_row + x * 3
            if x < blend_w:
                w1 = cos_lut[x]
                w2 = 1.0 - w1
                i1 = s_row + x * 3
                i2 = s_row + (x + out_w) * 3
                seamless_rgb[di] = int(scaled[i1] * w1 + scaled[i2] * w2 + 0.5)
                seamless_rgb[di + 1] = int(scaled[i1 + 1] * w1 + scaled[i2 + 1] * w2 + 0.5)
                seamless_rgb[di + 2] = int(scaled[i1 + 2] * w1 + scaled[i2 + 2] * w2 + 0.5)
            else:
                i1 = s_row + x * 3
                seamless_rgb[di] = scaled[i1]
                seamless_rgb[di + 1] = scaled[i1 + 1]
                seamless_rgb[di + 2] = scaled[i1 + 2]

    cloud_rgb = bytearray(out_w * out_h * 3)
    cloud_alpha = bytearray(out_w * out_h)
    for y in range(out_h):
        vy = y / float(out_h)
        # 顶部 8% 与底部 14% 柔和淡出，杜绝水平截断硬边，底部与谷底轻雾丝滑衔接
        v_fade = _smoothstep(0.0, 0.08, vy) * _smoothstep(1.0, 0.86, vy)
        row3 = y * out_w * 3
        row1 = y * out_w
        for x in range(out_w):
            i3 = row3 + x * 3
            r = seamless_rgb[i3] / 255.0
            g = seamless_rgb[i3 + 1] / 255.0
            b = seamless_rgb[i3 + 2] / 255.0

            c_max = max(r, g, b)
            if c_max <= 0.024 or v_fade <= 0.001:
                continue

            a_raw = _smoothstep(0.024, 0.86, c_max ** 0.84)
            alpha = _clamp(a_raw * 0.92 * v_fade, 0.0, 0.93)
            if alpha < 0.006:
                continue

            # 去黑底反乘 (Unpremultiply)
            denom = max(alpha, 0.16)
            ur = _clamp(r / denom, 0.0, 1.0)
            ug = _clamp(g / denom, 0.0, 1.0)
            ub = _clamp(b / denom, 0.0, 1.0)

            # 薄纱云边向通透淡暖白/浅冰蓝柔滑收敛，叠在深海蓝天上晶莹清亮不发灰
            thin_t = _smoothstep(0.32, 0.04, alpha)
            ur = _mix(ur, 0.88, thin_t * 0.55)
            ug = _mix(ug, 0.90, thin_t * 0.55)
            ub = _mix(ub, 0.95, thin_t * 0.55)

            # 云顶向阳缘融入极克制的日出暖金晨光（与珠峰金顶及调和后的近景峡谷同源统一！）
            top_warm = _smoothstep(0.58, 0.12, vy) * _smoothstep(0.40, 0.85, c_max) * 0.16
            ur = _clamp(ur + top_warm * 0.24, 0.0, 1.0)
            ug = _clamp(ug + top_warm * 0.08, 0.0, 1.0)
            ub = _clamp(ub - top_warm * 0.06, 0.0, 1.0)

            cloud_rgb[i3] = int(ur * 255.0 + 0.5)
            cloud_rgb[i3 + 1] = int(ug * 255.0 + 0.5)
            cloud_rgb[i3 + 2] = int(ub * 255.0 + 0.5)
            cloud_alpha[row1 + x] = int(alpha * 255.0 + 0.5)

    seam_diff = sum(abs(cloud_alpha[y * out_w] - cloud_alpha[y * out_w + out_w - 1]) for y in range(out_h)) / float(out_h)
    return cloud_rgb, cloud_alpha, seam_diff


# ==================== EVST v3 打包与全量回读自校验 ====================
def pack_assets_bin_v3(
    out_path: str,
    peak_be: bytearray,
    fg_be: bytearray,
    fg_alpha: bytearray,
    cloud_be: bytearray,
    cloud_alpha: bytearray,
    peak_x: int,
    peak_y: int,
    fg_y_offset: int,
    cloud_y_offset: int,
    peak_sky_row: int,
) -> dict:
    """
    严格按 64 字节小端 EVST v3 协议打包 5 段连续数据，写盘后完整回读逐字节核验：
      offset 0 : uint32 magic = 0x54535645 ("EVST")
      offset 4 : uint32 version = 3
      offset 8 : uint16 peak_w(720), uint16 peak_h(720)
      offset 12: uint16 fg_w(460), uint16 fg_h(280)
      offset 16: uint16 cloud_w(512), uint16 cloud_h(220)
      offset 20: uint16 peak_x, uint16 peak_y
      offset 24: int16  fg_y_offset
      offset 26: int16  cloud_y_offset
      offset 28: uint16 peak_sky_row
      offset 30: uint16 flags = 0
      offset 32: uint32 data_size (5 段字节数总和 = 1,761,120)
      offset 36: uint32 crc32 (覆盖 offset 64 起 data_size 字节的 IEEE 802.3 CRC32)
      offset 40: uint8  reserved[24] = 0
    """
    assert len(peak_be) == PEAK_W * PEAK_H * 2
    assert len(fg_be) == FG_W * FG_H * 2
    assert len(fg_alpha) == FG_W * FG_H
    assert len(cloud_be) == CLOUD_W * CLOUD_H * 2
    assert len(cloud_alpha) == CLOUD_W * CLOUD_H

    payload = bytes(peak_be) + bytes(fg_be) + bytes(fg_alpha) + bytes(cloud_be) + bytes(cloud_alpha)
    data_size = len(payload)
    assert data_size == 1761120, f"5 段数据大小异常: {data_size}"
    crc = zlib.crc32(payload) & 0xFFFFFFFF

    fmt = "<IIHHHHHHHHhhHHII24s"
    assert struct.calcsize(fmt) == HEADER_SIZE
    header = struct.pack(
        fmt,
        EVST_MAGIC,
        EVST_VERSION,
        PEAK_W,
        PEAK_H,
        FG_W,
        FG_H,
        CLOUD_W,
        CLOUD_H,
        peak_x,
        peak_y,
        fg_y_offset,
        cloud_y_offset,
        peak_sky_row,
        0,  # flags
        data_size,
        crc,
        b"\x00" * 24,
    )
    assert len(header) == HEADER_SIZE

    os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)
    with open(out_path, "wb") as f:
        f.write(header)
        f.write(payload)

    # 全量回读逐字段核验
    with open(out_path, "rb") as f:
        blob = f.read()
    fields = struct.unpack(fmt, blob[:HEADER_SIZE])
    (
        r_magic, r_ver,
        r_pw, r_ph, r_fw, r_fh, r_cw, r_ch,
        r_px, r_py,
        r_fgy, r_cly, r_sky, r_flags,
        r_dsz, r_crc, r_res,
    ) = fields
    calc_crc = zlib.crc32(blob[HEADER_SIZE:]) & 0xFFFFFFFF

    assert len(blob) == HEADER_SIZE + 1761120 == 1761184
    assert r_magic == EVST_MAGIC
    assert r_ver == EVST_VERSION
    assert (r_pw, r_ph, r_fw, r_fh, r_cw, r_ch) == (PEAK_W, PEAK_H, FG_W, FG_H, CLOUD_W, CLOUD_H)
    assert (r_px, r_py, r_fgy, r_cly, r_sky, r_flags) == (peak_x, peak_y, fg_y_offset, cloud_y_offset, peak_sky_row, 0)
    assert r_dsz == 1761120
    assert r_crc == calc_crc
    assert r_res == b"\x00" * 24

    return {
        "file_size": len(blob),
        "data_size": r_dsz,
        "version": r_ver,
        "magic_hex": f"0x{r_magic:08X}",
        "crc32_hex": f"0x{r_crc:08X}",
        "peak_x": r_px,
        "peak_y": r_py,
        "fg_y_offset": r_fgy,
        "cloud_y_offset": r_cly,
        "peak_sky_row": r_sky,
    }


# ==================== V3 暗黑镜头深筒 + 调和光影 + 谷底轻雾前溢 四宫格预览渲染 ====================
def _sample_rgb_bilinear(img: bytearray, w: int, h: int, fx: float, fy: float) -> tuple[float, float, float]:
    fx = _clamp(fx, 0.0, w - 1.001)
    fy = _clamp(fy, 0.0, h - 1.001)
    x0 = int(fx)
    y0 = int(fy)
    wx = fx - x0
    wy = fy - y0
    wx0 = 1.0 - wx
    wy0 = 1.0 - wy
    r0 = y0 * w * 3
    r1 = (y0 + 1) * w * 3
    i00 = r0 + x0 * 3
    i10 = i00 + 3
    i01 = r1 + x0 * 3
    i11 = i01 + 3
    w00 = wx0 * wy0
    w10 = wx * wy0
    w01 = wx0 * wy
    w11 = wx * wy
    return (
        img[i00] * w00 + img[i10] * w10 + img[i01] * w01 + img[i11] * w11,
        img[i00 + 1] * w00 + img[i10 + 1] * w10 + img[i01 + 1] * w01 + img[i11 + 1] * w11,
        img[i00 + 2] * w00 + img[i10 + 2] * w10 + img[i01 + 2] * w01 + img[i11 + 2] * w11,
    )


def _sample_plane_bilinear(
    rgb: bytearray,
    alpha: bytearray,
    w: int,
    h: int,
    fx: float,
    fy: float,
    wrap_x: bool = False,
) -> tuple[float, float, float, float]:
    if wrap_x:
        fx = fx % w
    else:
        if fx < 0.0 or fx > w - 1.0:
            return 0.0, 0.0, 0.0, 0.0
    if fy < 0.0 or fy > h - 1.0:
        return 0.0, 0.0, 0.0, 0.0
    x0 = int(fx)
    y0 = int(fy)
    x1 = (x0 + 1) % w if wrap_x else min(w - 1, x0 + 1)
    y1 = min(h - 1, y0 + 1)
    wx = fx - x0
    wy = fy - y0
    wx0 = 1.0 - wx
    wy0 = 1.0 - wy
    r0_a = y0 * w
    r1_a = y1 * w
    a00 = alpha[r0_a + x0] * (wx0 * wy0)
    a10 = alpha[r0_a + x1] * (wx * wy0)
    a01 = alpha[r1_a + x0] * (wx0 * wy)
    a11 = alpha[r1_a + x1] * (wx * wy)
    a_sum = a00 + a10 + a01 + a11
    if a_sum <= 1e-3:
        return 0.0, 0.0, 0.0, 0.0
    inv_a = 1.0 / a_sum
    i00 = (r0_a + x0) * 3
    i10 = (r0_a + x1) * 3
    i01 = (r1_a + x0) * 3
    i11 = (r1_a + x1) * 3
    return (
        (rgb[i00] * a00 + rgb[i10] * a10 + rgb[i01] * a01 + rgb[i11] * a11) * inv_a,
        (rgb[i00 + 1] * a00 + rgb[i10 + 1] * a10 + rgb[i01 + 1] * a01 + rgb[i11 + 1] * a11) * inv_a,
        (rgb[i00 + 2] * a00 + rgb[i10 + 2] * a10 + rgb[i01 + 2] * a01 + rgb[i11 + 2] * a11) * inv_a,
        a_sum / 255.0,
    )


def _solve_ring_t(dx: float, dy: float, r_a: float, cx_a: float, cy_a: float, r_b: float, cx_b: float, cy_b: float) -> float:
    dcx = cx_b - cx_a
    dcy = cy_b - cy_a
    dr = r_b - r_a
    px = dx - cx_a
    py = dy - cy_a
    a = dcx * dcx + dcy * dcy - dr * dr
    b = -2.0 * (px * dcx + py * dcy + r_a * dr)
    c = px * px + py * py - r_a * r_a
    if abs(a) < 1e-6:
        return _clamp(-c / b if abs(b) > 1e-6 else 0.5, 0.0, 1.0)
    disc = b * b - 4.0 * a * c
    if disc < 0.0:
        return 0.5
    sd = math.sqrt(disc)
    t1 = (-b - sd) / (2.0 * a)
    t2 = (-b + sd) / (2.0 * a)
    if -0.01 <= t1 <= 1.01:
        return _clamp(t1, 0.0, 1.0)
    if -0.01 <= t2 <= 1.01:
        return _clamp(t2, 0.0, 1.0)
    return _clamp(t1 if abs(t1 - 0.5) < abs(t2 - 0.5) else t2, 0.0, 1.0)


def _shade_baffle_wall(ux: float, uy: float, t: float, base_dark: float, top_peak: float, dith: float) -> tuple[float, float, float]:
    top_light = max(0.0, 0.50 - 0.50 * uy) ** 1.45
    side_micro = math.exp(-((abs(ux) - 0.78) / 0.28) ** 2) * 0.14
    depth_atten = (1.0 - 0.58 * (t ** 1.15)) * (1.0 - 0.45 * _smoothstep(0.76, 1.0, t))
    lip = math.exp(-((t - 0.055) / 0.055) ** 2) * (0.28 + 0.72 * top_light)
    lum = (base_dark + top_peak * (top_light * 0.85 + side_micro) + 12.0 * lip) * depth_atten
    lum = _clamp(lum, 3.0, 46.0)
    return (
        _clamp(lum * 0.82 + dith, 2.0, 48.0),
        _clamp(lum * 0.94 + dith, 3.0, 54.0),
        _clamp(lum * 1.16 + dith, 5.0, 68.0),
    )


def render_v3_lens_viewport(
    ev_480_rgb: bytearray,
    ev_480_sky_y: list,
    ev_720_rgb: bytearray,
    peak_x_720: int,
    peak_y_720: int,
    cloud_rgb: bytearray,
    cloud_alpha: bytearray,
    cloud_y_offset: int,
    fg_rgb: bytearray,
    fg_alpha: bytearray,
    fg_y_offset: int,
    roll_deg: float,
    pitch_deg: float,
    cloud_u_px: float = 0.0,
    zoom_t: float = 0.0,
    show_hud: bool = False,
) -> bytearray:
    """
    1:1 真实 360x360 V3 满圆屏「暗黑镜头深筒 + 调和光影三层实拍」预览帧渲染：
    - 直接基于打包后的 RGB565 大端还原数据渲染，真实反映真机画质；
    - 落地谷底轻雾 ~20% 前溢衔接 + 流云靠近 R1=170 内筒壁 8px+ 径向柔化消散！
    """
    W = H = 360
    out = bytearray(W * H * 3)
    cx = cy = 179.5
    r_outer = 180.0
    r_outer2 = r_outer * r_outer

    zt = zoom_t * zoom_t * (3.0 - 2.0 * zoom_t)
    roll_n = _clamp(roll_deg / 16.0, -1.0, 1.0)
    pitch_n = _clamp(pitch_deg / 16.0, -1.0, 1.0)
    max_eye = 28.0 * (1.0 - 0.82 * zt)
    eye_x = roll_n * max_eye
    eye_y = pitch_n * max_eye

    # 3 道偏心暗黑消光阶梯暗环
    r1 = 170.0 + 26.0 * zt
    r2 = 160.0 + 36.0 * zt
    r0 = 148.0 + 48.0 * zt
    r1_sq, r2_sq, r0_sq = r1 * r1, r2 * r2, r0 * r0

    c1x, c1y = -0.34 * eye_x, -0.34 * eye_y
    c2x, c2y = -0.66 * eye_x, -0.66 * eye_y
    c0x, c0y = -1.00 * eye_x, -1.00 * eye_y

    use_zoom = zt > 0.5
    if use_zoom:
        ev_img = ev_720_rgb
        ev_sz = PEAK_W
        ev_cx = _clamp(float(peak_x_720), 182.0, PEAK_W - 183.0)
        ev_cy = _clamp(float(peak_y_720) - 36.0, 182.0, PEAK_H - 183.0)
        ev_eye_mul = 0.28
    else:
        ev_img = ev_480_rgb
        ev_sz = 480
        ev_cx = 240.0
        ev_cy = 224.0  # 主峰在 480x480 全景中居中微上，上方留足纯净深海蓝天空
        ev_eye_mul = 0.78

    cloud_alpha_mul = 0.94 if not use_zoom else 0.34
    fg_vis = 1.0 - _smoothstep(0.0, 0.75, zt)
    fg_cx = FG_W * 0.50
    fg_cy_full = FG_FULL_SZ * 0.505

    for y in range(H):
        dy = y - cy
        dy2 = dy * dy
        brow = BAYER_4X4[y & 3]
        row_off = y * W * 3
        for x in range(W):
            dx = x - cx
            d2 = dx * dx + dy2
            if d2 > r_outer2:
                out[row_off + x * 3] = 3
                out[row_off + x * 3 + 1] = 5
                out[row_off + x * 3 + 2] = 8
                continue

            r_pix = math.sqrt(d2)
            inv_rp = 1.0 / max(1.0, r_pix)
            ux, uy = dx * inv_rp, dy * inv_rp
            dith = brow[x & 3] * 1.15

            d0x, d0y = dx - c0x, dy - c0y
            d2x, d2y = dx - c2x, dy - c2y
            d1x, d1y = dx - c1x, dy - c1y
            in_r0 = (d0x * d0x + d0y * d0y) <= r0_sq
            in_r2 = (d2x * d2x + d2y * d2y) <= r2_sq
            in_r1 = (d1x * d1x + d1y * d1y) <= r1_sq

            # ---- Layer A (z=0.78~1.00): 远景哈苏珠峰 + 第 3 阶深底暗壁 ----
            if in_r2:
                ev_sx = ev_cx + dx + eye_x * ev_eye_mul
                ev_sy = ev_cy + dy + eye_y * ev_eye_mul
                rf, gf, bf = _sample_rgb_bilinear(ev_img, ev_sz, ev_sz, ev_sx, ev_sy)

                dist2 = math.sqrt(d2x * d2x + d2y * d2y)
                if not use_zoom:
                    sx_i = int(_clamp(ev_sx, 0.0, ev_sz - 1.0))
                    mtn_blend = _smoothstep(ev_480_sky_y[sx_i] - 1.5, ev_480_sky_y[sx_i] + 3.5, ev_sy)
                    if not in_r0:
                        t_deep = _solve_ring_t(dx, dy, r2, c2x, c2y, r0, c0x, c0y)
                        wr, wg, wb = _shade_baffle_wall(ux, uy, t_deep, base_dark=4.5, top_peak=14.0, dith=dith)
                        sky_wall_a = 1.0 - mtn_blend
                        rf = _mix(rf, wr, sky_wall_a)
                        gf = _mix(gf, wg, sky_wall_a)
                        bf = _mix(bf, wb, sky_wall_a)
                    else:
                        dist0 = math.sqrt(d0x * d0x + d0y * d0y)
                        if dist0 > r0 - 11.0:
                            ao_t = _clamp((dist0 - (r0 - 11.0)) / 11.0, 0.0, 1.0)
                            ao_m = 1.0 - 0.54 * (ao_t * ao_t) * (1.0 - 0.72 * mtn_blend)
                            rf *= ao_m
                            gf *= ao_m
                            bf *= ao_m
                    if dist2 > r2 - 8.0:
                        ao2 = 1.0 - 0.44 * ((dist2 - (r2 - 8.0)) / 8.0) ** 2
                        rf *= ao2
                        gf *= ao2
                        bf *= ao2
            elif in_r1:
                t2 = _solve_ring_t(dx, dy, r1, c1x, c1y, r2, c2x, c2y)
                rf, gf, bf = _shade_baffle_wall(ux, uy, t2, base_dark=6.0, top_peak=24.0, dith=dith)
            else:
                t1 = _solve_ring_t(dx, dy, r_outer, 0.0, 0.0, r1, c1x, c1y)
                rf, gf, bf = _shade_baffle_wall(ux, uy, t1, base_dark=4.0, top_peak=28.0, dith=dith)

            # ---- 低调 1.5px 消光阶梯脊线 ----
            if not use_zoom:
                dist2 = math.sqrt(d2x * d2x + d2y * d2y)
                dist1 = math.sqrt(d1x * d1x + d1y * d1y)
                top_f = max(0.0, 0.50 - 0.50 * uy) ** 1.35
                if abs(dist2 - r2) < 1.8:
                    ridge2 = math.exp(-((dist2 - r2) / 0.78) ** 2) * (0.20 + 0.80 * top_f)
                    a_r2 = ridge2 * 0.62
                    rf = _mix(rf, 10.0 + 28.0 * top_f, a_r2)
                    gf = _mix(gf, 13.0 + 34.0 * top_f, a_r2)
                    bf = _mix(bf, 18.0 + 44.0 * top_f, a_r2)
                if abs(dist1 - r1) < 1.8:
                    ridge1 = math.exp(-((dist1 - r1) / 0.78) ** 2) * (0.22 + 0.78 * top_f)
                    a_r1 = ridge1 * 0.68
                    rf = _mix(rf, 12.0 + 34.0 * top_f, a_r1)
                    gf = _mix(gf, 15.0 + 40.0 * top_f, a_r1)
                    bf = _mix(bf, 21.0 + 50.0 * top_f, a_r1)

            # ---- Layer D (z=0.50): 中景实拍流云（1:1 垂直行映射 + R1=170 内缘 18px 径向平滑柔化消除任何切口！）----
            cr_s = cg_s = cb_s = ca_s = 0.0
            if in_r1:
                cl_y0 = float(cloud_y_offset) if not use_zoom else 238.0
                cv = (y + eye_y * (0.50 if not use_zoom else 0.18)) - cl_y0
                if 0.0 <= cv < CLOUD_H - 1.0:
                    cu = (x + eye_x * (0.50 if not use_zoom else 0.18)) + cloud_u_px
                    cr_s, cg_s, cb_s, ca_s = _sample_plane_bilinear(cloud_rgb, cloud_alpha, CLOUD_W, CLOUD_H, cu, cv, wrap_x=True)
                    ca_eff = ca_s * cloud_alpha_mul
                    if ca_eff > 0.004:
                        # 靠近 R1=170 内筒壁外缘做宽柔径向羽化消散（最外 8px+ 彻底平滑归零，消除 3 点钟弧形切口！）
                        dist1 = math.sqrt(d1x * d1x + d1y * d1y)
                        if not use_zoom and dist1 > r1 - 22.0:
                            c_wall = _clamp((r1 - 3.0 - dist1) / 19.0, 0.0, 1.0)
                            fade_w = c_wall * c_wall * (3.0 - 2.0 * c_wall)
                            shade_c = 0.28 + 0.72 * c_wall
                            cr_s *= shade_c
                            cg_s *= shade_c
                            cb_s *= shade_c
                            ca_eff *= fade_w
                            ca_s *= fade_w
                        rf = rf * (1.0 - ca_eff) + cr_s * ca_eff
                        gf = gf * (1.0 - ca_eff) + cg_s * ca_eff
                        bf = bf * (1.0 - ca_eff) + cb_s * ca_eff

            # ---- Layer E (z=0.24): 调和暖金晨光后的近景昆布冰川 V 型峡谷 ----
            if fg_vis > 0.01:
                fg_sx = fg_cx + dx + eye_x * 0.24
                fg_sy_full = fg_cy_full + dy + eye_y * 0.24
                fg_sy = fg_sy_full - float(fg_y_offset)
                if 0.0 <= fg_sy < FG_H - 1.0:
                    fr, fg_c, fb, fa = _sample_plane_bilinear(fg_rgb, fg_alpha, FG_W, FG_H, fg_sx, fg_sy, wrap_x=False)
                    fa *= fg_vis
                    if fa > 0.004:
                        rf = rf * (1.0 - fa) + fr * fa
                        gf = gf * (1.0 - fa) + fg_c * fa
                        bf = bf * (1.0 - fa) + fb * fa

                        # ---- 谷底轻雾前溢衔接（极克制 ~18%~22% 暖白实拍晨雾漫过前山谷底最下缘，打破剪纸感！）----
                        if not use_zoom and ca_s > 0.02 and y > 228:
                            # 仅在谷底低洼区域 (y=232..338) 且居中柔和漫溢（两侧高耸岩脊保持 0 雾锐利！）
                            v_valley = _smoothstep(230.0, 290.0, float(y)) * _smoothstep(352.0, 312.0, float(y))
                            h_valley = math.exp(-((dx + eye_x * 0.24) / 128.0) ** 2)
                            spill_a = ca_s * v_valley * (0.45 + 0.55 * h_valley) * 0.22 * fa
                            if spill_a > 0.003:
                                # 柔和暖白晨雾轻覆谷底，令三层山海浑然长在同一个喜马拉雅大气场
                                mr = _mix(cr_s, 238.0, 0.30)
                                mg = _mix(cg_s, 234.0, 0.30)
                                mb = _mix(cb_s, 232.0, 0.30)
                                rf = rf * (1.0 - spill_a) + mr * spill_a
                                gf = gf * (1.0 - spill_a) + mg * spill_a
                                bf = bf * (1.0 - spill_a) + mb * spill_a

            # ---- 最外缘暗黑表口平滑融合进 #030508（严禁发白亮银圈！）----
            if r_pix > r_outer - 16.0:
                t_edge = _clamp((r_pix - (r_outer - 16.0)) / 16.0, 0.0, 1.0)
                e_fade = 1.0 - (t_edge * t_edge * (0.35 + 0.65 * t_edge))
                rf = rf * e_fade + 3.0 * (1.0 - e_fade)
                gf = gf * e_fade + 5.0 * (1.0 - e_fade)
                bf = bf * e_fade + 8.0 * (1.0 - e_fade)

            out[row_off + x * 3] = 255 if rf > 255.0 else (0 if rf < 0.0 else int(rf + 0.5))
            out[row_off + x * 3 + 1] = 255 if gf > 255.0 else (0 if gf < 0.0 else int(gf + 0.5))
            out[row_off + x * 3 + 2] = 255 if bf > 255.0 else (0 if bf < 0.0 else int(bf + 0.5))

    # ---- 推镜山顶模式：全周 1px 细腻玻璃描边毛玻璃 Open-Meteo 气象卡片 ----
    if show_hud:
        for y in range(44, 179):
            for x in range(62, 299):
                dx = x - 180.0
                dy = y - 180.0
                if dx * dx + dy * dy > 168.0 * 168.0:
                    continue
                qx = abs(x - 180.0) - 96.0
                qy = abs(y - 111.0) - 45.0
                sdf = math.sqrt(max(0.0, qx) ** 2 + max(0.0, qy) ** 2) + min(max(qx, qy), 0.0) - 22.0
                if sdf > 0.0:
                    continue
                idx = (y * W + x) * 3
                if sdf > -1.2:
                    top_b = _clamp(1.0 - (y - 44.0) / 135.0, 0.0, 1.0)
                    br = 34.0 + 30.0 * top_b
                    bg = 56.0 + 44.0 * top_b
                    bb = 88.0 + 58.0 * top_b
                    out[idx] = int(out[idx] * 0.55 + br * 0.45)
                    out[idx + 1] = int(out[idx + 1] * 0.55 + bg * 0.45)
                    out[idx + 2] = int(out[idx + 2] * 0.55 + bb * 0.45)
                else:
                    out[idx] = int(out[idx] * 0.42 + 6)
                    out[idx + 1] = int(out[idx + 1] * 0.42 + 12)
                    out[idx + 2] = int(out[idx + 2] * 0.42 + 24)
        _draw_text(out, W, H, 102, 58, "MT. EVEREST 8848M", (176, 218, 255), scale=1)
        _draw_text(out, W, H, 100, 82, "-24.5°C", (255, 250, 238), scale=3)
        _draw_text(out, W, H, 94, 126, "WIND 42 KM/H  CLEAR", (196, 228, 250), scale=1)
        for dyy in range(-3, 4):
            for dxx in range(-3, 4):
                if dxx * dxx + dyy * dyy <= 8:
                    ii = ((153 + dyy) * W + (116 + dxx)) * 3
                    out[ii], out[ii + 1], out[ii + 2] = 74, 240, 152
        _draw_text(out, W, H, 126, 150, "LIVE · OPEN-METEO", (142, 242, 192), scale=1)

    return out


def _draw_text(buf: bytearray, W: int, H: int, x0: int, y0: int, text: str, color: tuple[int, int, int], scale: int = 1):
    cr, cg, cb = color
    cx = x0
    for ch in text.upper():
        glyph = FONT_5X7.get(ch, FONT_5X7[' '])
        for row_i, bits in enumerate(glyph):
            for col_i in range(5):
                if bits & (1 << (4 - col_i)):
                    for sy in range(scale):
                        yy = y0 + row_i * scale + sy
                        if yy < 0 or yy >= H:
                            continue
                        for sx in range(scale):
                            xx = cx + col_i * scale + sx
                            if 0 <= xx < W:
                                idx = (yy * W + xx) * 3
                                buf[idx] = cr
                                buf[idx + 1] = cg
                                buf[idx + 2] = cb
        cx += 6 * scale


def render_v3_quad_preview(panels: list[tuple[str, bytearray]], out_path: str, footer: str):
    pad = 16
    hdr = 24
    cell_w = 360
    cell_h = 360 + hdr
    W = pad * 3 + cell_w * 2
    H = pad * 3 + cell_h * 2 + 22
    canvas = bytearray(W * H * 3)
    for i in range(W * H):
        canvas[i * 3] = 3
        canvas[i * 3 + 1] = 5
        canvas[i * 3 + 2] = 8

    for idx, (label, img) in enumerate(panels):
        gx = idx % 2
        gy = idx // 2
        ox = pad + gx * (cell_w + pad)
        oy = pad + gy * (cell_h + pad)
        _draw_text(canvas, W, H, ox + 6, oy + 6, label, (198, 212, 232), scale=1)
        img_y0 = oy + hdr
        for y in range(360):
            dst_off = ((img_y0 + y) * W + ox) * 3
            src_off = y * 360 * 3
            canvas[dst_off:dst_off + 360 * 3] = img[src_off:src_off + 360 * 3]

    _draw_text(canvas, W, H, pad + 6, H - 16, footer, (124, 146, 178), scale=1)
    write_png(out_path, W, H, 3, bytes(canvas))


def main():
    t0 = time.time()
    repo_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    assets_dir = os.path.join(repo_root, "assets")
    src_v3_dir = os.path.join(assets_dir, "src_v3")

    parser = argparse.ArgumentParser(description="ESP-VoCat V3 (EVST v3) Multi-Plane 视觉资产离线打包与预览工具")
    parser.add_argument("--src-dir", default=src_v3_dir, help="3 张 Nano Banana 3 原画目录")
    parser.add_argument("--out-bin", default=os.path.join(assets_dir, "everest_assets.bin"), help="输出 EVST v3 二进制文件路径")
    parser.add_argument("--out-preview", default=os.path.join(assets_dir, "v3_lens_diorama_preview.png"), help="输出四宫格预览图路径")
    parser.add_argument("--copy-preview", default="", help="可选：同步复制四宫格预览图到指定路径")
    args = parser.parse_args()

    p_everest = os.path.join(args.src_dir, "v3_layer1_everest_peak.jpg")
    p_clouds = os.path.join(args.src_dir, "v3_layer2_clouds.jpg")
    p_ridge = os.path.join(args.src_dir, "v3_layer3_foreground_ridge.jpg")
    for p in (p_everest, p_clouds, p_ridge):
        if not os.path.isfile(p):
            print(f"错误：找不到源原画 {p}", file=sys.stderr)
            sys.exit(1)

    print(f"[1/6] 解码 3 张 Nano Banana 3 摄影级原画 (Pillow={HAS_PIL})...")
    ew, eh, ev_1024 = load_image_rgb(p_everest)
    cw, ch, cl_1024 = load_image_rgb(p_clouds)
    fw, fh, fg_1024 = load_image_rgb(p_ridge)
    print(f"      everest={ew}x{eh}, clouds={cw}x{ch}, foreground={fw}x{fh}")

    print("[2/6] 生成远景哈苏珠峰 720x720 (RGB565-BE + IGN 抖动) 并实测锚点与纯天空安全行...")
    ev_720 = resize_rgb_area(ev_1024, ew, eh, PEAK_W, PEAK_H)
    peak_x, peak_y, peak_sky_row, _ = analyze_everest_peak(ev_720, PEAK_W, PEAK_H)
    peak_be = encode_rgb565_be(ev_720, PEAK_W, PEAK_H, dither_strength=0.85)
    print(f"      peak=({peak_x}, {peak_y}) [{peak_x/PEAK_W*100:.1f}%, {peak_y/PEAK_H*100:.1f}%], peak_sky_row={peak_sky_row}")

    print("[3/6] 全分辨率近景绿幕抠像 + 0 绿溢 Despill + 暖金晨光前后调和 (裁剪 460x280)...")
    fg_rgb, fg_alpha, fg_stats = build_foreground_ridge_v3(fg_1024, fw, fh, FG_FULL_SZ, FG_Y_OFFSET, FG_H)
    fg_be = encode_rgb565_be(fg_rgb, FG_W, FG_H, dither_strength=0.65, alpha_mask=fg_alpha)
    print(
        f"      fg={FG_W}x{FG_H}, fg_y_offset={FG_Y_OFFSET} (实测非零顶行={fg_stats['top_non_zero_y']}), "
        f"有效像素={fg_stats['solid_pixels']}, 残留绿溢={fg_stats['spill_pixels']} (严格 0 绿溢!)"
    )

    print("[4/6] 生成中景 100% 横向无缝循环实拍流云 (512x220, 去黑底反乘 + RGB565-BE)...")
    cloud_rgb, cloud_alpha, seam_diff = build_seamless_clouds_v3(cl_1024, cw, ch, CLOUD_W, CLOUD_H, blend_w=160)
    cloud_be = encode_rgb565_be(cloud_rgb, CLOUD_W, CLOUD_H, dither_strength=0.70, alpha_mask=cloud_alpha)
    print(f"      cloud={CLOUD_W}x{CLOUD_H}, cloud_y_offset={CLOUD_Y_OFFSET}, 左右接缝 Alpha 平均差={seam_diff:.2f}/255")

    print("[5/6] 封装 EVST v3 64B Header + 5 段连续数据并执行全量回读自校验...")
    info = pack_assets_bin_v3(
        args.out_bin,
        peak_be,
        fg_be,
        fg_alpha,
        cloud_be,
        cloud_alpha,
        peak_x,
        peak_y,
        FG_Y_OFFSET,
        CLOUD_Y_OFFSET,
        peak_sky_row,
    )
    print(
        f"      EVST v{info['version']} 校验通过! 文件={args.out_bin} | 总大小={info['file_size']} B "
        f"({info['file_size']/1024/1024:.3f} MiB) | data_size={info['data_size']} B | "
        f"magic={info['magic_hex']} | crc32={info['crc32_hex']}"
    )

    print("[6/6] 基于打包后 RGB565-BE 数据渲染 1:1 360x360 调和光影四宫格预览图...")
    ev_720_q = decode_rgb565_be_to_rgb(peak_be, PEAK_W, PEAK_H)
    ev_480_q = resize_rgb_area(ev_720_q, PEAK_W, PEAK_H, 480, 480)
    _, _, _, ev_480_sky_y = analyze_everest_peak(ev_480_q, 480, 480)
    fg_q_rgb = decode_rgb565_be_to_rgb(fg_be, FG_W, FG_H)
    cl_q_rgb = decode_rgb565_be_to_rgb(cloud_be, CLOUD_W, CLOUD_H)

    p1 = render_v3_lens_viewport(
        ev_480_q, ev_480_sky_y, ev_720_q, peak_x, peak_y,
        cl_q_rgb, cloud_alpha, CLOUD_Y_OFFSET, fg_q_rgb, fg_alpha, FG_Y_OFFSET,
        roll_deg=-16.0, pitch_deg=0.0, cloud_u_px=25.0, zoom_t=0.0, show_hud=False,
    )
    p2 = render_v3_lens_viewport(
        ev_480_q, ev_480_sky_y, ev_720_q, peak_x, peak_y,
        cl_q_rgb, cloud_alpha, CLOUD_Y_OFFSET, fg_q_rgb, fg_alpha, FG_Y_OFFSET,
        roll_deg=+16.0, pitch_deg=0.0, cloud_u_px=-165.0, zoom_t=0.0, show_hud=False,
    )
    p3 = render_v3_lens_viewport(
        ev_480_q, ev_480_sky_y, ev_720_q, peak_x, peak_y,
        cl_q_rgb, cloud_alpha, CLOUD_Y_OFFSET, fg_q_rgb, fg_alpha, FG_Y_OFFSET,
        roll_deg=-12.0, pitch_deg=+12.0, cloud_u_px=-65.0, zoom_t=0.0, show_hud=False,
    )
    p4 = render_v3_lens_viewport(
        ev_480_q, ev_480_sky_y, ev_720_q, peak_x, peak_y,
        cl_q_rgb, cloud_alpha, CLOUD_Y_OFFSET, fg_q_rgb, fg_alpha, FG_Y_OFFSET,
        roll_deg=0.0, pitch_deg=0.0, cloud_u_px=65.0, zoom_t=1.0, show_hud=True,
    )

    panels = [
        ("1. LEFT TILT (-16°) · CLOUD T=0", p1),
        ("2. RIGHT TILT (+16°) · CLOUD T=3S", p2),
        ("3. UP-LEFT TILT (-12°, +12°)", p3),
        ("4. ZOOM SUMMIT · OPEN-METEO HUD", p4),
    ]
    footer = (
        f"EVST V3 HARMONIZED | PEAK=({peak_x},{peak_y}) FG_Y={FG_Y_OFFSET} CL_Y={CLOUD_Y_OFFSET} "
        f"SKY={peak_sky_row} | CRC={info['crc32_hex']}"
    )
    render_v3_quad_preview(panels, args.out_preview, footer)
    print(f"      预览图已输出: {args.out_preview}")

    if args.copy_preview:
        os.makedirs(os.path.dirname(os.path.abspath(args.copy_preview)), exist_ok=True)
        shutil.copy2(args.out_preview, args.copy_preview)
        print(f"      已同步复制至: {args.copy_preview}")

    print(f"全部完成! 总耗时 {time.time() - t0:.2f}s")


if __name__ == "__main__":
    main()
