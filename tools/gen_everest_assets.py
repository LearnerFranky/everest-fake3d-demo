#!/usr/bin/env python3
"""
ESP-VoCat V1.0 (360x360 圆形 IPS) 珠穆朗玛峰 V4.6 方案 A「钢琴黑球腔 + 哈苏实拍日照金山」
EVST v4 视觉资产离线打包与四宫格预览工具

输入源（方案 A）：
- 主峰：assets/src_v3/v3_layer1_everest_peak.jpg  (哈苏实拍日照金山，逐行中位数+BFS天际线抠像+8邻域最大连通域过滤)
- 流云：assets/src_v3/v3_layer2_clouds.jpg        (同源实拍暖白积云，160px 余弦横向无缝化+去黑底反乘+极克制暖金微光)
- 底座：assets/src_v4/v4_layer3_base_ridge.jpg    (极低矮球底雪麓，绿幕抠像+自然冷岩雪调+底部18%沉黑)

输出：
- EVST v4 资产包：assets/everest_assets.bin (64B Header + 2,113,920B 6 段连续排布 = 2,113,984B，CRC32 自校验)
- 四宫格预览图  ：assets/v4_sphere_diorama_preview.png (对齐 V4.6 钢琴黑内壁 + z=0.38 偏心亮白云 + 9px 纯 Alpha 羽化 + 无顶弧灰雾)
"""

import argparse
from collections import deque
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

# ==================== EVST v4 二进制协议常量 ====================
EVST_MAGIC = 0x54535645  # "EVST" little-endian
EVST_VERSION = 4
HEADER_SIZE = 64

PEAK_W, PEAK_H = 720, 720
FG_FULL_SZ = 460
FG_W, FG_H = 460, 160
FG_Y_OFFSET = 300        # 球底暗岩雪麓底座在 460x460 全景坐标系中的起始 Y (300..459)
CLOUD_W, CLOUD_H = 512, 220
CLOUD_Y_OFFSET = 144     # 中景实拍流云在 360 圆屏全景零倾角下的 1:1 基准起始 Y (144..363)

EXPECTED_DATA_SIZE = (
    PEAK_W * PEAK_H * 2
    + PEAK_W * PEAK_H
    + FG_W * FG_H * 2
    + FG_W * FG_H
    + CLOUD_W * CLOUD_H * 2
    + CLOUD_W * CLOUD_H
)  # 2,113,920 B

# 标准 4x4 Bayer 有序抖动矩阵 (0..15)
BAYER_16 = (
    (0, 8, 2, 10),
    (12, 4, 14, 6),
    (3, 11, 1, 9),
    (15, 7, 13, 5),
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

    abs_in = os.path.abspath(filepath).replace("'", "''")
    with tempfile.TemporaryDirectory() as td:
        bmp_path = os.path.join(td, "decoded.bmp")
        abs_out = os.path.abspath(bmp_path).replace("'", "''")
        ps_cmd = (
            "Add-Type -AssemblyName System.Drawing; "
            f"$src = [System.Drawing.Bitmap]::FromFile('{abs_in}'); "
            "$dst = New-Object System.Drawing.Bitmap($src.Width, $src.Height, [System.Drawing.Imaging.PixelFormat]::Format24bppRgb); "
            "$g = [System.Drawing.Graphics]::FromImage($dst); "
            "$g.DrawImage($src, 0, 0, $src.Width, $src.Height); "
            "$g.Dispose(); $src.Dispose(); "
            f"$dst.Save('{abs_out}', [System.Drawing.Imaging.ImageFormat]::Bmp); "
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


def resize_rgba_premul_area(src_rgba: bytearray, sw: int, sh: int, dw: int, dh: int, despill: bool = False) -> bytearray:
    """Premultiplied Alpha 面积盒滤波重采样，杜绝透明背景向前景边缘渗色。"""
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
                if despill:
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


# ==================== RGB888 -> RGB565 大端编码 (标准 4x4 Bayer 抖动 + 可选双标准 0 绿溢) ====================
def encode_rgb565_be(
    rgb: bytearray,
    w: int,
    h: int,
    alpha_mask: bytearray | None = None,
    enforce_no_green_spill: bool = False,
) -> bytearray:
    """
    使用标准 4x4 Bayer 有序抖动编码 RGB565 大端字节序 (Big-Endian)：
    - 若提供 alpha_mask，全透明像素 (a==0) 清零为 0x0000；
    - 若 enforce_no_green_spill=True，量化至 5-6-5 后同时校验 //31 与位扩展两种还原，
      确保 g8 <= max(r8, b8) 严格 0 绿溢。
    """
    out = bytearray(w * h * 2)
    dst = 0
    s_rb = 31.0 / 255.0
    s_g = 63.0 / 255.0
    for y in range(h):
        row3 = y * w * 3
        row1 = y * w
        brow = BAYER_16[y & 3]
        for x in range(w):
            if alpha_mask is not None and alpha_mask[row1 + x] == 0:
                out[dst] = 0
                out[dst + 1] = 0
                dst += 2
                continue
            tb = (brow[x & 3] + 0.5) * 0.0625
            idx = row3 + x * 3
            r5 = int(math.floor(rgb[idx] * s_rb + tb))
            g6 = int(math.floor(rgb[idx + 1] * s_g + tb))
            b5 = int(math.floor(rgb[idx + 2] * s_rb + tb))
            if r5 < 0:
                r5 = 0
            elif r5 > 31:
                r5 = 31
            if g6 < 0:
                g6 = 0
            elif g6 > 63:
                g6 = 63
            if b5 < 0:
                b5 = 0
            elif b5 > 31:
                b5 = 31
            if enforce_no_green_spill:
                r8_a = (r5 * 255) // 31
                b8_a = (b5 * 255) // 31
                r8_b = (r5 << 3) | (r5 >> 2)
                b8_b = (b5 << 3) | (b5 >> 2)
                rb_lim = min(max(r8_a, b8_a), max(r8_b, b8_b))
                while g6 > 0 and max((g6 * 255) // 63, (g6 << 2) | (g6 >> 4)) > rb_lim:
                    g6 -= 1
            val = (r5 << 11) | (g6 << 5) | b5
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


def count_rgb565_green_spill(buf_be: bytearray, alpha_mask: bytearray, w: int, h: int) -> tuple[int, int]:
    """回读验证实际 RGB565-BE 字节流中 alpha>0 像素的绿溢数量（同时兼容 //31 与位扩展还原）。"""
    solid = 0
    spill = 0
    for i in range(w * h):
        if alpha_mask[i] == 0:
            continue
        solid += 1
        v = (buf_be[i * 2] << 8) | buf_be[i * 2 + 1]
        r5 = (v >> 11) & 0x1F
        g6 = (v >> 5) & 0x3F
        b5 = v & 0x1F
        r8_a, g8_a, b8_a = (r5 * 255) // 31, (g6 * 255) // 63, (b5 * 255) // 31
        r8_b, g8_b, b8_b = (r5 << 3) | (r5 >> 2), (g6 << 2) | (g6 >> 4), (b5 << 3) | (b5 >> 2)
        if g8_a > max(r8_a, b8_a) or g8_b > max(r8_b, b8_b):
            spill += 1
    return solid, spill


# ==================== 8 邻域连通域过滤（彻底剔除孤立悬浮碎屑） ====================
def _filter_largest_connected_component_8(fg_mask: bytearray, w: int, h: int, min_keep_area: int = 200) -> dict:
    """
    在非背景二值掩码 fg_mask (1=前景, 0=背景) 上执行 8 邻域连通域扫描：
    - 仅保留包含山体主体的最大连通域；
    - 所有非最大连通域（含面积 < min_keep_area 的孤立悬浮蓝天碎屑）全部清零并计入统计。
    """
    n = w * h
    visited = bytearray(n)
    best_comp = []
    comp_count = 0
    removed_comps = 0
    removed_px = 0
    removed_small_comps = 0
    removed_small_px = 0

    for start in range(n):
        if not fg_mask[start] or visited[start]:
            continue
        comp_count += 1
        comp = []
        q = deque([start])
        visited[start] = 1
        while q:
            idx = q.popleft()
            comp.append(idx)
            x = idx % w
            y = idx // w
            x0 = x - 1 if x > 0 else 0
            x1 = x + 1 if x + 1 < w else w - 1
            y0 = y - 1 if y > 0 else 0
            y1 = y + 1 if y + 1 < h else h - 1
            for ny in range(y0, y1 + 1):
                nr = ny * w
                for nx in range(x0, x1 + 1):
                    ni = nr + nx
                    if fg_mask[ni] and not visited[ni]:
                        visited[ni] = 1
                        q.append(ni)
        if len(comp) > len(best_comp):
            if best_comp:
                sz = len(best_comp)
                removed_comps += 1
                removed_px += sz
                if sz < min_keep_area:
                    removed_small_comps += 1
                    removed_small_px += sz
                for pi in best_comp:
                    fg_mask[pi] = 0
            best_comp = comp
        else:
            sz = len(comp)
            removed_comps += 1
            removed_px += sz
            if sz < min_keep_area:
                removed_small_comps += 1
                removed_small_px += sz
            for pi in comp:
                fg_mask[pi] = 0

    return {
        "total_components": comp_count,
        "largest_area": len(best_comp),
        "removed_components": removed_comps,
        "removed_pixels": removed_px,
        "removed_small_components": removed_small_comps,
        "removed_small_pixels": removed_small_px,
    }


# ==================== 段 1 & 2: V3 哈苏实拍日照金山天际线抠像 + 8 邻域去碎屑 (720x720) ====================
def build_v3_peak_v46(
    src_rgb: bytearray,
    sw: int,
    sh: int,
    out_w: int = PEAK_W,
    out_h: int = PEAK_H,
) -> tuple[bytearray, bytearray, dict]:
    """
    方案 A 主峰处理（严格保留 V3 哈苏实拍日照金山原汁原味摄影光影与色彩）：
    1. 逐行左右宽带中位数自适应天空参考色 + 9 行平滑；
    2. 顶部 BFS 泛洪连通域标记天空；
    3. 非背景像素 8 邻域连通域过滤：仅保留最大山体连通域（剔除所有面积 < 200px 孤立悬浮碎屑）；
    4. 交界 1px 抗锯齿 + 去天蓝溢边；
    5. Premultiplied Alpha 下采样至 720x720 后再次执行 8 邻域连通域检查并实测 (peak_x, peak_y, peak_sky_row)。
    """
    # 1. 每行天空参考色：左右两侧宽带中位数
    sky_profile = []
    for y in range(sh):
        rs, gs, bs = [], [], []
        row = y * sw * 3
        for x in list(range(6, 54, 4)) + list(range(sw - 54, sw - 6, 4)):
            i = row + x * 3
            r, g, b = src_rgb[i], src_rgb[i + 1], src_rgb[i + 2]
            if b > r + 22 and b > g + 8 and r < 70:
                rs.append(r)
                gs.append(g)
                bs.append(b)
        if len(rs) >= 4:
            rs.sort()
            gs.sort()
            bs.sort()
            m = len(rs) // 2
            sky_profile.append((float(rs[m]), float(gs[m]), float(bs[m])))
        elif sky_profile:
            sky_profile.append(sky_profile[-1])
        else:
            sky_profile.append((6.0, 32.0, 74.0))

    # 2. 9 行平滑
    sky_smooth = []
    for y in range(sh):
        y0, y1 = max(0, y - 4), min(sh, y + 5)
        n = float(y1 - y0)
        sky_smooth.append((
            sum(sky_profile[k][0] for k in range(y0, y1)) / n,
            sum(sky_profile[k][1] for k in range(y0, y1)) / n,
            sum(sky_profile[k][2] for k in range(y0, y1)) / n,
        ))

    # 3. 逐像素纯蓝天判定
    is_sky = bytearray(sw * sh)
    y_lim = int(sh * 0.78)
    for y in range(y_lim):
        sr, sg, sb = sky_smooth[y]
        row = y * sw * 3
        off = y * sw
        for x in range(sw):
            i = row + x * 3
            r, g, b = src_rgb[i], src_rgb[i + 1], src_rgb[i + 2]
            dr = r - sr
            dg = g - sg
            db = b - sb
            if b > r + 20 and b > g + 8 and dr < 14 and dg < 18 and abs(db) < 34:
                is_sky[off + x] = 1
            elif y < int(sh * 0.30) and b > r + 15:
                is_sky[off + x] = 1

    # 4. 顶部 BFS 泛洪连通域标记天空
    bg = bytearray(sw * sh)
    q = deque()
    for x in range(sw):
        if is_sky[x]:
            bg[x] = 1
            q.append(x)
    while q:
        idx = q.popleft()
        x = idx % sw
        y = idx // sw
        if x > 0:
            ni = idx - 1
            if not bg[ni] and is_sky[ni]:
                bg[ni] = 1
                q.append(ni)
        if x + 1 < sw:
            ni = idx + 1
            if not bg[ni] and is_sky[ni]:
                bg[ni] = 1
                q.append(ni)
        if y + 1 < y_lim:
            ni = idx + sw
            if not bg[ni] and is_sky[ni]:
                bg[ni] = 1
                q.append(ni)
        if y > 0:
            ni = idx - sw
            if not bg[ni] and is_sky[ni]:
                bg[ni] = 1
                q.append(ni)

    # 4.5 边界迭代剥离残留亮青蓝天空光晕（中央天空比左右暗角更亮，最多 6 轮紧贴 bg 剥离）
    for _pass in range(6):
        peel = []
        for y in range(1, y_lim):
            row = y * sw
            r3 = y * sw * 3
            for x in range(1, sw - 1):
                idx = row + x
                if bg[idx]:
                    continue
                if not (bg[idx - 1] or bg[idx + 1] or bg[idx - sw] or bg[idx + sw]):
                    continue
                i3 = r3 + x * 3
                r, g, b = src_rgb[i3], src_rgb[i3 + 1], src_rgb[i3 + 2]
                # 哈苏亮青蓝天空特征：强烈偏青蓝 (b-r > 24, b-g > 8, r < 82, g < 126)
                if b > r + 24 and b > g + 8 and r < 82 and g < 126:
                    peel.append(idx)
        if not peel:
            break
        for idx in peel:
            bg[idx] = 1

    # 5. 非背景像素 8 邻域连通域过滤（彻底清零峰尖左上 1~2px 蓝天碎屑与悬浮孤岛！）
    fg_mask = bytearray(sw * sh)
    for i in range(sw * sh):
        if not bg[i]:
            fg_mask[i] = 1
    cc_1024 = _filter_largest_connected_component_8(fg_mask, sw, sh, min_keep_area=200)
    for i in range(sw * sh):
        bg[i] = 0 if fg_mask[i] else 1

    # 6. 交界 1px 抗锯齿 Alpha
    alpha_aa = bytearray(sw * sh)
    for i in range(sw * sh):
        alpha_aa[i] = 0 if bg[i] else 255
    for y in range(1, sh - 1):
        row = y * sw
        for x in range(1, sw - 1):
            if bg[row + x]:
                continue
            bg_cnt = (
                bg[row + x - 1] + bg[row + x + 1]
                + bg[row - sw + x] + bg[row + sw + x]
                + bg[row - sw + x - 1] + bg[row - sw + x + 1]
                + bg[row + sw + x - 1] + bg[row + sw + x + 1]
            )
            if bg_cnt >= 5:
                alpha_aa[row + x] = 0
            elif bg_cnt > 0:
                alpha_aa[row + x] = int(255 * (1.0 - bg_cnt / 9.0))

    # 抗锯齿后二次清理孤立悬浮块（防止交界切割产生新的孤立点）
    fg_mask_aa = bytearray(sw * sh)
    for i in range(sw * sh):
        if alpha_aa[i] > 0:
            fg_mask_aa[i] = 1
    cc_1024_aa = _filter_largest_connected_component_8(fg_mask_aa, sw, sh, min_keep_area=200)
    for i in range(sw * sh):
        if not fg_mask_aa[i]:
            alpha_aa[i] = 0

    # 7. 去天蓝溢边，100% 保留原汁原味哈苏山体 RGB
    rgba_1024 = bytearray(sw * sh * 4)
    for y in range(sh):
        sr, sg, sb = sky_smooth[y]
        r_off = y * sw * 3
        a_off = y * sw * 4
        row = y * sw
        for x in range(sw):
            a = alpha_aa[row + x]
            if a == 0:
                continue
            i3 = r_off + x * 3
            r, g, b = src_rgb[i3], src_rgb[i3 + 1], src_rgb[i3 + 2]
            if a < 245:
                af = a / 255.0
                if af > 0.15:
                    r = int(_clamp((r - sr * (1.0 - af)) / af, 0.0, 255.0) + 0.5)
                    g = int(_clamp((g - sg * (1.0 - af)) / af, 0.0, 255.0) + 0.5)
                    b = int(_clamp((b - sb * (1.0 - af)) / af, 0.0, 255.0) + 0.5)
                b = min(b, int(max(r, g) * 1.15 + 12))
            i4 = a_off + x * 4
            rgba_1024[i4] = r
            rgba_1024[i4 + 1] = g
            rgba_1024[i4 + 2] = b
            rgba_1024[i4 + 3] = a

    # 8. Premultiplied Alpha 面积滤波下采样至 720x720
    peak_720 = resize_rgba_premul_area(rgba_1024, sw, sh, out_w, out_h, despill=False)

    # 在最终 720x720 遮罩上再跑一遍 8 邻域连通域校验，确保 0 悬浮碎屑
    fg_mask_720 = bytearray(out_w * out_h)
    for i in range(out_w * out_h):
        if peak_720[i * 4 + 3] > 0:
            fg_mask_720[i] = 1
    cc_720 = _filter_largest_connected_component_8(fg_mask_720, out_w, out_h, min_keep_area=200)

    peak_rgb = bytearray(out_w * out_h * 3)
    peak_alpha = bytearray(out_w * out_h)
    solid_cnt = 0
    raw_green_cnt = 0
    for i in range(out_w * out_h):
        if not fg_mask_720[i]:
            continue
        i4 = i * 4
        a = peak_720[i4 + 3]
        peak_alpha[i] = a
        if a > 0:
            solid_cnt += 1
            r, g, b = peak_720[i4], peak_720[i4 + 1], peak_720[i4 + 2]
            if g > (r if r >= b else b):
                raw_green_cnt += 1
            i3 = i * 3
            peak_rgb[i3] = r
            peak_rgb[i3 + 1] = g
            peak_rgb[i3 + 2] = b

    # 9. 从最终 720x720 peak_alpha 实测主峰精确坐标 (peak_x, peak_y) 与纯透明安全行 peak_sky_row
    min_any_y = out_h
    peak_y = out_h
    for y in range(out_h):
        row = y * out_w
        nz = 0
        strong = 0
        for x in range(out_w):
            av = peak_alpha[row + x]
            if av > 0:
                nz += 1
                if av >= 64:
                    strong += 1
        if nz > 0 and min_any_y == out_h:
            min_any_y = y
        if strong >= 2 and peak_y == out_h:
            peak_y = y
            break
    if peak_y >= out_h:
        peak_y = int(out_h * 0.30)
    if min_any_y >= out_h:
        min_any_y = peak_y

    wx_sum = 0.0
    w_sum = 0.0
    for y in range(peak_y, min(out_h, peak_y + 3)):
        row = y * out_w
        for x in range(out_w):
            av = peak_alpha[row + x]
            if av >= 48:
                wx_sum += x * av
                w_sum += av
    peak_x = int(round(wx_sum / max(1.0, w_sum))) if w_sum > 0 else out_w // 2
    peak_sky_row = max(0, min(min_any_y, peak_y) - 7)

    stats = {
        "peak_x": peak_x,
        "peak_y": peak_y,
        "peak_sky_row": peak_sky_row,
        "min_any_y": min_any_y,
        "solid_pixels": solid_cnt,
        "raw_green_pixels": raw_green_cnt,
        "cc_1024": cc_1024,
        "cc_1024_aa": cc_1024_aa,
        "cc_720": cc_720,
    }
    return peak_rgb, peak_alpha, stats


# ==================== 1024px 绿幕抠像 + 8 邻域去孤立点 ====================
def _chroma_key_green(src_rgb: bytearray, sw: int, sh: int, low_ex: int = 14, high_ex: int = 50) -> bytearray:
    n_pix = sw * sh
    alpha_raw = bytearray(n_pix)
    inv_span = 1.0 / float(high_ex - low_ex)
    for i in range(n_pix):
        i3 = i * 3
        r = src_rgb[i3]
        g = src_rgb[i3 + 1]
        b = src_rgb[i3 + 2]
        rb_max = r if r >= b else b
        g_ex = g - rb_max
        if g_ex >= high_ex:
            alpha_raw[i] = 0
        elif g_ex <= low_ex:
            alpha_raw[i] = 255
        else:
            t = (high_ex - g_ex) * inv_span
            alpha_raw[i] = int((t * t * (3.0 - 2.0 * t)) * 255.0 + 0.5)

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
                if a_min == 0 and a_c < 224:
                    alpha_clean[row + x] = 0
                else:
                    a_new = int(a_c * 0.35 + a_min * 0.65)
                    alpha_clean[row + x] = 0 if a_new < 22 else a_new

    alpha_out = bytearray(alpha_clean)
    for y in range(1, sh - 1):
        row = y * sw
        for x in range(1, sw - 1):
            if alpha_clean[row + x] == 0:
                continue
            n_sum = (
                alpha_clean[row + x - 1] + alpha_clean[row + x + 1]
                + alpha_clean[row - sw + x] + alpha_clean[row + sw + x]
                + alpha_clean[row - sw + x - 1] + alpha_clean[row - sw + x + 1]
                + alpha_clean[row + sw + x - 1] + alpha_clean[row + sw + x + 1]
            )
            if n_sum < 40:
                alpha_out[row + x] = 0

    for x in range(sw):
        if alpha_out[x] < 128:
            alpha_out[x] = 0
    return alpha_out


# ==================== 段 3 & 4: 自然冷岩雪麓底座 (460x160, fg_y_offset=300) ====================
def build_base_ridge_natural_v46(
    src_rgb: bytearray,
    sw: int,
    sh: int,
    full_sz: int = FG_FULL_SZ,
    y_offset: int = FG_Y_OFFSET,
    out_h: int = FG_H,
) -> tuple[bytearray, bytearray, dict]:
    """
    方案 A 低矮雪麓底座（对齐 preview_v46_compare.py::build_base_ridge_natural）：
    - 1024px 全分辨率绿幕抠像 + 严格 0 绿溢；
    - 贴合哈苏珠峰的自然冷岩雪调 (0.62 / 0.67 / 0.78)；
    - 底部 18% 柔和沉黑融入球底暗影；
    - Premultiplied Alpha 下采样至 460x460 后裁剪有效下半区 460x160 (fg_y_offset=300)。
    """
    alpha_clean = _chroma_key_green(src_rgb, sw, sh, low_ex=14, high_ex=50)
    rgba = bytearray(sw * sh * 4)

    for y in range(sh):
        vy = y / float(sh)
        bot_shade = 1.0 - 0.72 * _smoothstep(0.82, 1.00, vy)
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

            rb_max = r if r >= b else b
            if g > rb_max:
                g = rb_max

            rf = r * 0.62 * bot_shade
            gf = g * 0.67 * bot_shade
            bf = b * 0.78 * bot_shade
            gl = rf if rf >= bf else bf
            if gf > gl:
                gf = gl

            i4 = idx * 4
            rgba[i4] = int(_clamp(rf, 0.0, 255.0) + 0.5)
            rgba[i4 + 1] = int(_clamp(gf, 0.0, 255.0) + 0.5)
            rgba[i4 + 2] = int(_clamp(bf, 0.0, 255.0) + 0.5)
            rgba[i4 + 3] = a

    fg_460 = resize_rgba_premul_area(rgba, sw, sh, full_sz, full_sz, despill=True)

    raw_top_y = full_sz
    for y in range(full_sz):
        row = y * full_sz * 4
        if any(fg_460[row + x * 4 + 3] > 0 for x in range(full_sz)):
            raw_top_y = y
            break

    aligned = False
    if raw_top_y < y_offset:
        aligned = True
        src_h = full_sz - raw_top_y
        target_y0 = y_offset + 4
        dst_h = full_sz - target_y0
        band_src = fg_460[raw_top_y * full_sz * 4:full_sz * full_sz * 4]
        band_dst = resize_rgba_premul_area(band_src, full_sz, src_h, full_sz, dst_h, despill=True)
        fg_460 = bytearray(full_sz * full_sz * 4)
        fg_460[target_y0 * full_sz * 4:full_sz * full_sz * 4] = band_dst

    aligned_top_y = full_sz
    for y in range(full_sz):
        row = y * full_sz * 4
        if any(fg_460[row + x * 4 + 3] > 0 for x in range(full_sz)):
            aligned_top_y = y
            break
    if aligned_top_y < y_offset:
        raise RuntimeError(f"球底雪麓非零顶行 {aligned_top_y} 仍小于 fg_y_offset={y_offset}")

    fg_rgb = bytearray(full_sz * out_h * 3)
    fg_alpha = bytearray(full_sz * out_h)
    solid_cnt = 0
    spill_cnt = 0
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
                gl = r if r >= b else b
                if g > gl:
                    g = gl
                if g > (r if r >= b else b):
                    spill_cnt += 1
                di3 = dst_r3 + x * 3
                fg_rgb[di3] = r
                fg_rgb[di3 + 1] = g
                fg_rgb[di3 + 2] = b

    stats = {
        "raw_top_non_zero_y": raw_top_y,
        "top_non_zero_y": aligned_top_y,
        "aligned": aligned,
        "solid_pixels": solid_cnt,
        "spill_pixels": spill_cnt,
    }
    return fg_rgb, fg_alpha, stats


# ==================== 段 5 & 6: V3 同源实拍暖白积云 (512x220, cloud_y_offset=144) ====================
def build_v3_real_clouds_v46(
    src_rgb: bytearray,
    sw: int,
    sh: int,
    out_w: int = CLOUD_W,
    out_h: int = CLOUD_H,
    blend_w: int = 160,
) -> tuple[bytearray, bytearray, float, tuple[int, int]]:
    """
    方案 A 同源实拍高空积云（对齐 preview_v46_compare.py::build_v3_real_clouds_rgba）：
    - 裁剪 y0=0.24..0.94，cloud_pad_top=42；
    - 160px 余弦交叉羽化横向无缝拼接（接缝 Alpha 平均差 < 1.0/255）；
    - 去黑底反乘 + 极克制日照暖金微光。
    """
    y0 = int(sh * 0.24)
    y1 = int(sh * 0.94)
    cropped = src_rgb[y0 * sw * 3:y1 * sw * 3]
    ext_w = out_w + blend_w
    cloud_pad_top = 42
    band_h = out_h - cloud_pad_top
    scaled_band = resize_rgb_area(cropped, sw, y1 - y0, ext_w, band_h)
    scaled = bytearray(ext_w * out_h * 3)
    scaled[cloud_pad_top * ext_w * 3:out_h * ext_w * 3] = scaled_band

    seamless = bytearray(out_w * out_h * 3)
    cos_lut = [0.5 - 0.5 * math.cos(math.pi * (x / float(blend_w))) for x in range(blend_w)]
    for y in range(out_h):
        sr = y * ext_w * 3
        dr = y * out_w * 3
        for x in range(out_w):
            di = dr + x * 3
            if x < blend_w:
                w1 = cos_lut[x]
                w2 = 1.0 - w1
                i1 = sr + x * 3
                i2 = sr + (x + out_w) * 3
                seamless[di] = int(scaled[i1] * w1 + scaled[i2] * w2 + 0.5)
                seamless[di + 1] = int(scaled[i1 + 1] * w1 + scaled[i2 + 1] * w2 + 0.5)
                seamless[di + 2] = int(scaled[i1 + 2] * w1 + scaled[i2 + 2] * w2 + 0.5)
            else:
                i1 = sr + x * 3
                seamless[di:di + 3] = scaled[i1:i1 + 3]

    # 严格以 out_w 为周期的非对称疏密包络（确保左右接缝 0 突变）
    asym_lut = [0.62 + 0.38 * (0.5 + 0.5 * math.cos(2.0 * math.pi * (x - 320.0) / float(out_w))) for x in range(out_w)]
    cloud_rgb = bytearray(out_w * out_h * 3)
    cloud_alpha = bytearray(out_w * out_h)
    for y in range(out_h):
        vy = y / float(out_h)
        v_fade = _smoothstep(0.18, 0.30, vy) * _smoothstep(1.0, 0.88, vy)
        r3 = y * out_w * 3
        r1 = y * out_w
        for x in range(out_w):
            i3 = r3 + x * 3
            r = seamless[i3] / 255.0
            g = seamless[i3 + 1] / 255.0
            b = seamless[i3 + 2] / 255.0
            c_max = max(r, g, b)
            if c_max <= 0.028 or v_fade <= 0.001:
                continue
            a_raw = _smoothstep(0.028, 0.78, c_max ** 0.82)
            w_asym = _mix(asym_lut[x], 1.0, 0.35 * _smoothstep(0.62, 0.90, vy))
            alpha = _clamp(a_raw * 0.88 * v_fade * w_asym, 0.0, 0.88)
            if alpha < 0.008:
                continue
            denom = max(alpha, 0.20)
            ur = _clamp((r / denom) * 1.06 + 0.04, 0.0, 1.0)
            ug = _clamp((g / denom) * 1.04 + 0.03, 0.0, 1.0)
            ub = _clamp((b / denom) * 1.04 + 0.04, 0.0, 1.0)
            # 极克制日照暖金边缘光晕（与哈苏珠峰同源太阳）
            top_warm = _smoothstep(0.62, 0.22, vy) * _smoothstep(0.45, 0.90, c_max) * 0.14
            ur = _clamp(ur + top_warm * 0.28, 0.0, 1.0)
            ug = _clamp(ug + top_warm * 0.10, 0.0, 1.0)
            ub = _clamp(ub - top_warm * 0.08, 0.0, 1.0)
            cloud_rgb[i3] = int(ur * 255.0 + 0.5)
            cloud_rgb[i3 + 1] = int(ug * 255.0 + 0.5)
            cloud_rgb[i3 + 2] = int(ub * 255.0 + 0.5)
            cloud_alpha[r1 + x] = int(alpha * 255.0 + 0.5)

    # 接缝两侧极轻柔 12px 循环平滑，确保左右接缝 Alpha 平均差 < 1.0/255 且肉眼零缝痕
    alpha_sm = bytearray(cloud_alpha)
    rgb_sm = bytearray(cloud_rgb)
    for y in range(out_h):
        r1 = y * out_w
        r3 = y * out_w * 3
        for dx in range(-6, 6):
            x = dx % out_w
            w_s = 1.0 - abs(dx + 0.5) / 6.0  # 中心接缝权重 0.92，向外平滑降至 0.08
            xl = (x - 1) % out_w
            xr = (x + 1) % out_w
            a_avg = (cloud_alpha[r1 + xl] + cloud_alpha[r1 + x] * 2 + cloud_alpha[r1 + xr]) * 0.25
            alpha_sm[r1 + x] = int(cloud_alpha[r1 + x] * (1.0 - w_s) + a_avg * w_s + 0.5)
            for c in range(3):
                v_avg = (cloud_rgb[r3 + xl * 3 + c] + cloud_rgb[r3 + x * 3 + c] * 2 + cloud_rgb[r3 + xr * 3 + c]) * 0.25
                rgb_sm[r3 + x * 3 + c] = int(cloud_rgb[r3 + x * 3 + c] * (1.0 - w_s) + v_avg * w_s + 0.5)
    cloud_alpha = alpha_sm
    cloud_rgb = rgb_sm

    # 二次极微 2px 端点收口确保严格无缝
    for y in range(out_h):
        r1 = y * out_w
        a_edge = (cloud_alpha[r1] + cloud_alpha[r1 + out_w - 1]) >> 1
        cloud_alpha[r1] = a_edge
        cloud_alpha[r1 + out_w - 1] = a_edge

    seam_diff = sum(abs(cloud_alpha[y * out_w] - cloud_alpha[y * out_w + out_w - 1]) for y in range(out_h)) / float(out_h)
    return cloud_rgb, cloud_alpha, seam_diff, (y0, y1)


# ==================== EVST v4 打包与全量回读自校验 ====================
def pack_assets_bin_v4(
    out_path: str,
    peak_be: bytearray,
    peak_alpha: bytearray,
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
    assert len(peak_be) == PEAK_W * PEAK_H * 2
    assert len(peak_alpha) == PEAK_W * PEAK_H
    assert len(fg_be) == FG_W * FG_H * 2
    assert len(fg_alpha) == FG_W * FG_H
    assert len(cloud_be) == CLOUD_W * CLOUD_H * 2
    assert len(cloud_alpha) == CLOUD_W * CLOUD_H

    payload = (
        bytes(peak_be)
        + bytes(peak_alpha)
        + bytes(fg_be)
        + bytes(fg_alpha)
        + bytes(cloud_be)
        + bytes(cloud_alpha)
    )
    data_size = len(payload)
    assert data_size == EXPECTED_DATA_SIZE == 2113920, f"6 段数据大小异常: {data_size}"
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

    assert len(blob) == HEADER_SIZE + 2113920 == 2113984
    assert r_magic == EVST_MAGIC
    assert r_ver == EVST_VERSION
    assert (r_pw, r_ph, r_fw, r_fh, r_cw, r_ch) == (PEAK_W, PEAK_H, FG_W, FG_H, CLOUD_W, CLOUD_H)
    assert (r_px, r_py, r_fgy, r_cly, r_sky, r_flags) == (peak_x, peak_y, fg_y_offset, cloud_y_offset, peak_sky_row, 0)
    assert r_dsz == 2113920
    assert r_crc == calc_crc
    assert r_res == b"\x00" * 24

    off = HEADER_SIZE
    rb_peak_be = blob[off:off + PEAK_W * PEAK_H * 2]; off += PEAK_W * PEAK_H * 2
    rb_peak_a = blob[off:off + PEAK_W * PEAK_H]; off += PEAK_W * PEAK_H
    rb_fg_be = blob[off:off + FG_W * FG_H * 2]; off += FG_W * FG_H * 2
    rb_fg_a = blob[off:off + FG_W * FG_H]; off += FG_W * FG_H
    p_solid, p_spill = count_rgb565_green_spill(bytearray(rb_peak_be), bytearray(rb_peak_a), PEAK_W, PEAK_H)
    f_solid, f_spill = count_rgb565_green_spill(bytearray(rb_fg_be), bytearray(rb_fg_a), FG_W, FG_H)
    assert p_spill == 0, f"回读检验发现 peak 存在绿溢像素: {p_spill}"
    assert f_spill == 0, f"回读检验发现 fg 存在绿溢像素: {f_spill}"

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
        "peak_solid": p_solid,
        "peak_spill_565": p_spill,
        "fg_solid": f_solid,
        "fg_spill_565": f_spill,
    }


# ==================== V4.6 钢琴黑球腔 + z=0.38 偏心亮白云 + 9px 纯 Alpha 羽化 四宫格预览 ====================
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


def _quantize_rgb565_bayer(r8: float, g8: float, b8: float, x: int, y: int) -> tuple[int, int, int]:
    tb = (BAYER_16[y & 3][x & 3] + 0.5) * 0.0625
    r5 = int(_clamp(math.floor(r8 * (31.0 / 255.0) + tb), 0.0, 31.0))
    g6 = int(_clamp(math.floor(g8 * (63.0 / 255.0) + tb), 0.0, 63.0))
    b5 = int(_clamp(math.floor(b8 * (31.0 / 255.0) + tb), 0.0, 31.0))
    return (r5 * 255) // 31, (g6 * 255) // 63, (b5 * 255) // 31


def render_v4_sphere_viewport(
    pk_480_rgb: bytearray,
    pk_480_alpha: bytearray,
    pk_720_rgb: bytearray,
    pk_720_alpha: bytearray,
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
    1:1 真实 360x360 V4.6 方案 A 预览渲染（对齐 C/WASM 渲染器）：
    - 钢琴黑/深海曜石光滑球腔内壁 + 午夜钴蓝背板 + 1.5px 内底折角
    - z=0.52 哈苏日照金山孤峰越过 R_BACK=152 遮挡内壁
    - z=0.38 偏心亮白云，R_CLOUD_Z=167.5，9px 纯 Alpha 羽化（绝不压暗云体 RGB）
    - z=0.25 极低矮自然冷岩雪麓底座
    - 1.8px 蓝宝石级玻璃折光唇边 + 沉黑贴框（无顶弧灰雾）
    """
    W = H = 360
    cx = cy = 179.5
    r_outer = 180.0
    r_wall_out = 175.5
    r_inner_clip = 174.8
    cloud_feather_px = 9.0

    zt = zoom_t * zoom_t * (3.0 - 2.0 * zoom_t)
    roll_n = _clamp(roll_deg / 15.0, -1.0, 1.0)
    pitch_n = _clamp(pitch_deg / 15.0, -1.0, 1.0)
    max_eye = 21.5 * (1.0 - 0.85 * zt)
    eye_x = roll_n * max_eye
    eye_y = pitch_n * max_eye

    r_back = 152.0 + 60.0 * zt
    cbx, cby = cx - eye_x, cy - eye_y
    light_cx, light_cy = cbx, cby - 0.24 * r_back

    cl_z_mul = 0.38 + (0.14 - 0.38) * zt
    r_cloud = 167.5 + 28.0 * zt
    ccx = cx - cl_z_mul * eye_x
    ccy = cy - cl_z_mul * eye_y

    use_zoom = zt > 0.5
    if use_zoom:
        pk_img, pk_a, pk_sz = pk_720_rgb, pk_720_alpha, PEAK_W
        pk_cx = _clamp(float(peak_x_720), 182.0, PEAK_W - 183.0)
        pk_cy = _clamp(float(peak_y_720) - 36.0, 182.0, PEAK_H - 183.0)
        pk_eye_mul = 0.24
    else:
        pk_img, pk_a, pk_sz = pk_480_rgb, pk_480_alpha, 480
        pk_cx = 240.0
        peak_tip_480_y = peak_y_720 * (480.0 / 720.0)
        pk_cy = _clamp(peak_tip_480_y + (180.0 - 102.0), 180.0, 480.0 - 180.0)
        pk_eye_mul = 0.52

    cloud_alpha_mul = 1.00 if not use_zoom else 0.30
    fg_vis = 1.0 - _smoothstep(0.0, 0.72, zt)
    cloud_y0 = float(cloud_y_offset) if not use_zoom else 244.0

    out = bytearray(W * H * 3)
    for y in range(H):
        dy = y - cy
        row_off = y * W * 3
        for x in range(W):
            dx = x - cx
            r_pix = math.sqrt(dx * dx + dy * dy)
            if r_pix > r_outer:
                out[row_off + x * 3:row_off + x * 3 + 3] = b"\x03\x05\x08"
                continue

            dxb, dyb = x - cbx, y - cby
            r_back_d = math.sqrt(dxb * dxb + dyb * dyb)
            if r_back_d <= r_back:
                # Layer 0: 午夜钴蓝背板 + 10px 内壁投影 AO + 1.5px 内底折角
                rl = math.sqrt((x - light_cx) ** 2 + (y - light_cy) ** 2)
                g = 1.0 - _smoothstep(0.0, 168.0, rl)
                rem = r_back - r_back_d
                if not use_zoom and rem < 10.0:
                    g *= 1.0 - 0.72 * ((10.0 - rem) / 10.0)
                rf = 3.0 + 10.0 * g
                gf = 10.0 + 27.0 * g
                bf = 34.0 + 54.0 * g
                if not use_zoom and rem < 1.5:
                    ang = math.atan2(dyb, dxb)
                    sa, ca = math.sin(ang), math.cos(ang)
                    b_top = _clamp(0.56 - 0.44 * sa, 0.0, 1.0)
                    b_side = math.exp(-(((abs(ca) - 0.94) / 0.34) ** 2)) * 0.36
                    bev = _clamp(0.20 + 0.68 * (b_top ** 1.30) + b_side, 0.18, 1.0)
                    ew = (1.5 - rem) / 1.5
                    ba = (ew * ew) * bev * 0.25
                    rf = _mix(rf, 76.0, ba)
                    gf = _mix(gf, 118.0, ba)
                    bf = _mix(bf, 172.0, ba)
            else:
                # Layer 1: 钢琴黑/深海曜石光滑球腔内壁 + 1.5px 内底折角
                ang = math.atan2(dyb, dxb)
                ca, sa = math.cos(ang), math.sin(ang)
                vx, vy = cx - cbx, cy - cby
                udotv = ca * vx + sa * vy
                disc = r_wall_out * r_wall_out - (vx * vx + vy * vy - udotv * udotv)
                w_ring = max(1.5, udotv + math.sqrt(max(1.0, disc)) - r_back)
                d_in = r_back_d - r_back
                t = _clamp(d_in / w_ring, 0.0, 1.0)
                t_back = 1.0 - t
                top_raw = _clamp(0.50 - 0.50 * (sa * 0.94 + ca * 0.24), 0.0, 1.0)
                side_guide = math.exp(-(((abs(ca) - 0.90) / 0.22) ** 2)) * 0.22
                wl = _clamp((top_raw ** 1.55) * 0.85 + side_guide, 0.0, 1.0)
                atten = (1.0 - 0.30 * (t_back ** 1.25)) * (1.0 - 0.40 * _smoothstep(0.72, 1.0, t_back))
                lum_t = _clamp((0.095 + 0.895 * wl) * atten, 0.0, 1.0)
                rf = 3.0 + 16.0 * lum_t
                gf = 5.0 + 24.0 * lum_t
                bf = 11.0 + 36.0 * lum_t
                if not use_zoom and d_in < 1.5:
                    b_top = _clamp(0.56 - 0.44 * sa, 0.0, 1.0)
                    b_side = math.exp(-(((abs(ca) - 0.94) / 0.34) ** 2)) * 0.36
                    bev = _clamp(0.20 + 0.68 * (b_top ** 1.30) + b_side, 0.18, 1.0)
                    ew = (1.5 - d_in) / 1.5
                    ba = (ew * ew) * bev * 0.28
                    rf = _mix(rf, 86.0, ba)
                    gf = _mix(gf, 126.0, ba)
                    bf = _mix(bf, 178.0, ba)

            # Layer 2: V3 哈苏实拍日照金山孤峰 (z=0.52)
            if use_zoom or r_pix <= r_inner_clip:
                pu = pk_cx + pk_eye_mul * eye_x + dx
                pv = pk_cy + pk_eye_mul * eye_y + dy
                pr, pg, pb, pa = _sample_plane_bilinear(pk_img, pk_a, pk_sz, pk_sz, pu, pv, False)
                if pa > 0.004:
                    wall_ao = 1.0 if use_zoom else _mix(0.78, 1.0, _smoothstep(0.0, 10.0, r_inner_clip - r_pix))
                    rf = _mix(rf, pr * wall_ao, pa)
                    gf = _mix(gf, pg * wall_ao, pa)
                    bf = _mix(bf, pb * wall_ao, pa)

            # Layer 3: z=0.38 偏心亮白云 + 9px 纯 Alpha 羽化（绝不压暗 RGB！）
            r_cl_d = math.sqrt((x - ccx) ** 2 + (y - ccy) ** 2)
            if (use_zoom or r_pix <= r_inner_clip) and r_cl_d <= r_cloud:
                cv = y + cl_z_mul * eye_y - cloud_y0
                if 0.0 <= cv <= CLOUD_H - 1.0:
                    cu = cloud_u_px + cl_z_mul * eye_x + x
                    cr, cg, cb, ca_c = _sample_plane_bilinear(cloud_rgb, cloud_alpha, CLOUD_W, CLOUD_H, cu, cv, True)
                    ca_c *= cloud_alpha_mul
                    if ca_c > 0.004:
                        dist_in = r_cloud - r_cl_d
                        if not use_zoom and dist_in < cloud_feather_px:
                            cw = _clamp((dist_in - 1.0) / (cloud_feather_px - 1.0), 0.0, 1.0)
                            a_mul = cw * cw * (3.0 - 2.0 * cw)
                            ca_c *= a_mul
                        if ca_c > 0.004:
                            rf = _mix(rf, cr, ca_c)
                            gf = _mix(gf, cg, ca_c)
                            bf = _mix(bf, cb, ca_c)

            # Layer 4: 极低矮球底自然冷岩雪麓底座 (z=0.25)
            if fg_vis > 0.01 and r_pix <= r_inner_clip:
                fu = 230.0 + 0.25 * eye_x + dx
                fv = (230.0 - float(fg_y_offset)) + 0.25 * eye_y + dy
                if 0.0 <= fv <= FG_H - 1.0:
                    fr, fg, fb, fa = _sample_plane_bilinear(fg_rgb, fg_alpha, FG_W, FG_H, fu, fv, False)
                    fa *= fg_vis
                    if fa > 0.004:
                        rf = _mix(rf, fr, fa)
                        gf = _mix(gf, fg, fa)
                        bf = _mix(bf, fb, fa)

            # Layer 5: 蓝宝石级 1.8px 锐利清透玻璃折光唇边 + 沉黑贴框（无顶弧灰雾！）
            if not use_zoom and r_pix >= 174.4:
                ang = math.atan2(dy, dx)
                sa, ca = math.sin(ang), math.cos(ang)
                d_lip = (r_pix - 176.2) / 1.05
                lip_env = math.exp(-(d_lip * d_lip)) * _smoothstep(174.4, 175.3, r_pix) * (1.0 - _smoothstep(177.1, 177.8, r_pix))
                if lip_env > 0.001:
                    lip_nw = _clamp(0.54 - 0.46 * (sa * 0.88 + ca * 0.44), 0.0, 1.0)
                    lip_side = math.exp(-(((abs(ca) - 0.92) / 0.24) ** 2)) * 0.22
                    lip_dir = _clamp(0.18 + 0.82 * (lip_nw ** 1.65) + lip_side, 0.16, 1.0)
                    hl = lip_nw ** 1.60
                    lr = 68.0 + 130.0 * hl
                    lg = 96.0 + 126.0 * hl
                    lb = 132.0 + 116.0 * hl
                    la = lip_env * (20.0 / 32.0) * lip_dir
                    rf = _mix(rf, lr, la)
                    gf = _mix(gf, lg, la)
                    bf = _mix(bf, lb, la)
                if r_pix >= 177.8:
                    k = 1.0 - _smoothstep(177.8, 179.6, r_pix)
                    rf = _mix(3.0, rf, k)
                    gf = _mix(5.0, gf, k)
                    bf = _mix(8.0, bf, k)
            elif use_zoom and r_pix >= 177.8:
                k = 1.0 - _smoothstep(177.8, 179.6, r_pix)
                rf = _mix(3.0, rf, k)
                gf = _mix(5.0, gf, k)
                bf = _mix(8.0, bf, k)

            rq, gq, bq = _quantize_rgb565_bayer(rf, gf, bf, x, y)
            out[row_off + x * 3] = rq
            out[row_off + x * 3 + 1] = gq
            out[row_off + x * 3 + 2] = bq

    # 推镜山顶模式：适配午夜钴蓝高空的毛玻璃 Open-Meteo 气象卡片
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
                    br = 38.0 + 36.0 * top_b
                    bg = 64.0 + 48.0 * top_b
                    bb = 104.0 + 62.0 * top_b
                    out[idx] = int(out[idx] * 0.50 + br * 0.50)
                    out[idx + 1] = int(out[idx + 1] * 0.50 + bg * 0.50)
                    out[idx + 2] = int(out[idx + 2] * 0.50 + bb * 0.50)
                else:
                    out[idx] = int(out[idx] * 0.38 + 5)
                    out[idx + 1] = int(out[idx + 1] * 0.38 + 11)
                    out[idx + 2] = int(out[idx + 2] * 0.38 + 26)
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


def render_v4_quad_preview(panels: list[tuple[str, bytearray]], out_path: str, footer: str):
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

    parser = argparse.ArgumentParser(description="ESP-VoCat V4.6 方案 A (EVST v4) 离线打包与预览工具")
    parser.add_argument("--peak-src", default=os.path.join(assets_dir, "src_v3", "v3_layer1_everest_peak.jpg"), help="主峰原画路径")
    parser.add_argument("--cloud-src", default=os.path.join(assets_dir, "src_v3", "v3_layer2_clouds.jpg"), help="流云原画路径")
    parser.add_argument("--ridge-src", default=os.path.join(assets_dir, "src_v4", "v4_layer3_base_ridge.jpg"), help="雪麓底座原画路径")
    parser.add_argument("--out-bin", default=os.path.join(assets_dir, "everest_assets.bin"), help="输出 EVST v4 二进制文件路径")
    parser.add_argument("--out-preview", default=os.path.join(assets_dir, "v4_sphere_diorama_preview.png"), help="输出四宫格预览图路径")
    parser.add_argument("--copy-preview", default="", help="可选：同步复制四宫格预览图到指定路径")
    args = parser.parse_args()

    for p in (args.peak_src, args.cloud_src, args.ridge_src):
        if not os.path.isfile(p):
            print(f"错误：找不到源原画 {p}", file=sys.stderr)
            sys.exit(1)

    print(f"[1/6] 解码 V4.6 方案 A 三张原画 (Pillow={HAS_PIL})...")
    ew, eh, pk_1024 = load_image_rgb(args.peak_src)
    cw, ch, cl_1024 = load_image_rgb(args.cloud_src)
    fw, fh, fg_1024 = load_image_rgb(args.ridge_src)
    print(f"      peak={ew}x{eh}, clouds={cw}x{ch}, base_ridge={fw}x{fh}")

    print("[2/6] V3 哈苏日照金山天际线抠像 + 8 邻域最大连通域去碎屑 + 720x720 Bayer RGB565-BE/Alpha8...")
    pk_rgb, pk_alpha, pk_stats = build_v3_peak_v46(pk_1024, ew, eh, PEAK_W, PEAK_H)
    peak_be = encode_rgb565_be(pk_rgb, PEAK_W, PEAK_H, alpha_mask=pk_alpha, enforce_no_green_spill=True)
    peak_x = pk_stats["peak_x"]
    peak_y = pk_stats["peak_y"]
    peak_sky_row = pk_stats["peak_sky_row"]
    c1 = pk_stats["cc_1024"]
    c2 = pk_stats["cc_1024_aa"]
    c3 = pk_stats["cc_720"]
    print(
        f"      peak=({peak_x}, {peak_y}) [{peak_x/PEAK_W*100:.1f}%, {peak_y/PEAK_H*100:.1f}%], "
        f"sky_row={peak_sky_row}, 有效像素={pk_stats['solid_pixels']}, 原图微弱绿偏夹紧前={pk_stats['raw_green_pixels']}"
    )
    print(
        f"      8邻域连通域过滤: 1024初筛[共{c1['total_components']}域, 主域={c1['largest_area']}px, 剔除{c1['removed_components']}域/{c1['removed_pixels']}px (其中<200px:{c1['removed_small_components']}域/{c1['removed_small_pixels']}px)] | "
        f"1024AA后[剔除{c2['removed_components']}域/{c2['removed_pixels']}px] | "
        f"720校验[剔除{c3['removed_components']}域/{c3['removed_pixels']}px]"
    )

    print("[3/6] V4 低矮球底雪麓绿幕抠像 + 0 绿溢 + 自然冷岩雪调 (460x160)...")
    fg_rgb, fg_alpha, fg_stats = build_base_ridge_natural_v46(fg_1024, fw, fh, FG_FULL_SZ, FG_Y_OFFSET, FG_H)
    fg_be = encode_rgb565_be(fg_rgb, FG_W, FG_H, alpha_mask=fg_alpha, enforce_no_green_spill=True)
    print(
        f"      fg={FG_W}x{FG_H}, fg_y_offset={FG_Y_OFFSET} "
        f"(原始顶行={fg_stats['raw_top_non_zero_y']}, 对齐后顶行={fg_stats['top_non_zero_y']}, 自动下压={fg_stats['aligned']}), "
        f"有效像素={fg_stats['solid_pixels']}, 浮点绿溢={fg_stats['spill_pixels']}"
    )

    print("[4/6] V3 同源实拍暖白积云 160px 余弦横向无缝拼接 + 极克制暖金微光 (512x220)...")
    cloud_rgb, cloud_alpha, seam_diff, cl_crop = build_v3_real_clouds_v46(cl_1024, cw, ch, CLOUD_W, CLOUD_H, blend_w=160)
    cloud_be = encode_rgb565_be(cloud_rgb, CLOUD_W, CLOUD_H, alpha_mask=cloud_alpha)
    print(
        f"      cloud={CLOUD_W}x{CLOUD_H}, crop_y={cl_crop[0]}..{cl_crop[1]}, "
        f"cloud_y_offset={CLOUD_Y_OFFSET}, 左右接缝 Alpha 平均差={seam_diff:.2f}/255"
    )

    print("[5/6] 封装 EVST v4 64B Header + 6 段连续数据并全量回读自校验...")
    info = pack_assets_bin_v4(
        args.out_bin,
        peak_be,
        pk_alpha,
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
        f"magic={info['magic_hex']} | crc32={info['crc32_hex']} | "
        f"RGB565绿溢: peak={info['peak_spill_565']}/{info['peak_solid']}, fg={info['fg_spill_565']}/{info['fg_solid']}"
    )

    print("[6/6] 基于打包后 EVST v4 数据渲染 V4.6 钢琴黑球腔四宫格预览图...")
    pk_720_q = decode_rgb565_be_to_rgb(peak_be, PEAK_W, PEAK_H)
    pk_720_rgba = bytearray(PEAK_W * PEAK_H * 4)
    for i in range(PEAK_W * PEAK_H):
        i3, i4 = i * 3, i * 4
        pk_720_rgba[i4] = pk_720_q[i3]
        pk_720_rgba[i4 + 1] = pk_720_q[i3 + 1]
        pk_720_rgba[i4 + 2] = pk_720_q[i3 + 2]
        pk_720_rgba[i4 + 3] = pk_alpha[i]
    pk_480_rgba = resize_rgba_premul_area(pk_720_rgba, PEAK_W, PEAK_H, 480, 480, despill=True)
    pk_480_q = bytearray(480 * 480 * 3)
    pk_480_a = bytearray(480 * 480)
    for i in range(480 * 480):
        i3, i4 = i * 3, i * 4
        pk_480_q[i3] = pk_480_rgba[i4]
        pk_480_q[i3 + 1] = pk_480_rgba[i4 + 1]
        pk_480_q[i3 + 2] = pk_480_rgba[i4 + 2]
        pk_480_a[i] = pk_480_rgba[i4 + 3]

    fg_q_rgb = decode_rgb565_be_to_rgb(fg_be, FG_W, FG_H)
    cl_q_rgb = decode_rgb565_be_to_rgb(cloud_be, CLOUD_W, CLOUD_H)

    p1 = render_v4_sphere_viewport(
        pk_480_q, pk_480_a, pk_720_q, pk_alpha, peak_x, peak_y,
        cl_q_rgb, cloud_alpha, CLOUD_Y_OFFSET, fg_q_rgb, fg_alpha, FG_Y_OFFSET,
        roll_deg=-15.0, pitch_deg=0.0, cloud_u_px=40.0, zoom_t=0.0, show_hud=False,
    )
    p2 = render_v4_sphere_viewport(
        pk_480_q, pk_480_a, pk_720_q, pk_alpha, peak_x, peak_y,
        cl_q_rgb, cloud_alpha, CLOUD_Y_OFFSET, fg_q_rgb, fg_alpha, FG_Y_OFFSET,
        roll_deg=+15.0, pitch_deg=0.0, cloud_u_px=120.0, zoom_t=0.0, show_hud=False,
    )
    p3 = render_v4_sphere_viewport(
        pk_480_q, pk_480_a, pk_720_q, pk_alpha, peak_x, peak_y,
        cl_q_rgb, cloud_alpha, CLOUD_Y_OFFSET, fg_q_rgb, fg_alpha, FG_Y_OFFSET,
        roll_deg=-12.0, pitch_deg=+12.0, cloud_u_px=75.0, zoom_t=0.0, show_hud=False,
    )
    p4 = render_v4_sphere_viewport(
        pk_480_q, pk_480_a, pk_720_q, pk_alpha, peak_x, peak_y,
        cl_q_rgb, cloud_alpha, CLOUD_Y_OFFSET, fg_q_rgb, fg_alpha, FG_Y_OFFSET,
        roll_deg=0.0, pitch_deg=0.0, cloud_u_px=40.0, zoom_t=1.0, show_hud=True,
    )

    panels = [
        ("1. V4.6 A · LEFT (-15°) · 9PX CLOUD", p1),
        ("2. V4.6 A · RIGHT (+15°) · CLOUD T=3S", p2),
        ("3. V4.6 A · UP-LEFT (-12°, +12°)", p3),
        ("4. ZOOM SUMMIT · OPEN-METEO HUD", p4),
    ]
    footer = (
        f"EVST V4.6 PLAN-A | PEAK=({peak_x},{peak_y}) FG_Y={FG_Y_OFFSET} CL_Y={CLOUD_Y_OFFSET} "
        f"SKY={peak_sky_row} | CRC={info['crc32_hex']}"
    )
    render_v4_quad_preview(panels, args.out_preview, footer)
    print(f"      预览图已输出: {args.out_preview}")

    if args.copy_preview:
        os.makedirs(os.path.dirname(os.path.abspath(args.copy_preview)), exist_ok=True)
        shutil.copy2(args.out_preview, args.copy_preview)
        print(f"      已同步复制至: {args.copy_preview}")

    print(f"全部完成! 总耗时 {time.time() - t0:.2f}s")


if __name__ == "__main__":
    main()
