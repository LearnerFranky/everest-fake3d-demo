#!/usr/bin/env python3
"""
ESP-VoCat V1.0 (360x360 圆形 IPS) 珠穆朗玛峰 V4「球内微缩珠峰 (Sphere Diorama)」
EVST v4 视觉资产离线打包与四宫格预览工具

功能（零第三方依赖；若安装 Pillow 自动加速，否则自动调用 Windows .NET System.Drawing 无损解码）：
1. 读取 assets/src_v4/ 中 3 张 Nano Banana 1024x1024 原画：
   - v4_layer1_miniature_peak.jpg  (纯亮绿幕 #00FF00 背景独立微缩孤峰雕塑)
   - v4_layer2_warm_clouds.jpg     (纯黑 #000000 背景蓬松暖粉白软云)
   - v4_layer3_base_ridge.jpg      (纯亮绿幕 #00FF00 背景极低矮球底暗蓝雪麓底座)
2. 独立微缩孤峰 (720x720 RGB565-BE + Alpha8)：
   - 1024px 全分辨率色差抠像 + 1px 收缩去 JPEG 振铃 + 严格 0 绿溢 Despill (G <= max(R, B))；
   - 无损保留炽热橘金/琥珀峰顶高光与高反差冰蓝冷白雪岩纹理；
   - Premultiplied Alpha 面积滤波下采样至 720x720，实测主峰顶 (peak_x, peak_y) 与安全行 peak_sky_row；
   - IGN 非周期轻抖动编码 RGB565-BE (1,036,800 B) + 量化后 0 绿溢二次夹紧，透明区清 0x0000，
     附带 8-bit 抗锯齿 Alpha 遮罩 (518,400 B)。
3. 极低矮球底暗蓝雪麓底座 (460x160 RGB565-BE + Alpha8, fg_y_offset=300)：
   - 1024px 全分辨率色差抠像 + 1px 收缩 + 严格 0 绿溢 + 冷暗深蓝雪调 + 底部 18% 柔和沉黑；
   - Premultiplied Alpha 下采样至 460x460 后校验非零顶行 >= 300（若略高则自动等比下压对齐）；
   - 编码 RGB565-BE (147,200 B) + Alpha8 (73,600 B)。
4. 缠绕山腰的蓬松暖粉白软云 (512x220 RGB565-BE + Alpha8, cloud_y_offset=144)：
   - 智能裁剪有效云带并经 160px 超宽余弦交叉羽化拼接为 100% 横向无缝循环 512x220；
   - 按 max(R,G,B) 亮度提取丝滑 Alpha + 去黑底反乘 (Unpremultiply)，完整保留暖粉/桃白高光与淡紫蓝阴影；
   - 编码 RGB565-BE (225,280 B) + Alpha8 (112,640 B)。
5. 严格按 64 字节小端 EVST v4 协议封装 assets/everest_assets.bin（总大小 2,113,984 B，6 段连续排布 + 全数据区 IEEE CRC32 自校验）。
6. 直接从打包后的 EVST v4 RGB565-BE 与 Alpha8 数据渲染 1:1 360x360 四宫格预览图 assets/v4_sphere_diorama_preview.png
   （模拟连续光滑球腔内壁 + 午夜藏蓝背板 + 孤峰遮挡内壁 + 暖粉软云 + 低矮底座 + 玻璃外唇边与顶弧新月反光 + 推镜 HUD）。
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

# ==================== EVST v4 二进制协议常量 ====================
EVST_MAGIC = 0x54535645  # "EVST" little-endian
EVST_VERSION = 4
HEADER_SIZE = 64

PEAK_W, PEAK_H = 720, 720
FG_FULL_SZ = 460
FG_W, FG_H = 460, 160
FG_Y_OFFSET = 300        # 球底暗蓝雪麓底座在 460x460 全景坐标系中的起始 Y (300..459)
CLOUD_W, CLOUD_H = 512, 220
CLOUD_Y_OFFSET = 144     # 暖粉软云在 360 圆屏全景零倾角下的 1:1 基准起始 Y (144..363)

EXPECTED_DATA_SIZE = (
    PEAK_W * PEAK_H * 2
    + PEAK_W * PEAK_H
    + FG_W * FG_H * 2
    + FG_W * FG_H
    + CLOUD_W * CLOUD_H * 2
    + CLOUD_W * CLOUD_H
)  # 2,113,920 B

# 标准递归 4x4 Bayer 有序抖动矩阵（值域 0..15，消除 RGB565 色彩断层）
BAYER_16 = (
    (0, 8, 2, 10),
    (12, 4, 14, 6),
    (3, 11, 1, 9),
    (15, 7, 13, 5),
)
BAYER_4X4 = tuple(tuple((v + 0.5) / 16.0 - 0.5 for v in row) for row in BAYER_16)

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


def resize_rgba_premul_area(src_rgba: bytearray, sw: int, sh: int, dw: int, dh: int, despill: bool = True) -> bytearray:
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


# ==================== RGB888 -> RGB565 大端编码 (标准 4x4 Bayer 全步长抖动 + 0 绿溢夹紧) ====================
def encode_rgb565_be(
    rgb: bytearray,
    w: int,
    h: int,
    dither_strength: float = 1.0,
    alpha_mask: bytearray | None = None,
    enforce_no_green_spill: bool = False,
) -> bytearray:
    """
    编码为 RGB565 大端字节序 (Big-Endian)，采用标准递归 4x4 Bayer 有序抖动 (BAYER_16)：
    - 全步长 s_rb=8.0 / s_g=4.0 在 RGB565 量化前执行，彻底消除暗蓝/云边/雪坡断层；
    - 透明像素 (a==0) 强制写 0x0000；
    - 若 enforce_no_green_spill=True，量化后校验并夹紧 g6，确保 //31 与位扩展还原均 0 绿溢。
    """
    out = bytearray(w * h * 2)
    dst = 0
    s_rb = 8.0 * dither_strength
    s_g = 4.0 * dither_strength
    for y in range(h):
        row3 = y * w * 3
        row1 = y * w
        brow = BAYER_4X4[y & 3]
        for x in range(w):
            if alpha_mask is not None and alpha_mask[row1 + x] == 0:
                out[dst] = 0
                out[dst + 1] = 0
                dst += 2
                continue
            d = brow[x & 3]
            idx = row3 + x * 3
            r = rgb[idx] + d * s_rb
            g = rgb[idx + 1] + d * s_g
            b = rgb[idx + 2] + d * s_rb
            ri = 0 if r < 0 else (255 if r > 255 else int(r + 0.5))
            gi = 0 if g < 0 else (255 if g > 255 else int(g + 0.5))
            bi = 0 if b < 0 else (255 if b > 255 else int(b + 0.5))
            r5 = ri >> 3
            g6 = gi >> 2
            b5 = bi >> 3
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


# ==================== 通用 1024px 全分辨率绿幕色差抠像 + 1px 收缩 ====================
def _chroma_key_green(src_rgb: bytearray, sw: int, sh: int, low_ex: int = 14, high_ex: int = 50) -> bytearray:
    """
    全分辨率色差绿幕抠像：
    - 橘金/琥珀峰顶满足 R >= G，故 g_ex = G - max(R,B) <= 0，100% 无损保留；
    - 1px 边缘安全收缩消除 JPEG 4:2:0 8x8 绿幕块振铃；
    - 剔除 3x3 孤立噪点。
    """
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

    # 1px 边缘安全收缩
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

    # 剔除 3x3 孤立悬浮噪点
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

    # 最外 2px 左右与顶边若只是微弱残留也清零
    for x in range(sw):
        if alpha_out[x] < 128:
            alpha_out[x] = 0
    return alpha_out


# ==================== 段 1 & 2: 独立微缩珠峰孤峰 (720x720 RGB565-BE + Alpha8) ====================
def build_miniature_peak_v4(
    src_rgb: bytearray,
    sw: int,
    sh: int,
    out_w: int = PEAK_W,
    out_h: int = PEAK_H,
) -> tuple[bytearray, bytearray, dict]:
    """
    1024px 全分辨率绿幕抠像 + 严格 0 绿溢 Despill + 保留炽热橘金峰顶与冷冽冰蓝雪岩 +
    Premultiplied Alpha 下采样至 720x720，并从 peak_alpha 实测峰尖 (peak_x, peak_y) 与安全行 peak_sky_row。
    """
    alpha_clean = _chroma_key_green(src_rgb, sw, sh, low_ex=14, high_ex=50)
    rgba = bytearray(sw * sh * 4)

    for y in range(sh):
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

            # 1) 严格 0 绿溢 Despill（橘金/琥珀亮黄满足 R >= G，完全无损保留！）
            rb_max = r if r >= b else b
            spill = g - rb_max
            if spill > 0:
                g = rb_max
                if spill > 6:
                    rb_avg = (r + b) >> 1
                    g = int(g * 0.45 + rb_avg * 0.55)

            # 1.5) V4.5 电影三色调统一（午夜钴蓝阴影 + 清澈冰蓝白雪坡 + 炽热熔岩橘红金峰顶）
            vy = y / float(sh)
            lum = (0.30 * r + 0.59 * g + 0.11 * b) / 255.0
            warm_score = _smoothstep(14.0, 52.0, float(r - b)) * _smoothstep(0.56, 0.24, vy)
            cold_score = (1.0 - warm_score) * _smoothstep(0.22, 0.42, vy)

            rf = float(r)
            gf = float(g)
            bf = float(b)

            if warm_score > 0.001:
                # 峰顶炽热橘红金/琥珀高光（偏熔岩暖橙金而非枯黄）
                w_glow = warm_score * _smoothstep(0.18, 0.80, lum)
                wr = _clamp(rf * 1.22 + 36.0 * w_glow, 0.0, 255.0)
                wg = _clamp(gf * 0.84 + 2.0 * w_glow, 0.0, 255.0)
                wb = _clamp(bf * 0.46 - 14.0 * w_glow, 0.0, 255.0)
                rf = _mix(rf, wr, warm_score)
                gf = _mix(gf, wg, warm_score)
                bf = _mix(bf, wb, warm_score)

            if cold_score > 0.001:
                # 压实暗部至午夜钴蓝阴影 (#05102B 体系)，自然融进暗箱背板消除白纸抠图感
                c_sig = (lum - 0.44) * 1.48 + 0.40
                c_gain = _clamp(c_sig, 0.04, 1.15) / max(0.06, lum)
                snow_hi = _smoothstep(0.42, 0.85, lum)
                cr = rf * c_gain * _mix(0.52, 0.82, snow_hi)
                cg = gf * c_gain * _mix(0.76, 0.98, snow_hi)
                cb = bf * c_gain * _mix(1.24, 1.18, snow_hi) + _mix(18.0, 22.0, snow_hi)
                # 极深岩脊进一步压向深邃钴蓝暗影
                shadow_w = 1.0 - _smoothstep(0.06, 0.38, lum)
                cr = _mix(cr, 5.0, shadow_w * 0.55)
                cg = _mix(cg, 16.0, shadow_w * 0.50)
                cb = _mix(cb, 46.0, shadow_w * 0.45)
                rf = _mix(rf, _clamp(cr, 0.0, 255.0), cold_score)
                gf = _mix(gf, _clamp(cg, 0.0, 255.0), cold_score)
                bf = _mix(bf, _clamp(cb, 0.0, 255.0), cold_score)

            r = int(_clamp(rf, 0.0, 255.0) + 0.5)
            g = int(_clamp(gf, 0.0, 255.0) + 0.5)
            b = int(_clamp(bf, 0.0, 255.0) + 0.5)

            # 2) 半透明山脊边自然溶入暗箱午夜钴蓝 (#05102B)，杜绝亮白/灰毛边
            if a < 240:
                et = a / 240.0
                if r > b + 20:
                    r = int(r * et + r * 0.88 * (1.0 - et))
                    g = int(g * et + g * 0.68 * (1.0 - et))
                    b = int(b * et + b * 0.42 * (1.0 - et))
                else:
                    r = int(r * et + 6.0 * (1.0 - et))
                    g = int(g * et + 18.0 * (1.0 - et))
                    b = int(b * et + 46.0 * (1.0 - et))

            gl = r if r >= b else b
            if g > gl:
                g = gl

            i4 = idx * 4
            rgba[i4] = 255 if r > 255 else (0 if r < 0 else r)
            rgba[i4 + 1] = 255 if g > 255 else (0 if g < 0 else g)
            rgba[i4 + 2] = 255 if b > 255 else (0 if b < 0 else b)
            rgba[i4 + 3] = a

    peak_720 = resize_rgba_premul_area(rgba, sw, sh, out_w, out_h, despill=True)
    peak_rgb = bytearray(out_w * out_h * 3)
    peak_alpha = bytearray(out_w * out_h)

    solid_cnt = 0
    spill_cnt = 0
    for i in range(out_w * out_h):
        i4 = i * 4
        a = peak_720[i4 + 3]
        peak_alpha[i] = a
        if a > 0:
            solid_cnt += 1
            r, g, b = peak_720[i4], peak_720[i4 + 1], peak_720[i4 + 2]
            if g > (r if r >= b else b):
                spill_cnt += 1
            i3 = i * 3
            peak_rgb[i3] = r
            peak_rgb[i3 + 1] = g
            peak_rgb[i3 + 2] = b

    # 从 peak_alpha 实测主峰最顶端精确坐标 (peak_x, peak_y) 与纯透明安全行 peak_sky_row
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
                if av >= 32:
                    strong += 1
        if nz > 0 and min_any_y == out_h:
            min_any_y = y
        if strong >= 2 and peak_y == out_h:
            peak_y = y
            break
    if peak_y >= out_h:
        peak_y = int(out_h * 0.25)
    if min_any_y >= out_h:
        min_any_y = peak_y

    # 在峰尖 2 行内计算 X 加权质心
    wx_sum = 0.0
    w_sum = 0.0
    for y in range(peak_y, min(out_h, peak_y + 3)):
        row = y * out_w
        for x in range(out_w):
            av = peak_alpha[row + x]
            if av >= 24:
                wx_sum += x * av
                w_sum += av
    peak_x = int(round(wx_sum / max(1.0, w_sum))) if w_sum > 0 else out_w // 2
    peak_sky_row = max(0, min(min_any_y, peak_y) - 7)

    # 统计横向宽度占比（供检视）
    min_x, max_x = out_w, 0
    for y in range(out_h):
        row = y * out_w
        for x in range(out_w):
            if peak_alpha[row + x] >= 32:
                if x < min_x:
                    min_x = x
                if x > max_x:
                    max_x = x

    stats = {
        "peak_x": peak_x,
        "peak_y": peak_y,
        "peak_sky_row": peak_sky_row,
        "min_any_y": min_any_y,
        "width_ratio": (max_x - min_x + 1) / float(out_w) if max_x >= min_x else 0.0,
        "solid_pixels": solid_cnt,
        "spill_pixels": spill_cnt,
    }
    return peak_rgb, peak_alpha, stats


# ==================== 段 3 & 4: 极低矮球底暗蓝雪麓底座 (460x160, fg_y_offset=300) ====================
def build_base_ridge_v4(
    src_rgb: bytearray,
    sw: int,
    sh: int,
    full_sz: int = FG_FULL_SZ,
    y_offset: int = FG_Y_OFFSET,
    out_h: int = FG_H,
) -> tuple[bytearray, bytearray, dict]:
    """
    1024px 全分辨率绿幕抠像 + 严格 0 绿溢 + 冷暗深蓝雪调 + 底部 18% 柔和沉黑，
    Premultiplied Alpha 下采样至 460x460 后确保非零顶行 >= y_offset(300)，若略高则自动等比下压对齐。
    """
    alpha_clean = _chroma_key_green(src_rgb, sw, sh, low_ex=14, high_ex=50)
    rgba = bytearray(sw * sh * 4)

    for y in range(sh):
        vy = y / float(sh)
        # 底部 18% 柔和沉入暗黑，无缝融合球底玻璃唇边与外框
        bot_shade = 1.0 - 0.72 * _smoothstep(0.82, 1.00, vy)
        r_gain = 0.68 * bot_shade
        g_gain = 0.76 * bot_shade
        b_gain = 0.92 * bot_shade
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
            spill = g - rb_max
            if spill > 0:
                g = rb_max
                if spill > 6:
                    rb_avg = (r + b) >> 1
                    g = int(g * 0.45 + rb_avg * 0.55)

            if a < 240:
                et = a / 240.0
                r = int(r * et + 10.0 * (1.0 - et))
                g = int(g * et + 18.0 * (1.0 - et))
                b = int(b * et + 38.0 * (1.0 - et))

            # 冷暗深蓝雪麓调色：压暗暗部岩体至深靛黑、保留清冽冰蓝雪脊微光
            lum = (0.30 * r + 0.59 * g + 0.11 * b) / 255.0
            c_sig = (lum - 0.44) * 1.28 + 0.36
            c_mul = _clamp(c_sig, 0.05, 1.05) / max(0.08, lum)
            ice_hi = _smoothstep(0.36, 0.86, lum) * bot_shade
            rf = _clamp(r * r_gain * c_mul * 0.82 + ice_hi * 4.0, 0.0, 255.0)
            gf = _clamp(g * g_gain * c_mul * 0.94 + ice_hi * 12.0, 0.0, 255.0)
            bf = _clamp(b * b_gain * c_mul * 1.12 + ice_hi * 24.0 + 4.0 * bot_shade, 0.0, 255.0)
            gl = rf if rf >= bf else bf
            if gf > gl:
                gf = gl

            i4 = idx * 4
            rgba[i4] = int(rf + 0.5)
            rgba[i4 + 1] = int(gf + 0.5)
            rgba[i4 + 2] = int(bf + 0.5)
            rgba[i4 + 3] = a

    fg_460 = resize_rgba_premul_area(rgba, sw, sh, full_sz, full_sz, despill=True)

    # 实测非零顶行
    raw_top_y = full_sz
    for y in range(full_sz):
        row = y * full_sz * 4
        if any(fg_460[row + x * 4 + 3] > 0 for x in range(full_sz)):
            raw_top_y = y
            break

    # 若原画底座略高 (raw_top_y < y_offset)，自动等比垂直压缩并锚定底边至 [y_offset+4 .. full_sz-1]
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

    # 裁剪下半区 460x160 (y=y_offset..y_offset+out_h-1)
    fg_rgb = bytearray(full_sz * out_h * 3)
    fg_alpha = bytearray(full_sz * out_h)
    solid_cnt = 0
    spill_cnt = 0
    for y in range(out_h):
        src_row = (y + y_offset) * full_sz * 4
        dst_r3 = y * full_sz * 3
        dst_r1 = y * full_sz
        # 确保最底 18% 在最终输出中也丝滑沉黑（即使经过垂直重采样）
        vy_out = y / float(out_h)
        bot_extra = 1.0 - 0.35 * _smoothstep(0.82, 1.00, vy_out)
        for x in range(full_sz):
            si = src_row + x * 4
            a = fg_460[si + 3]
            fg_alpha[dst_r1 + x] = a
            if a > 0:
                solid_cnt += 1
                r = int(fg_460[si] * bot_extra + 0.5)
                g = int(fg_460[si + 1] * bot_extra + 0.5)
                b = int(fg_460[si + 2] * bot_extra + 0.5)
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


# ==================== 段 5 & 6: 缠绕山腰的蓬松暖粉白软云 (512x220) ====================
def build_warm_clouds_v4(
    src_rgb: bytearray,
    sw: int,
    sh: int,
    out_w: int = CLOUD_W,
    out_h: int = CLOUD_H,
    blend_w: int = 160,
) -> tuple[bytearray, bytearray, float, tuple[int, int]]:
    """
    将纯黑 #000000 背景暖粉白蓬松软云预处理为 512x220 横向 100% 无缝循环云带：
    - 智能探测有效云带垂直范围（留 4% 安全余量，防截断饱满云顶）；
    - 160px 超宽余弦交叉羽化横向无缝拼接；
    - max(R, G, B) 提取丝滑 Alpha + 去黑底反乘，忠实保留暖玫瑰粉/桃白高光与冷紫蓝阴影。
    """
    # 智能探测有效云带上下界
    y_min = sh
    y_max = 0
    for y in range(sh):
        row = y * sw * 3
        row_max = 0
        for x in range(0, sw, 4):
            i = row + x * 3
            m = src_rgb[i]
            if src_rgb[i + 1] > m:
                m = src_rgb[i + 1]
            if src_rgb[i + 2] > m:
                m = src_rgb[i + 2]
            if m > row_max:
                row_max = m
        if row_max > 18:
            if y < y_min:
                y_min = y
            if y > y_max:
                y_max = y

    if y_max <= y_min + 64:
        y0, y1 = int(sh * 0.22), int(sh * 0.94)
    else:
        pad_top = int(sh * 0.04)
        pad_bot = int(sh * 0.04)
        y0 = max(0, y_min - pad_top)
        y1 = min(sh, y_max + pad_bot)

    ch_crop = y1 - y0
    cropped = src_rgb[y0 * sw * 3:y1 * sw * 3]

    # 将明亮蓬松云带映射至画布偏下 (y=58..219)，右侧饱满涌起、山脚洁净柔绕，彻底露出左侧冰蓝雪岩
    ext_w = out_w + blend_w
    cloud_pad_top = 58
    cloud_band_h = out_h - cloud_pad_top
    scaled_band = resize_rgb_area(cropped, sw, ch_crop, ext_w, cloud_band_h)
    scaled = bytearray(ext_w * out_h * 3)
    scaled[cloud_pad_top * ext_w * 3:out_h * ext_w * 3] = scaled_band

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

    # 严格以 out_w 为周期的非对称疏密包络（x≈316 右侧饱满涌起，x≈60 左侧轻透洁净）
    asym_lut = [0.36 + 0.64 * (0.5 + 0.5 * math.cos(2.0 * math.pi * (x - 316.0) / float(out_w))) for x in range(out_w)]

    cloud_rgb = bytearray(out_w * out_h * 3)
    cloud_alpha = bytearray(out_w * out_h)
    for y in range(out_h):
        vy = y / float(out_h)
        v_fade = _smoothstep(0.24, 0.36, vy) * _smoothstep(1.0, 0.90, vy)
        row3 = y * out_w * 3
        row1 = y * out_w
        for x in range(out_w):
            i3 = row3 + x * 3
            r = seamless_rgb[i3] / 255.0
            g = seamless_rgb[i3 + 1] / 255.0
            b = seamless_rgb[i3 + 2] / 255.0

            c_max = max(r, g, b)
            if c_max <= 0.032 or v_fade <= 0.001:
                continue

            # 提高核心饱满度、裁掉极暗灰烟尾，彻底杜绝山腰脏泥感
            a_raw = _smoothstep(0.032, 0.72, c_max ** 0.78)
            w_asym = _mix(asym_lut[x], 1.0, 0.42 * _smoothstep(0.68, 0.92, vy))
            alpha = _clamp(a_raw * 0.94 * v_fade * w_asym, 0.0, 0.94)
            if alpha < 0.010:
                continue

            # 去黑底反乘 + 提亮纯净晚霞粉白奶油云质感（绝不发灰发褐！）
            denom = max(alpha, 0.22)
            ur = _clamp((r / denom) * 1.12 + 0.10, 0.0, 1.0)
            ug = _clamp((g / denom) * 1.08 + 0.06, 0.0, 1.0)
            ub = _clamp((b / denom) * 1.10 + 0.09, 0.0, 1.0)

            # 暗部拉向清透淡薰衣草蓝紫，高光点亮纯净暖玫瑰粉/桃白
            lum_c = 0.30 * ur + 0.59 * ug + 0.11 * ub
            cool_sh = 1.0 - _smoothstep(0.32, 0.78, lum_c)
            ur = _mix(ur, max(ur, 0.78), cool_sh * 0.35)
            ug = _mix(ug, max(ug, 0.76), cool_sh * 0.30)
            ub = _mix(ub, max(ub, 0.92), cool_sh * 0.45)

            pink_hi = _smoothstep(0.40, 0.92, c_max) * 0.26
            ur = _clamp(ur + pink_hi * 0.28, 0.0, 1.0)
            ug = _clamp(ug + pink_hi * 0.06, 0.0, 1.0)
            ub = _clamp(ub + pink_hi * 0.14, 0.0, 1.0)

            # 极薄云雾边缘向纯净粉白柔化，绝无灰黑烟边
            thin_t = _smoothstep(0.34, 0.04, alpha)
            ur = _mix(ur, 1.00, thin_t * 0.55)
            ug = _mix(ug, 0.90, thin_t * 0.55)
            ub = _mix(ub, 0.96, thin_t * 0.55)

            cloud_rgb[i3] = int(ur * 255.0 + 0.5)
            cloud_rgb[i3 + 1] = int(ug * 255.0 + 0.5)
            cloud_rgb[i3 + 2] = int(ub * 255.0 + 0.5)
            cloud_alpha[row1 + x] = int(alpha * 255.0 + 0.5)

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
    """
    严格按 64 字节小端 EVST v4 协议打包 6 段连续数据，写盘后完整回读逐字段核验。
    """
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

    # 全量回读校验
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

    # 回读 6 段并二次校验 0 绿溢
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


# ==================== V4 球内微缩珠峰 四宫格预览渲染 ====================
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


def _shade_midnight_backdrop(dx: float, dy: float, dist_b: float, r_back: float, dith: float) -> tuple[float, float, float]:
    """参考图同款午夜藏蓝球腔背板：中心偏上 #0D2558 向外柔和过渡至 #040E2A。"""
    u = dx / max(1.0, r_back)
    v = (dy + r_back * 0.16) / max(1.0, r_back)
    rad = _clamp(math.sqrt(u * u + v * v) / 1.15, 0.0, 1.0)
    g = 1.0 - (rad * rad * (0.68 + 0.32 * rad))
    rf = _mix(4.0, 13.0, g)
    gf = _mix(14.0, 37.0, g)
    bf = _mix(42.0, 88.0, g)
    # 靠近 R_BACK 边界 10px 轻微内壁投影 AO
    if dist_b > r_back - 10.0:
        ao_t = _clamp((dist_b - (r_back - 10.0)) / 10.0, 0.0, 1.0)
        ao = 1.0 - 0.38 * (ao_t * ao_t)
        rf *= ao
        gf *= ao
        bf *= ao
    return rf + dith * 0.8, gf + dith * 0.8, bf + dith * 1.1


def _shade_sphere_wall(ux: float, uy: float, t: float, dith: float) -> tuple[float, float, float]:
    """光滑半透暗色亚克力/深灰蓝玻璃内腔壁（基底 #0A0F1A，顶部最高约 #2A3B54）。"""
    top_light = max(0.0, 0.52 - 0.52 * uy) ** 1.35
    side_guide = math.exp(-((abs(ux) - 0.84) / 0.22) ** 2) * 0.20
    # 靠近内底圆 t->1 柔和收暗 AO，外口附近保持光滑过渡
    depth_atten = 1.0 - 0.48 * _smoothstep(0.55, 1.0, t)
    lip_soft = math.exp(-((t - 0.08) / 0.10) ** 2) * (0.30 + 0.70 * top_light)
    rf = (10.0 + 32.0 * (top_light * 0.88 + side_guide * 0.75) + 9.0 * lip_soft) * depth_atten
    gf = (15.0 + 44.0 * (top_light * 0.90 + side_guide * 0.80) + 12.0 * lip_soft) * depth_atten
    bf = (26.0 + 58.0 * (top_light * 0.92 + side_guide * 0.92) + 18.0 * lip_soft) * depth_atten
    return _clamp(rf + dith, 4.0, 62.0), _clamp(gf + dith, 7.0, 76.0), _clamp(bf + dith, 12.0, 98.0)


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
    1:1 真实 360x360 V4 球内微缩珠峰预览渲染（直接基于打包后的 EVST v4 RGB565-BE + Alpha8 还原数据）。
    """
    W = H = 360
    out = bytearray(W * H * 3)
    cx = cy = 179.5
    r_outer = 180.0
    r_outer2 = r_outer * r_outer
    r_wall_out = 175.5
    r_inner_clip = 174.5
    r_cloud = 173.5

    zt = zoom_t * zoom_t * (3.0 - 2.0 * zoom_t)
    roll_n = _clamp(roll_deg / 15.0, -1.0, 1.0)
    pitch_n = _clamp(pitch_deg / 15.0, -1.0, 1.0)
    max_eye = 30.0 * (1.0 - 0.85 * zt)
    eye_x = roll_n * max_eye
    eye_y = pitch_n * max_eye

    r_back = 142.0 + 65.0 * zt
    r_back2 = r_back * r_back
    cbx, cby = -1.00 * eye_x, -1.00 * eye_y

    use_zoom = zt > 0.5
    if use_zoom:
        pk_img, pk_a, pk_sz = pk_720_rgb, pk_720_alpha, PEAK_W
        pk_cx = _clamp(float(peak_x_720), 182.0, PEAK_W - 183.0)
        pk_cy = _clamp(float(peak_y_720) - 36.0, 182.0, PEAK_H - 183.0)
        pk_eye_mul = 0.24
    else:
        pk_img, pk_a, pk_sz = pk_480_rgb, pk_480_alpha, 480
        pk_cx = 240.0
        # 让峰尖稳稳落在 y ≈ 90..98，底部稳落球底弧内
        peak_y_480 = peak_y_720 * (480.0 / 720.0)
        target_screen_peak_y = 92.0
        pk_cy = peak_y_480 - (target_screen_peak_y - cy)
        pk_eye_mul = 0.52

    cloud_alpha_mul = 0.92 if not use_zoom else 0.26
    fg_vis = 1.0 - _smoothstep(0.0, 0.72, zt)
    fg_cx = FG_W * 0.50
    fg_cy_full = FG_FULL_SZ * 0.50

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
            dith = brow[x & 3] * 1.10

            dbx, dby = dx - cbx, dy - cby
            db2 = dbx * dbx + dby * dby
            in_back = db2 <= r_back2

            # ---- Layer 0: 午夜藏蓝球腔背板  |  Layer 1: 连续光滑球腔内壁 ----
            if in_back:
                dist_b = math.sqrt(db2)
                rf, gf, bf = _shade_midnight_backdrop(dbx, dby, dist_b, r_back, dith)
            else:
                t_wall = _solve_ring_t(dx, dy, r_wall_out, 0.0, 0.0, r_back, cbx, cby)
                rf, gf, bf = _shade_sphere_wall(ux, uy, t_wall, dith)

            # ---- 内底圆倒角高光线 (R_BACK ±1.5px) ----
            if not use_zoom:
                dist_b = math.sqrt(db2)
                if abs(dist_b - r_back) < 1.8:
                    top_f = max(0.0, 0.56 - 0.56 * uy) ** 1.15
                    bev = math.exp(-((dist_b - r_back) / 0.85) ** 2) * (0.16 + 0.84 * top_f) * 0.58
                    rf = _mix(rf, 48.0 + 44.0 * top_f, bev)
                    gf = _mix(gf, 76.0 + 58.0 * top_f, bev)
                    bf = _mix(bf, 128.0 + 70.0 * top_f, bev)

            # ---- Layer 2: 独立抠像微缩珠峰孤峰 (z=0.52，遮挡在光滑球腔内壁前方！) ----
            if r_pix <= r_inner_clip:
                px = pk_cx + dx + eye_x * pk_eye_mul
                py = pk_cy + dy + eye_y * pk_eye_mul
                pr, pg, pb, pa = _sample_plane_bilinear(pk_img, pk_a, pk_sz, pk_sz, px, py, wrap_x=False)
                if pa > 0.004:
                    rf = rf * (1.0 - pa) + pr * pa
                    gf = gf * (1.0 - pa) + pg * pa
                    bf = bf * (1.0 - pa) + pb * pa

            # ---- Layer 3: 缠绕山腰的蓬松暖粉白流云 (z=0.38) ----
            if r_pix <= r_cloud:
                cl_y0 = float(cloud_y_offset) if not use_zoom else 246.0
                cv = (y + eye_y * (0.38 if not use_zoom else 0.14)) - cl_y0
                if 0.0 <= cv < CLOUD_H - 1.0:
                    cu = (x + eye_x * (0.38 if not use_zoom else 0.14)) + cloud_u_px
                    cr_s, cg_s, cb_s, ca_s = _sample_plane_bilinear(cloud_rgb, cloud_alpha, CLOUD_W, CLOUD_H, cu, cv, wrap_x=True)
                    ca_eff = ca_s * cloud_alpha_mul
                    if ca_eff > 0.004:
                        if not use_zoom and r_pix > r_cloud - 18.0:
                            c_wall = _clamp((r_cloud - r_pix) / 18.0, 0.0, 1.0)
                            fade_w = c_wall * c_wall * (3.0 - 2.0 * c_wall)
                            ca_eff *= fade_w
                        rf = rf * (1.0 - ca_eff) + cr_s * ca_eff
                        gf = gf * (1.0 - ca_eff) + cg_s * ca_eff
                        bf = bf * (1.0 - ca_eff) + cb_s * ca_eff

            # ---- Layer 4: 极低矮球底暗蓝雪麓底座 (z=0.25) ----
            if fg_vis > 0.01 and r_pix <= r_inner_clip:
                fg_sx = fg_cx + dx + eye_x * 0.25
                fg_sy = (fg_cy_full + dy + eye_y * 0.25) - float(fg_y_offset)
                if 0.0 <= fg_sy < FG_H - 1.0:
                    fr, fg_c, fb, fa = _sample_plane_bilinear(fg_rgb, fg_alpha, FG_W, FG_H, fg_sx, fg_sy, wrap_x=False)
                    fa *= fg_vis
                    if fa > 0.004:
                        rf = rf * (1.0 - fa) + fr * fa
                        gf = gf * (1.0 - fa) + fg_c * fa
                        bf = bf * (1.0 - fa) + fb * fa

            # ---- Layer 5: 球面玻璃外唇边 (R in [173.0, 179.0]) + 顶弧新月微反光 ----
            if not use_zoom:
                # 顶弧极克制球面新月反光 (最高 ~11% 透明度)
                if 14 <= y <= 68 and abs(dx + 10.0) < 110.0:
                    gl_r = math.sqrt((dx + 10.0) ** 2 + (dy + 12.0) ** 2)
                    g_band = math.exp(-((gl_r - 154.0) / 8.5) ** 2)
                    g_arc = math.exp(-((dx + 14.0) / 56.0) ** 2)
                    ga = g_band * g_arc * 0.12
                    if ga > 0.004:
                        rf = _mix(rf, 215.0, ga)
                        gf = _mix(gf, 232.0, ga)
                        bf = _mix(bf, 255.0, ga)

                # 细腻玻璃厚壁折光唇边
                if 173.0 <= r_pix <= 177.5:
                    lt = 1.0 - abs(r_pix - 175.3) / 2.2
                    lt = max(0.0, lt) ** 1.3
                    top_l = max(0.0, 0.56 - 0.56 * uy) ** 1.25
                    la = lt * (0.14 + 0.56 * top_l)
                    rf = _mix(rf, 36.0 + 135.0 * top_l, la)
                    gf = _mix(gf, 52.0 + 145.0 * top_l, la)
                    bf = _mix(bf, 78.0 + 150.0 * top_l, la)

            # 最外缘 R in [177.5, 180.0] 抗锯齿沉入 #030508
            if r_pix > 177.2:
                et = _clamp((r_pix - 177.2) / 2.8, 0.0, 1.0)
                ef = 1.0 - et * et * (3.0 - 2.0 * et)
                rf = rf * ef + 3.0 * (1.0 - ef)
                gf = gf * ef + 5.0 * (1.0 - ef)
                bf = bf * ef + 8.0 * (1.0 - ef)

            out[row_off + x * 3] = 255 if rf > 255.0 else (0 if rf < 0.0 else int(rf + 0.5))
            out[row_off + x * 3 + 1] = 255 if gf > 255.0 else (0 if gf < 0.0 else int(gf + 0.5))
            out[row_off + x * 3 + 2] = 255 if bf > 255.0 else (0 if bf < 0.0 else int(bf + 0.5))

    # ---- 推镜山顶模式：适配午夜蓝高空的毛玻璃 Open-Meteo 气象卡片 ----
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
    src_v4_dir = os.path.join(assets_dir, "src_v4")

    parser = argparse.ArgumentParser(description="ESP-VoCat V4 (EVST v4) 球内微缩珠峰 视觉资产离线打包与预览工具")
    parser.add_argument("--src-dir", default=src_v4_dir, help="3 张 V4 原画目录")
    parser.add_argument("--out-bin", default=os.path.join(assets_dir, "everest_assets.bin"), help="输出 EVST v4 二进制文件路径")
    parser.add_argument("--out-preview", default=os.path.join(assets_dir, "v4_sphere_diorama_preview.png"), help="输出四宫格预览图路径")
    parser.add_argument("--copy-preview", default="", help="可选：同步复制四宫格预览图到指定路径")
    args = parser.parse_args()

    p_peak = os.path.join(args.src_dir, "v4_layer1_miniature_peak.jpg")
    p_clouds = os.path.join(args.src_dir, "v4_layer2_warm_clouds.jpg")
    p_ridge = os.path.join(args.src_dir, "v4_layer3_base_ridge.jpg")
    for p in (p_peak, p_clouds, p_ridge):
        if not os.path.isfile(p):
            print(f"错误：找不到源原画 {p}", file=sys.stderr)
            sys.exit(1)

    print(f"[1/6] 解码 3 张 V4 原画 (Pillow={HAS_PIL})...")
    ew, eh, pk_1024 = load_image_rgb(p_peak)
    cw, ch, cl_1024 = load_image_rgb(p_clouds)
    fw, fh, fg_1024 = load_image_rgb(p_ridge)
    print(f"      peak={ew}x{eh}, clouds={cw}x{ch}, base_ridge={fw}x{fh}")

    print("[2/6] 独立微缩孤峰 1024px 绿幕抠像 + 0 绿溢 + 720x720 RGB565-BE/Alpha8...")
    pk_rgb, pk_alpha, pk_stats = build_miniature_peak_v4(pk_1024, ew, eh, PEAK_W, PEAK_H)
    peak_be = encode_rgb565_be(
        pk_rgb, PEAK_W, PEAK_H, dither_strength=0.75, alpha_mask=pk_alpha, enforce_no_green_spill=True
    )
    peak_x = pk_stats["peak_x"]
    peak_y = pk_stats["peak_y"]
    peak_sky_row = pk_stats["peak_sky_row"]
    print(
        f"      peak=({peak_x}, {peak_y}) [{peak_x/PEAK_W*100:.1f}%, {peak_y/PEAK_H*100:.1f}%], "
        f"sky_row={peak_sky_row}, 宽度占比={pk_stats['width_ratio']*100:.1f}%, "
        f"有效像素={pk_stats['solid_pixels']}, 浮点绿溢={pk_stats['spill_pixels']}"
    )

    print("[3/6] 极低矮球底暗蓝雪麓底座 1024px 绿幕抠像 + 0 绿溢 + 冷暗深蓝调 (460x160)...")
    fg_rgb, fg_alpha, fg_stats = build_base_ridge_v4(fg_1024, fw, fh, FG_FULL_SZ, FG_Y_OFFSET, FG_H)
    fg_be = encode_rgb565_be(
        fg_rgb, FG_W, FG_H, dither_strength=0.60, alpha_mask=fg_alpha, enforce_no_green_spill=True
    )
    print(
        f"      fg={FG_W}x{FG_H}, fg_y_offset={FG_Y_OFFSET} "
        f"(原始顶行={fg_stats['raw_top_non_zero_y']}, 对齐后顶行={fg_stats['top_non_zero_y']}, 自动下压={fg_stats['aligned']}), "
        f"有效像素={fg_stats['solid_pixels']}, 浮点绿溢={fg_stats['spill_pixels']}"
    )

    print("[4/6] 暖粉白蓬松软云 160px 余弦横向无缝拼接 + 去黑底反乘 (512x220)...")
    cloud_rgb, cloud_alpha, seam_diff, cl_crop = build_warm_clouds_v4(cl_1024, cw, ch, CLOUD_W, CLOUD_H, blend_w=160)
    cloud_be = encode_rgb565_be(cloud_rgb, CLOUD_W, CLOUD_H, dither_strength=0.70, alpha_mask=cloud_alpha)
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

    print("[6/6] 基于打包后 EVST v4 数据渲染 1:1 360x360 球内微缩珠峰四宫格预览图...")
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
        roll_deg=-15.0, pitch_deg=0.0, cloud_u_px=25.0, zoom_t=0.0, show_hud=False,
    )
    p2 = render_v4_sphere_viewport(
        pk_480_q, pk_480_a, pk_720_q, pk_alpha, peak_x, peak_y,
        cl_q_rgb, cloud_alpha, CLOUD_Y_OFFSET, fg_q_rgb, fg_alpha, FG_Y_OFFSET,
        roll_deg=+15.0, pitch_deg=0.0, cloud_u_px=-165.0, zoom_t=0.0, show_hud=False,
    )
    p3 = render_v4_sphere_viewport(
        pk_480_q, pk_480_a, pk_720_q, pk_alpha, peak_x, peak_y,
        cl_q_rgb, cloud_alpha, CLOUD_Y_OFFSET, fg_q_rgb, fg_alpha, FG_Y_OFFSET,
        roll_deg=-12.0, pitch_deg=+12.0, cloud_u_px=-65.0, zoom_t=0.0, show_hud=False,
    )
    p4 = render_v4_sphere_viewport(
        pk_480_q, pk_480_a, pk_720_q, pk_alpha, peak_x, peak_y,
        cl_q_rgb, cloud_alpha, CLOUD_Y_OFFSET, fg_q_rgb, fg_alpha, FG_Y_OFFSET,
        roll_deg=0.0, pitch_deg=0.0, cloud_u_px=65.0, zoom_t=1.0, show_hud=True,
    )

    panels = [
        ("1. LEFT TILT (-15°) · CLOUD T=0", p1),
        ("2. RIGHT TILT (+15°) · CLOUD T=3S", p2),
        ("3. UP-LEFT TILT (-12°, +12°)", p3),
        ("4. ZOOM SUMMIT · OPEN-METEO HUD", p4),
    ]
    footer = (
        f"EVST V4 SPHERE | PEAK=({peak_x},{peak_y}) FG_Y={FG_Y_OFFSET} CL_Y={CLOUD_Y_OFFSET} "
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
