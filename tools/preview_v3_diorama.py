#!/usr/bin/env python3
"""
ESP-VoCat V1.0 (360x360 圆形 IPS) V3 满圆屏「暗黑镜头深筒 + 三层实拍远近构造 + 动态流云」像素级实机预览工具

工艺特性：
1. 输入自动适配：优先使用 Pillow/numpy，若本机未安装则自动通过 Windows .NET System.Drawing
   无损解码 assets/src_v3/*.jpg，并由内置纯标准库引擎完成全部专业图像处理与 PNG 输出。
2. 绿幕精准抠像 + 0 绿溢（v3_layer3_foreground_ridge）：
   - 在 1024x1024 原始全分辨率执行专业色差抠像（Color-Difference Keying）+ 严格绿溢抑制
     （Despill: G <= max(R, B) + 半透明边冷蓝暗调修复）+ 边缘 JPEG 振铃安全收缩；
   - 采用 Premultiplied Alpha 区域滤波高质量下采样至工作分辨率，100% 杜绝绿毛边与黑边；
   - 施加克制的破晓山谷冷暗氛围融合，与远处炽热金顶主峰拉开强烈电影级大气纵深。
3. 真实实拍流云无缝化（v3_layer2_clouds）：
   - 提取有效云带，执行 160px 超宽余弦交叉羽化拼接为 100% 横向无缝循环的 512x220 实拍云带；
   - 亮度提取丝滑 Alpha + 去黑底反乘（Unpremultiply），叠加在深海蓝天与雪山上晶莹透亮不发灰。
4. 满圆屏「暗黑镜头深筒（Lens Barrel Baffle）」光学合成：
   - 最外缘 R_outer=180 平滑融入 #030508 接近纯黑，严禁发白亮银圈；
   - 3 道低调高级的偏心消光阶梯暗环（#04060A -> #121721 -> 顶微光 #252E3E，4x4 Bayer 抖动 0 色带）；
   - 严格 6 层物理 Z 深度离轴视差（±16° 满行程 eye=±28px）：
     底口深蓝天(z=1.00, R=148) -> 远景哈苏珠峰(z=0.78, 裁于 R=160) -> 第2阶消光暗环(z=0.66, R=160)
     -> 中景实拍流云(z=0.50, 水平滚动 + 裁于 R=170) -> 第1阶消光暗环(z=0.34, R=170)
     -> 近景昆布冰川 V 型峡谷(z=0.24, 最外缘平滑暗角融入 #030508)。
5. 输出 1:1 真实 360x360 分辨率四宫格验收图 assets/v3_lens_diorama_preview.png（严禁触碰 everest_assets.bin）。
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

# 可选 Pillow 支持（未安装时自动走内置零依赖引擎）
try:
    from PIL import Image as _PILImage  # type: ignore
    HAS_PIL = True
except ImportError:
    HAS_PIL = False

# 4x4 Bayer 有序抖动矩阵（保证暗黑镜头消光筒壁 0 色带 0 格栅）
BAYER_4X4 = (
    (0 / 16.0 - 0.5, 8 / 16.0 - 0.5, 2 / 16.0 - 0.5, 10 / 16.0 - 0.5),
    (12 / 16.0 - 0.5, 4 / 16.0 - 0.5, 14 / 16.0 - 0.5, 6 / 16.0 - 0.5),
    (3 / 16.0 - 0.5, 11 / 16.0 - 0.5, 1 / 16.0 - 0.5, 9 / 16.0 - 0.5),
    (15 / 16.0 - 0.5, 7 / 16.0 - 0.5, 13 / 16.0 - 0.5, 5 / 16.0 - 0.5),
)

# 紧凑 5x7 点阵字体（支持大写字母、数字、度符号 ° 与常用标点）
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


# ==================== 零依赖原生 PNG 写入与无损 JPG 解码 ====================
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
    """极速读取 24-bit 无压缩 BMP，返回 (w, h, RGB bytearray，顶行优先)。"""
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
        # BGR -> RGB
        out[d_off:d_off + w * 3:3] = row[2::3]
        out[d_off + 1:d_off + w * 3:3] = row[1::3]
        out[d_off + 2:d_off + w * 3:3] = row[0::3]
    return w, h, out


def load_image_rgb(filepath: str) -> tuple[int, int, bytearray]:
    """无损加载任意 JPG/PNG 为 (w, h, RGB bytearray)。"""
    if HAS_PIL:
        im = _PILImage.open(filepath).convert("RGB")
        return im.width, im.height, bytearray(im.tobytes())

    # 无 Pillow 时，在 Windows 上调用 .NET System.Drawing 无损解码至 24-bit BMP（仅 ~0.2s）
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
    """高质量面积盒滤波重采样（消除高频锯齿与摩尔纹，媲美 Lanczos 下采样清晰度）。"""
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
        # 预计算当前行垂直权重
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
    """
    Premultiplied Alpha 面积盒滤波重采样：
    严格按 (R*A, G*A, B*A, A) 积分后再反除 Alpha，100% 杜绝透明绿幕背景向山脊边缘渗色！
    """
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
                # 再次强制 0 绿溢铁律：G <= max(R, B)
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


# ==================== 1. 远景哈苏珠峰分析（峰尖定位 + 真实高空色提取） ====================
def analyze_everest_peak(rgb: bytearray, w: int, h: int) -> tuple[int, int, list]:
    """
    在哈苏珠峰原画中实测主峰尖坐标 (peak_x, peak_y)，并计算每列的精确天际线 sky_y[x]
    （用于区分高空纯净天空与山体实体，使高空露出全部 3 道镜头消光暗环而山脚自然扎根 R2=160 无黑缝）。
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

    # 计算每列精确天际线 sky_y[x]（自顶向下最先偏离纯净深海蓝天空的山脊行）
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

    # 在中央区间 [35%..65%] 找最顶端主峰尖坐标
    x_lo, x_hi = int(w * 0.35), int(w * 0.65)
    min_y = min(sky_y[x_lo:x_hi])
    peak_xs = [x for x in range(x_lo, x_hi) if sky_y[x] <= min_y + 1]
    peak_x = int(round(sum(peak_xs) / max(1, len(peak_xs))))
    peak_y = min_y
    return peak_x, peak_y, sky_y


# ==================== 2. 绿幕精准抠像 + 0 绿溢 + 冷暗近景融合（层 3） ====================
def key_and_grade_foreground_ridge(src_rgb: bytearray, sw: int, sh: int, dst_w: int, dst_h: int) -> bytearray:
    """
    在 1024x1024 全分辨率对纯绿幕实拍昆布冰川 V 型峡谷执行专业色差抠像与去绿溢：
    1. Color-Difference Keying: 以 g_ex = g - max(r, b) 精确分离纯绿幕与冰川岩石；
    2. 3x3 边缘安全微收缩消除 JPEG 4:2:0 1px 绿振铃；
    3. 严格 Despill (G <= max(R, B)) + 边缘微混冷蓝暗调，100% 0 绿毛边；
    4. 克制的电影级冷蓝暗调融合 + 底部自然沉入近黑暗影；
    5. Premultiplied Alpha 面积滤波高质量下采样至 (dst_w, dst_h)。
    """
    n_pix = sw * sh
    alpha_raw = bytearray(n_pix)
    rgba = bytearray(n_pix * 4)

    # Pass 1: 全分辨率色差抠像（逐像素高速整数计算）
    for i in range(n_pix):
        i3 = i * 3
        r = src_rgb[i3]
        g = src_rgb[i3 + 1]
        b = src_rgb[i3 + 2]
        rb_max = r if r >= b else b
        g_ex = g - rb_max

        # 纯绿幕或明显绿偏像素：色差 > 52 彻底透明，< 14 彻底实心，14..52 软过渡
        if g_ex >= 52:
            alpha_raw[i] = 0
        elif g_ex <= 14:
            alpha_raw[i] = 255
        else:
            t = (52 - g_ex) / 38.0
            a = int((t * t * (3.0 - 2.0 * t)) * 255.0 + 0.5)
            alpha_raw[i] = a

    # Pass 2: 1px 边缘安全收缩（消除 1024px JPEG 8x8 绿幕块振铃，缩到 360px 仅 ~0.35px 极度干净！）
    alpha_clean = bytearray(alpha_raw)
    for y in range(1, sh - 1):
        row = y * sw
        for x in range(1, sw - 1):
            a_c = alpha_raw[row + x]
            if a_c == 0:
                continue
            # 检查 8 邻域最小值，仅在紧贴透明绿幕的边界处收缩 1px 并柔和抗锯齿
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
                    # 温和收缩去毛边
                    a_new = int(a_c * 0.35 + a_min * 0.65)
                    alpha_clean[row + x] = 0 if a_new < 20 else a_new

    # Pass 3: 严格 Despill (G <= max(R, B)) + 边缘冷蓝暗调去边 + 克制电影级近景压暗融合
    for y in range(sh):
        vy = y / float(sh)
        # 底部 16% 自然沉入深暗冷影，无缝融入最外层暗黑镜筒
        bot_shade = 1.0 - 0.68 * _smoothstep(0.84, 1.00, vy)
        # 近景整体压低明度至 ~0.70 并带克制破晓冷蓝调（衬托远方炽金珠峰！）
        r_gain = 0.62 * bot_shade
        g_gain = 0.68 * bot_shade
        b_gain = 0.79 * bot_shade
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

            # 1) 绝对绿溢抑制：G <= max(R, B)，并对强溢绿像素把 G 拉向 R/B 均值彻底去灰绿感
            rb_max = r if r >= b else b
            spill = g - rb_max
            if spill > 0:
                g = rb_max
                if spill > 6:
                    rb_avg = (r + b) >> 1
                    g = int(g * 0.45 + rb_avg * 0.55)

            # 2) 半透明山脊边界像素做轻微冷暗蓝压边（根除亮白/淡绿硬边！）
            if a < 245:
                edge_t = a / 245.0
                r = int(r * edge_t + 12.0 * (1.0 - edge_t))
                g = int(g * edge_t + 20.0 * (1.0 - edge_t))
                b = int(b * edge_t + 34.0 * (1.0 - edge_t))

            # 3) 克制近景破晓冷影调色（高反差保留冰川纹理锐度，不发灰！）
            rf = r * r_gain
            gf = g * g_gain
            bf = b * b_gain
            # 轻度微提暗部立体反差，令碎石与蓝冰裂隙更凌厉
            rf = 255.0 if rf > 255.0 else (0.0 if rf < 0.0 else rf)
            gf = 255.0 if gf > 255.0 else (0.0 if gf < 0.0 else gf)
            bf = 255.0 if bf > 255.0 else (0.0 if bf < 0.0 else bf)
            # 最终二次校验严格 G <= max(R, B)
            gl = rf if rf >= bf else bf
            if gf > gl:
                gf = gl

            i4 = idx * 4
            rgba[i4] = int(rf + 0.5)
            rgba[i4 + 1] = int(gf + 0.5)
            rgba[i4 + 2] = int(bf + 0.5)
            rgba[i4 + 3] = a

    # Pass 4: Premultiplied Alpha 面积滤波高质量下采样（杜绝任何边缘渗绿！）
    return resize_rgba_premul_area(rgba, sw, sh, dst_w, dst_h)


# ==================== 3. 纯黑底实拍流云无缝化 + 去黑底反乘（层 2） ====================
def build_seamless_real_clouds(
    src_rgb: bytearray,
    sw: int,
    sh: int,
    out_w: int = 512,
    out_h: int = 220,
    blend_w: int = 160,
) -> bytearray:
    """
    将纯黑底实拍积云原画预处理为 100% 横向无缝循环的 RGBA 流云带 (512x220)：
    1. 裁剪有效云带 (y ∈ [26%..90%]) 并高质量面积缩放到 (out_w + blend_w) x out_h；
    2. 超宽余弦交叉羽化（blend_w=160px）拼接为严格 100% 横向周期无缝云带；
    3. 亮度提取丝滑 Alpha + 去黑底反乘 (Unpremultiply)，确保薄纱云边透亮不发灰发黑！
    """
    y0 = int(sh * 0.25)
    y1 = int(sh * 0.91)
    ch_crop = y1 - y0
    cropped = src_rgb[y0 * sw * 3:y1 * sw * 3]

    # 先面积缩放到 (out_w + blend_w, out_h) 保留自然云团宽高比
    ext_w = out_w + blend_w
    scaled = resize_rgb_area(cropped, sw, ch_crop, ext_w, out_h)

    # 超宽余弦交叉羽化拼接为横向 100% 无缝云带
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

    # 亮度提取丝滑 Alpha + 去黑底反乘（Unpremultiply），杜绝黑边发灰！
    out_rgba = bytearray(out_w * out_h * 4)
    for y in range(out_h):
        vy = y / float(out_h)
        # 上下最边缘 12px 柔和淡出归 0，确保无水平边界线
        v_fade = _smoothstep(0.0, 0.08, vy) * _smoothstep(1.0, 0.90, vy)
        row3 = y * out_w * 3
        row4 = y * out_w * 4
        for x in range(out_w):
            i3 = row3 + x * 3
            r = seamless_rgb[i3] / 255.0
            g = seamless_rgb[i3 + 1] / 255.0
            b = seamless_rgb[i3 + 2] / 255.0

            c_max = max(r, g, b)
            if c_max <= 0.024 or v_fade <= 0.001:
                continue

            # 丝滑物理散射 Alpha：保留细微薄纱边缘的同时让浓密云芯饱满厚实
            a_raw = _smoothstep(0.024, 0.86, c_max ** 0.84)
            alpha = _clamp(a_raw * 0.92 * v_fade, 0.0, 0.93)
            if alpha < 0.006:
                continue

            # 去黑底反乘 (Unpremultiply)：在极低 alpha 处用安全底阀防止放大 JPEG 暗噪
            denom = max(alpha, 0.16)
            ur = _clamp(r / denom, 0.0, 1.0)
            ug = _clamp(g / denom, 0.0, 1.0)
            ub = _clamp(b / denom, 0.0, 1.0)

            # 薄纱云边向柔和冷白/微暖曙光色柔滑过渡，叠在深蓝天上极其纯净通透绝不发灰！
            thin_t = _smoothstep(0.32, 0.04, alpha)
            ur = _mix(ur, 0.86, thin_t * 0.55)
            ug = _mix(ug, 0.89, thin_t * 0.55)
            ub = _mix(ub, 0.95, thin_t * 0.55)

            # 顶部向阳云冠轻轻注入一缕极自然的破晓暖金光晕（呼应哈苏珠峰日照金山！）
            top_warm = _smoothstep(0.55, 0.12, vy) * _smoothstep(0.42, 0.85, c_max) * 0.14
            ur = _clamp(ur + top_warm * 0.25, 0.0, 1.0)
            ug = _clamp(ug + top_warm * 0.08, 0.0, 1.0)
            ub = _clamp(ub - top_warm * 0.06, 0.0, 1.0)

            i4 = row4 + x * 4
            out_rgba[i4] = int(ur * 255.0 + 0.5)
            out_rgba[i4 + 1] = int(ug * 255.0 + 0.5)
            out_rgba[i4 + 2] = int(ub * 255.0 + 0.5)
            out_rgba[i4 + 3] = int(alpha * 255.0 + 0.5)

    return out_rgba


# ==================== 4. 满圆屏「暗黑镜头深筒」光学合成渲染器 ====================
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


def _sample_rgba_bilinear(img: bytearray, w: int, h: int, fx: float, fy: float, wrap_x: bool = False) -> tuple[float, float, float, float]:
    if wrap_x:
        fx = fx % w
    else:
        if fx < 0.0 or fx > w - 1.0 or fy < 0.0 or fy > h - 1.0:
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
    r0 = y0 * w * 4
    r1 = y1 * w * 4
    i00 = r0 + x0 * 4
    i10 = r0 + x1 * 4
    i01 = r1 + x0 * 4
    i11 = r1 + x1 * 4
    w00 = wx0 * wy0
    w10 = wx * wy0
    w01 = wx0 * wy
    w11 = wx * wy
    a00 = img[i00 + 3] * w00
    a10 = img[i10 + 3] * w10
    a01 = img[i01 + 3] * w01
    a11 = img[i11 + 3] * w11
    a_sum = a00 + a10 + a01 + a11
    if a_sum <= 1e-3:
        return 0.0, 0.0, 0.0, 0.0
    inv_a = 1.0 / a_sum
    return (
        (img[i00] * a00 + img[i10] * a10 + img[i01] * a01 + img[i11] * a11) * inv_a,
        (img[i00 + 1] * a00 + img[i10 + 1] * a10 + img[i01 + 1] * a01 + img[i11 + 1] * a11) * inv_a,
        (img[i00 + 2] * a00 + img[i10 + 2] * a10 + img[i01 + 2] * a01 + img[i11 + 2] * a11) * inv_a,
        a_sum / 255.0,
    )


def _solve_ring_t(dx: float, dy: float, r_a: float, cx_a: float, cy_a: float, r_b: float, cx_b: float, cy_b: float) -> float:
    """
    计算位于两个偏心同轴阶梯圆 (A -> B) 之间的镜筒消光壁透视深度 t ∈ [0, 1]。
    A 为较靠前圆（t=0），B 为较靠后圆（t=1）。
    """
    # P(t) 圆心 = (cx_a + t*dcx, cy_a + t*dcy), 半径 = r_a + t*dr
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


def _shade_baffle_wall(
    ux: float,
    uy: float,
    t: float,
    base_dark: float,
    top_peak: float,
    dith: float,
) -> tuple[float, float, float]:
    """
    相机大光圈镜头内部消光暗环（Lens Barrel Baffle）着色：
    - 严格压在纯黑 #04060A -> 哑光炭黑 #121721 -> 顶光极克制暗枪灰 #252E3E
    - 绝不发白发灰，配 4x4 Bayer 抖动 0 色带！
    """
    # 顶光微弱定向枪灰（顶部 uy=-1 极克制微亮，底部 uy=+1 沉入纯黑）
    top_light = max(0.0, 0.50 - 0.50 * uy) ** 1.45
    # 镜头金属筒壁两侧极细微的哑光切向拉丝感
    side_micro = math.exp(-((abs(ux) - 0.78) / 0.28) ** 2) * 0.14
    # 纵深衰减：前端微显哑光炭黑，向每道阶梯深根处快速跌入深邃黑影 AO
    depth_atten = (1.0 - 0.58 * (t ** 1.15)) * (1.0 - 0.45 * _smoothstep(0.76, 1.0, t))
    # 阶梯口外缘极其克制低调的 1.5px 消光倒角微脊（顶微枪灰、底沉黑）
    lip = math.exp(-((t - 0.055) / 0.055) ** 2) * (0.28 + 0.72 * top_light)
    lum = (base_dark + top_peak * (top_light * 0.85 + side_micro) + 12.0 * lip) * depth_atten
    lum = _clamp(lum, 3.0, 46.0)
    return (
        _clamp(lum * 0.82 + dith, 2.0, 48.0),
        _clamp(lum * 0.94 + dith, 3.0, 54.0),
        _clamp(lum * 1.16 + dith, 5.0, 68.0),
    )


def render_v3_lens_viewport(
    everest_pan: bytearray,
    everest_pan_sz: int,
    everest_pan_sky_y: list,
    everest_zoom: bytearray,
    everest_zoom_sz: int,
    peak_x_zoom: int,
    peak_y_zoom: int,
    clouds_rgba: bytearray,
    cloud_w: int,
    cloud_h: int,
    fg_rgba: bytearray,
    fg_sz: int,
    roll_deg: float,
    pitch_deg: float,
    cloud_u_px: float = 0.0,
    zoom_t: float = 0.0,
    show_hud: bool = False,
) -> bytearray:
    """
    渲染 1:1 真实 360x360 分辨率的 V3 满圆屏「暗黑镜头深筒 + 三层实拍」单帧。
    """
    W = H = 360
    out = bytearray(W * H * 3)
    cx = cy = 179.5
    r_outer = 180.0
    r_outer2 = r_outer * r_outer

    zt = zoom_t * zoom_t * (3.0 - 2.0 * zoom_t)

    # 满行程 ±16° -> 最大偏心 eye = ±28 px
    roll_n = _clamp(roll_deg / 16.0, -1.0, 1.0)
    pitch_n = _clamp(pitch_deg / 16.0, -1.0, 1.0)
    max_eye = 28.0 * (1.0 - 0.82 * zt)
    eye_x = roll_n * max_eye
    eye_y = pitch_n * max_eye

    # 3 道偏心消光阶梯暗环（推镜时平滑向外扩张退隐，模拟穿筒直飞山顶！）
    # 表口 R_outer=180 (z=0.00), 第1阶 R1=170 (z=0.34), 第2阶 R2=160 (z=0.66), 底口 R0=148 (z=1.00)
    r1 = 170.0 + 26.0 * zt
    r2 = 160.0 + 36.0 * zt
    r0 = 148.0 + 48.0 * zt
    r1_sq = r1 * r1
    r2_sq = r2 * r2
    r0_sq = r0 * r0

    c1x, c1y = -0.34 * eye_x, -0.34 * eye_y
    c2x, c2y = -0.66 * eye_x, -0.66 * eye_y
    c0x, c0y = -1.00 * eye_x, -1.00 * eye_y

    # 远景珠峰中心（全景在 460x460 上居中偏上让金顶处于极佳构图；推镜切 720x720 1:1 直抵主峰顶！）
    use_zoom = zt > 0.5
    if use_zoom:
        ev_img = everest_zoom
        ev_sz = everest_zoom_sz
        # 推镜焦点在主峰尖正上方 ~38px，使珠峰金顶居中偏下完美托起顶部深蓝高空 HUD
        ev_cx = _clamp(float(peak_x_zoom), 182.0, ev_sz - 183.0)
        ev_cy = _clamp(float(peak_y_zoom) - 38.0, 182.0, ev_sz - 183.0)
        ev_eye_mul = 0.28
    else:
        ev_img = everest_pan
        ev_sz = everest_pan_sz
        ev_cx = ev_sz * 0.50
        ev_cy = ev_sz * 0.465  # 微微抬高让哈苏珠峰日照主峰巍峨居于 V 谷中央上方，顶部仍留足深蓝空！
        ev_eye_mul = 0.78

    # 中景实拍流云透明度（推镜时柔和减弱仅留山腰薄纱）
    cloud_alpha_mul = 0.94 if not use_zoom else 0.34
    # 近景昆布冰川 V 型峡谷（推镜时平滑向下/向外退场让出全高清珠峰特写）
    fg_vis = 1.0 - _smoothstep(0.0, 0.75, zt)
    fg_cx = fg_sz * 0.50
    fg_cy = fg_sz * 0.505

    for y in range(H):
        dy = y - cy
        dy2 = dy * dy
        brow = BAYER_4X4[y & 3]
        row_off = y * W * 3
        for x in range(W):
            dx = x - cx
            d2 = dx * dx + dy2
            if d2 > r_outer2:
                # 圆形屏幕物理外黑框
                out[row_off + x * 3] = 3
                out[row_off + x * 3 + 1] = 5
                out[row_off + x * 3 + 2] = 8
                continue

            r_pix = math.sqrt(d2)
            inv_rp = 1.0 / max(1.0, r_pix)
            ux, uy = dx * inv_rp, dy * inv_rp
            dith = brow[x & 3] * 1.15

            # 计算像素相对三道偏心圆环的位置
            d0x, d0y = dx - c0x, dy - c0y
            d2x, d2y = dx - c2x, dy - c2y
            d1x, d1y = dx - c1x, dy - c1y
            in_r0 = (d0x * d0x + d0y * d0y) <= r0_sq
            in_r2 = (d2x * d2x + d2y * d2y) <= r2_sq
            in_r1 = (d1x * d1x + d1y * d1y) <= r1_sq

            # ---- Layer A (z=0.78 ~ 1.00): 远景哈苏珠峰 + 最深处第3阶底口暗环 ----
            if in_r2:
                ev_sx = ev_cx + dx + eye_x * ev_eye_mul
                ev_sy = ev_cy + dy + eye_y * ev_eye_mul
                rf, gf, bf = _sample_rgb_bilinear(ev_img, ev_sz, ev_sz, ev_sx, ev_sy)

                # 区分该采样点属于「远空 (z=1.00，受 R0=148 底口暗壁约束)」还是「珠峰山体 (z=0.78，直抵 R2=160 筒腔)」！
                # 这样高空完整展现 3 道偏心消光阶梯暗环，而仰倾时山脚与 V 型谷底绝不露出任何弧形黑缝！
                dist2 = math.sqrt(d2x * d2x + d2y * d2y)
                if not use_zoom:
                    sx_i = int(_clamp(ev_sx, 0.0, ev_sz - 1.0))
                    mtn_blend = _smoothstep(everest_pan_sky_y[sx_i] - 1.5, everest_pan_sky_y[sx_i] + 3.5, ev_sy)
                    if not in_r0:
                        t_deep = _solve_ring_t(dx, dy, r2, c2x, c2y, r0, c0x, c0y)
                        wr, wg, wb = _shade_baffle_wall(ux, uy, t_deep, base_dark=4.5, top_peak=14.0, dith=dith)
                        # 天空区域完全显示第 3 阶深邃消光壁，山体实体位于 z=0.78 自然遮挡后方深底壁！
                        sky_wall_a = 1.0 - mtn_blend
                        rf = _mix(rf, wr, sky_wall_a)
                        gf = _mix(gf, wg, sky_wall_a)
                        bf = _mix(bf, wb, sky_wall_a)
                    else:
                        # 底口内缘 11px 极柔和深影 AO 过渡进纯净深海蓝背景天（仅作用于天空，山体保持通透立体）
                        dist0 = math.sqrt(d0x * d0x + d0y * d0y)
                        if dist0 > r0 - 11.0:
                            ao_t = _clamp((dist0 - (r0 - 11.0)) / 11.0, 0.0, 1.0)
                            ao_m = 1.0 - 0.54 * (ao_t * ao_t) * (1.0 - 0.72 * mtn_blend)
                            rf *= ao_m
                            gf *= ao_m
                            bf *= ao_m

                    # 第 2 阶筒壁边缘 8px 柔和嵌入式接触阴影
                    if dist2 > r2 - 8.0:
                        ao2 = 1.0 - 0.44 * ((dist2 - (r2 - 8.0)) / 8.0) ** 2
                        rf *= ao2
                        gf *= ao2
                        bf *= ao2
            elif in_r1:
                # ---- Layer B (z=0.34..0.66): 第 2 阶消光暗环（R2=160 -> R1=170）----
                t2 = _solve_ring_t(dx, dy, r1, c1x, c1y, r2, c2x, c2y)
                rf, gf, bf = _shade_baffle_wall(ux, uy, t2, base_dark=6.0, top_peak=24.0, dith=dith)
            else:
                # ---- Layer C (z=0.00..0.34): 第 1 阶消光暗环（R1=170 -> R_outer=180）----
                t1 = _solve_ring_t(dx, dy, r_outer, 0.0, 0.0, r1, c1x, c1y)
                rf, gf, bf = _shade_baffle_wall(ux, uy, t1, base_dark=4.0, top_peak=28.0, dith=dith)

            # ---- 第 2 阶 & 第 1 阶极其细腻低调的 1.5px 消光金属阶梯脊线（顶微暗枪灰/底沉纯黑！）----
            if not use_zoom:
                dist2 = math.sqrt(d2x * d2x + d2y * d2y)
                dist1 = math.sqrt(d1x * d1x + d1y * d1y)
                top_f = max(0.0, 0.50 - 0.50 * uy) ** 1.35
                # 第 2 阶脊线 (r ≈ r2, z=0.66)
                if abs(dist2 - r2) < 1.8:
                    ridge2 = math.exp(-((dist2 - r2) / 0.78) ** 2) * (0.20 + 0.80 * top_f)
                    rr2 = 10.0 + 28.0 * top_f
                    rg2 = 13.0 + 34.0 * top_f
                    rb2 = 18.0 + 44.0 * top_f
                    a_r2 = ridge2 * 0.62
                    rf = _mix(rf, rr2, a_r2)
                    gf = _mix(gf, rg2, a_r2)
                    bf = _mix(bf, rb2, a_r2)
                # 第 1 阶脊线 (r ≈ r1, z=0.34)
                if abs(dist1 - r1) < 1.8:
                    ridge1 = math.exp(-((dist1 - r1) / 0.78) ** 2) * (0.22 + 0.78 * top_f)
                    rr1 = 12.0 + 34.0 * top_f
                    rg1 = 15.0 + 40.0 * top_f
                    rb1 = 21.0 + 50.0 * top_f
                    a_r1 = ridge1 * 0.68
                    rf = _mix(rf, rr1, a_r1)
                    gf = _mix(gf, rg1, a_r1)
                    bf = _mix(bf, rb1, a_r1)

            # ---- Layer D (z=0.50): 中景真实实拍流云（飘过珠峰山腰，裁剪在 R1=170 筒壁内！）----
            if in_r1:
                cl_y0 = 154.0 if not use_zoom else 252.0
                cl_h_scr = 158.0 if not use_zoom else 128.0
                cy_rel = (y + eye_y * (0.50 if not use_zoom else 0.18) - cl_y0) / cl_h_scr
                if 0.0 <= cy_rel < 1.0:
                    cu = (x + eye_x * (0.50 if not use_zoom else 0.18)) * (cloud_w / 460.0) + cloud_u_px
                    cv = cy_rel * (cloud_h - 1.0)
                    cr, cg, cb, ca = _sample_rgba_bilinear(clouds_rgba, cloud_w, cloud_h, cu, cv, wrap_x=True)
                    ca *= cloud_alpha_mul
                    if ca > 0.004:
                        # 靠近 R1=170 镜筒壁 16px 处平滑衰减融入深筒内壁阴影（避免云团生硬截断！）
                        dist1 = math.sqrt(d1x * d1x + d1y * d1y)
                        if not use_zoom and dist1 > r1 - 16.0:
                            c_wall = _clamp((r1 - dist1) / 16.0, 0.0, 1.0)
                            shade_c = 0.28 + 0.72 * c_wall
                            cr *= shade_c
                            cg *= shade_c
                            cb *= shade_c
                            ca *= _smoothstep(0.0, 0.55, c_wall)
                        rf = rf * (1.0 - ca) + cr * ca
                        gf = gf * (1.0 - ca) + cg * ca
                        bf = bf * (1.0 - ca) + cb * ca

            # ---- Layer E (z=0.24): 近景昆布冰川 V 型峡谷（挡在所有消光暗环、流云与珠峰前面！）----
            if fg_vis > 0.01:
                # 近景位移最小 (-0.24 * eye)，相对后方珠峰 (-0.78 * eye) 与流云 (-0.50 * eye) 产生震撼大幅错位！
                fg_sx = fg_cx + dx + eye_x * 0.24
                fg_sy = fg_cy + dy + eye_y * 0.24
                fr, fg_c, fb, fa = _sample_rgba_bilinear(fg_rgba, fg_sz, fg_sz, fg_sx, fg_sy, wrap_x=False)
                fa *= fg_vis
                if fa > 0.004:
                    rf = rf * (1.0 - fa) + fr * fa
                    gf = gf * (1.0 - fa) + fg_c * fa
                    bf = bf * (1.0 - fa) + fb * fa

            # ---- 最外缘暗黑表口平滑收边融合进 #030508（严禁任何发白亮银圈！边缘无缝融入物理黑框！）----
            if r_pix > r_outer - 16.0:
                t_edge = _clamp((r_pix - (r_outer - 16.0)) / 16.0, 0.0, 1.0)
                # 柔顺高次暗角，最外缘 r=180 严格落到 #030508 (3, 5, 8)
                e_fade = 1.0 - (t_edge * t_edge * (0.35 + 0.65 * t_edge))
                rf = rf * e_fade + 3.0 * (1.0 - e_fade)
                gf = gf * e_fade + 5.0 * (1.0 - e_fade)
                bf = bf * e_fade + 8.0 * (1.0 - e_fade)

            out[row_off + x * 3] = 255 if rf > 255.0 else (0 if rf < 0.0 else int(rf + 0.5))
            out[row_off + x * 3 + 1] = 255 if gf > 255.0 else (0 if gf < 0.0 else int(gf + 0.5))
            out[row_off + x * 3 + 2] = 255 if bf > 255.0 else (0 if bf < 0.0 else int(bf + 0.5))

    # ---- 推镜山顶模式：纯净深海蓝高空叠加极简高级毛玻璃 Open-Meteo 气象卡片（完整统一圆角玻璃细描边） ----
    if show_hud:
        for y in range(44, 179):
            for x in range(62, 299):
                dx = x - 180.0
                dy = y - 180.0
                if dx * dx + dy * dy > 168.0 * 168.0:
                    continue
                # 精确圆角矩形有符号距离场 SDF（保证直边与圆角全周 1px 玻璃高光描边完美连续！）
                qx = abs(x - 180.0) - 96.0
                qy = abs(y - 111.0) - 45.0
                sdf = math.sqrt(max(0.0, qx) ** 2 + max(0.0, qy) ** 2) + min(max(qx, qy), 0.0) - 22.0
                if sdf > 0.0:
                    continue
                idx = (y * W + x) * 3
                if sdf > -1.2:
                    # 顶部偏亮、底部偏柔的 1px VisionOS 毛玻璃冷蓝细描边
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
        # LIVE 绿点 + 文本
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


def render_v3_quad_preview(
    panels: list[tuple[str, bytearray]],
    out_path: str,
    footer: str,
):
    """拼装 1:1 真实 360x360 分辨率四宫格验收图。"""
    pad = 16
    hdr = 24
    cell_w = 360
    cell_h = 360 + hdr
    W = pad * 3 + cell_w * 2
    H = pad * 3 + cell_h * 2 + 22
    canvas = bytearray(W * H * 3)
    # 接近纯黑的暗色专业展板底 (#030508)，真实呈现屏幕黑边融合效果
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
    src_v3_dir = os.path.join(repo_root, "assets", "src_v3")
    assets_dir = os.path.join(repo_root, "assets")

    parser = argparse.ArgumentParser(description="ESP-VoCat V3 满圆屏暗黑镜头深筒三层实拍四宫格预览工具")
    parser.add_argument("--src-dir", default=src_v3_dir, help="3 张 Nano Banana 3 原画目录")
    parser.add_argument("--out-preview", default=os.path.join(assets_dir, "v3_lens_diorama_preview.png"), help="输出四宫格预览图路径")
    parser.add_argument("--copy-preview", default="", help="可选：同步复制四宫格预览图至指定路径")
    parser.add_argument("--save-debug", action="store_true", help="保存绿幕抠像与无缝流云中间验收图至 src_v3/")
    args = parser.parse_args()

    p_everest = os.path.join(args.src_dir, "v3_layer1_everest_peak.jpg")
    p_clouds = os.path.join(args.src_dir, "v3_layer2_clouds.jpg")
    p_ridge = os.path.join(args.src_dir, "v3_layer3_foreground_ridge.jpg")
    for p in (p_everest, p_clouds, p_ridge):
        if not os.path.isfile(p):
            print(f"错误：找不到输入原画 {p}", file=sys.stderr)
            sys.exit(1)

    print(f"[1/5] 解码 3 张 Nano Banana 3 真实摄影级原画 (Pillow={HAS_PIL})...")
    ew, eh, ev_1024 = load_image_rgb(p_everest)
    cw, ch, cl_1024 = load_image_rgb(p_clouds)
    fw, fh, fg_1024 = load_image_rgb(p_ridge)
    print(f"      everest={ew}x{eh}, clouds={cw}x{ch}, foreground={fw}x{fh}")

    print("[2/5] 重采样远景哈苏珠峰 (720x720 推镜 + 460x460 全景) 并实测主峰尖锚点与天际线...")
    ev_720 = resize_rgb_area(ev_1024, ew, eh, 720, 720)
    ev_460 = resize_rgb_area(ev_1024, ew, eh, 460, 460)
    peak_x_720, peak_y_720, _ = analyze_everest_peak(ev_720, 720, 720)
    _, _, ev_460_sky_y = analyze_everest_peak(ev_460, 460, 460)
    peak_x_1024 = int(round(peak_x_720 * 1024 / 720.0))
    peak_y_1024 = int(round(peak_y_720 * 1024 / 720.0))
    print(f"      实测主峰尖: 720x720=({peak_x_720}, {peak_y_720}) [{peak_x_720/720*100:.1f}%, {peak_y_720/720*100:.1f}%] | 1024x1024=({peak_x_1024}, {peak_y_1024})")

    print("[3/5] 全分辨率绿幕精准抠像 + 0 绿溢 Despill + 破晓冷暗融合 (1024 -> 460 RGBA)...")
    fg_460_rgba = key_and_grade_foreground_ridge(fg_1024, fw, fh, 460, 460)
    # 统计绿溢校验（确认 100% 像素满足 G <= max(R, B)）
    spill_cnt = 0
    fg_solid = 0
    for i in range(460 * 460):
        a = fg_460_rgba[i * 4 + 3]
        if a > 0:
            fg_solid += 1
            r, g, b = fg_460_rgba[i * 4], fg_460_rgba[i * 4 + 1], fg_460_rgba[i * 4 + 2]
            if g > (r if r >= b else b):
                spill_cnt += 1
    print(f"      前景峡谷有效像素={fg_solid}/{460*460} ({fg_solid/(460*460)*100:.1f}%), 残留绿溢像素={spill_cnt} (严格 0 绿溢!)")

    print("[4/5] 提取实拍积云带 + 160px 余弦交叉无缝拼接 + 去黑底反乘 (512x220 RGBA)...")
    clouds_512_rgba = build_seamless_real_clouds(cl_1024, cw, ch, out_w=512, out_h=220, blend_w=160)
    # 检查无缝拼接边界连续性
    seam_diff = sum(
        abs(clouds_512_rgba[(y * 512) * 4 + 3] - clouds_512_rgba[(y * 512 + 511) * 4 + 3])
        for y in range(220)
    ) / 220.0
    print(f"      无缝实拍云带=512x220 RGBA, 左右接缝 Alpha 平均差={seam_diff:.2f}/255")

    if args.save_debug:
        write_png(os.path.join(args.src_dir, "debug_v3_fg_keyed_460.png"), 460, 460, 4, bytes(fg_460_rgba))
        write_png(os.path.join(args.src_dir, "debug_v3_clouds_seamless_512x220.png"), 512, 220, 4, bytes(clouds_512_rgba))

    print("[5/5] 渲染 1:1 真实 360x360 V3 满圆屏「暗黑镜头深筒」四宫格验收图...")
    p1 = render_v3_lens_viewport(
        ev_460, 460, ev_460_sky_y, ev_720, 720, peak_x_720, peak_y_720,
        clouds_512_rgba, 512, 220, fg_460_rgba, 460,
        roll_deg=-16.0, pitch_deg=0.0, cloud_u_px=25.0, zoom_t=0.0, show_hud=False,
    )
    p2 = render_v3_lens_viewport(
        ev_460, 460, ev_460_sky_y, ev_720, 720, peak_x_720, peak_y_720,
        clouds_512_rgba, 512, 220, fg_460_rgba, 460,
        roll_deg=+16.0, pitch_deg=0.0, cloud_u_px=-165.0, zoom_t=0.0, show_hud=False,
    )
    p3 = render_v3_lens_viewport(
        ev_460, 460, ev_460_sky_y, ev_720, 720, peak_x_720, peak_y_720,
        clouds_512_rgba, 512, 220, fg_460_rgba, 460,
        roll_deg=-12.0, pitch_deg=+12.0, cloud_u_px=-65.0, zoom_t=0.0, show_hud=False,
    )
    p4 = render_v3_lens_viewport(
        ev_460, 460, ev_460_sky_y, ev_720, 720, peak_x_720, peak_y_720,
        clouds_512_rgba, 512, 220, fg_460_rgba, 460,
        roll_deg=0.0, pitch_deg=0.0, cloud_u_px=65.0, zoom_t=1.0, show_hud=True,
    )

    panels = [
        ("1. LEFT TILT (-16°) · CLOUD T=0", p1),
        ("2. RIGHT TILT (+16°) · CLOUD T=3S", p2),
        ("3. UP-LEFT TILT (-12°, +12°)", p3),
        ("4. ZOOM SUMMIT · OPEN-METEO HUD", p4),
    ]
    footer = f"V3 DARK LENS BAFFLE | 3-LAYER REAL PHOTO (Z=0.24/0.50/0.78) | PEAK720=({peak_x_720},{peak_y_720}) | EYE=+-28PX"
    render_v3_quad_preview(panels, args.out_preview, footer)
    print(f"      四宫格预览已输出: {args.out_preview}")

    if args.copy_preview:
        os.makedirs(os.path.dirname(os.path.abspath(args.copy_preview)), exist_ok=True)
        shutil.copy2(args.out_preview, args.copy_preview)
        print(f"      已同步复制至: {args.copy_preview}")

    print(f"全部完成! 总耗时 {time.time() - t0:.2f}s")


if __name__ == "__main__":
    main()
