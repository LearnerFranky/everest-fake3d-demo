/**
 * @file app_everest_renderer.c
 * @brief 珠峰 V3 Multi-Plane 暗黑镜头深筒与三层实拍流云双核渲染引擎实现
 *
 * 【所属分层】App（应用表现层，components/app_everest）
 * 【核心职责】
 *   在 ESP32-S3（双核 240MHz + 16MB Octal PSRAM + 360x360 圆屏 RGB565 大端）上，以
 *   零外部图形库依赖、热循环零浮点/零除法/零超越函数的方式，稳锁 29.9~30.0 FPS 呈现
 *   「满圆屏暗黑镜头深筒（Lens Barrel Baffle）+ Nano Banana 3 三层真摄影远近构造 +
 *   肉眼清晰飘动实拍云海 + 点击 1.25s 穿筒推镜山顶毛玻璃 Open-Meteo 气象 HUD」。
 *
 * 【V3 光学与架构第一性原理】
 *   1. 纯黑边缘无缝融入屏幕物理黑框（0 亮银白圈 / 0 格栅 / 0 色带）：
 *      - 最外缘 R_outer=180 经 16px 高次暗角丝滑沉入接近纯黑 #030508；
 *      - 3 道低调偏心相机消光阶梯暗环（R0=148@z=1.00、R2=160@z=0.66、R1=170@z=0.34），
 *        色调严控于 #04060A -> #121721 -> 顶微枪灰 #252E3E，配 1.5px 低调顶亮底暗台阶棱线
 *        与 4x4 Bayer 有序抖动彻底消除 RGB565 暗灰同心圆色带。
 *   2. 5 层真 3D 穿插刚体平面合成（±15° 满行程 eye=±28px，告别逐像素 2-Tap 随机访存）：
 *      - (a) 远景哈苏珠峰日照金山（z=0.78，全景 480x480 1:1 整行 memcpy 零 bswap，推镜
 *            720x720 1:1 原画；启动自动扫描 480 列天际线，保证上方高空露出全部 3 道消光
 *            暗环而山脚扎根 R2=160 绝无底口黑弧缝）；
 *      - (b) 第 2 阶偏心暗黑消光暗环（R2=160 -> R1=170）；
 *      - (c) 中景 512x220 横向无缝实拍流云（z=0.50，16~40 px/s 肉眼清晰滚动并联动实时风速风向，
 *            PSRAM 预展开 32-bit 展开色免热循环 bswap+spread，裁于 R1=170 并带 12px 径向平滑羽化）；
 *      - (d) 第 1 阶偏心暗黑消光暗环（R1=170 -> R_outer=180）；
 *      - (e) 近景 460x280 昆布冰川 V 型峡谷（z=0.24，挡于后方暗环与云海之前；a==0 跳过、
 *            a>=250 零 bswap 直覆；谷底叠 ~18% 实时同源流动暖白轻雾柔化衔接前后光影）。
 *   3. 内存账与双核并行架构：
 *      - 彻底取消内部 SRAM 32KB 深度/云缓存，仅利用 PSRAM 存放 480x480 全景图（460.8KB）
 *        与 512x220 预展开云色（450.6KB），释放内部堆至 ~85~95KB；
 *      - 双核 4 行交错条带（4×360×2B = 2,880B = 45×64B 严格 Cache 行对齐零伪共享），
 *        每行按 3 个偏心圆 O(1) 切分连续水平区间，独立 IRAM noinline 极瘦微内核零栈溢出。
 */

#include "app_everest_renderer.h"

#include <math.h>
#include <stdatomic.h>
#include <stdio.h>
#include <string.h>

#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

static const char *TAG = "everest_ren";

/* ============================================================================
 * 常量与基础定点/色彩宏定义
 * ============================================================================ */

#define FB_W                    EVEREST_RENDER_WIDTH
#define FB_H                    EVEREST_RENDER_HEIGHT
#define FB_HALF_W               (FB_W / 2)
#define FB_HALF_H               (FB_H / 2)

/* 4 行交错条带：4 * 360 * 2B = 2,880 B = 45 * 64 B，严格 64B 对齐零伪共享 */
#define PARALLEL_STRIPE_H       4

/* V3 满圆屏暗黑镜头深筒几何参数（中心 179.5，R_outer = 180.0，纯黑收边无亮银外圈） */
#define LENS_R_OUTER            180.0f
#define LENS_R1_PAN             170.0f  /* 第 1 阶消光暗环内缘 & 中景云海裁剪圆 (z=0.34) */
#define LENS_R2_PAN             160.0f  /* 第 2 阶消光暗环内缘 & 远景珠峰视窗圆 (z=0.66) */
#define LENS_R0_PAN             148.0f  /* 最深底口高空天空视窗圆 (z=1.00) */
#define LENS_OUTER_FADE_R       164.0f  /* 外缘 14px 平滑暗黑收边起始半径 -> R=178 沉入 #030508 */
#define LENS_OUTER_BLACK_R      178.0f  /* 最外 2px 物理黑框过渡区直接 32-bit 填纯黑，跳过重复绘制 */

#define LENS_MAX_EYE_PAN        28.0f   /* ±15° 满行程最大偏心偏移（3 道环严格嵌套永不穿帮） */
#define LENS_MAX_EYE_ZOOM       5.5f    /* 推镜到山顶后保留细腻微呼吸视差 */
#define IMU_MAX_ANGLE_DEG       15.0f   /* ±15° 满行程极速跟手 */
#define ZOOM_DURATION_SEC       1.25f   /* 点击穿筒推镜时长（秒） */

/* 缓存尺寸上限 */
#define PAN_COLOR_SIZE          480     /* 480x480 RGB565 大端全景高清图（1:1 + 60px 余量） */
#define MAX_CLOUD_H_LUT         320     /* 云带行最大 Alpha 剪枝表上限 */
#define MAX_FG_H_LUT            512     /* 近景峡谷行最大 Alpha 剪枝表上限 */

/* 谷底 ~20% 暖白晨雾前溢衔接区（精确对齐 EVST v3 谷底 y ∈ [230..350]） */
#define VALLEY_Y0               230
#define VALLEY_Y1               350
#define VALLEY_H                (VALLEY_Y1 - VALLEY_Y0 + 1)

#define MAX_SNOW_FLAKES         52      /* 极克制稀疏近景微雪晶（日常 16~28 颗，暴雪增至 52 颗） */
#define WORKER_STACK_BYTES      4096
#define WORKER_TASK_PRIO        (tskIDLE_PRIORITY + 5)

/* 快速 RGB565 32-bit 通道位展开（0x07E0F81F：R/G/B 均具 5+ bit 净空，5-bit Alpha 零溢出） */
#define RGB565_LE(r8, g8, b8) \
    ((uint16_t)((((uint16_t)(r8) & 0xF8U) << 8) | (((uint16_t)(g8) & 0xFCU) << 3) | ((uint16_t)(b8) >> 3)))

#define RGB565_SPREAD(c16) \
    ((((uint32_t)(c16)) | (((uint32_t)(c16)) << 16)) & 0x07E0F81FU)

#define RGB565_PACK(sp32) \
    ((uint16_t)(((sp32) & 0xFFFFU) | ((sp32) >> 16)))

static inline uint16_t bswap16_fast(uint16_t v)
{
    return __builtin_bswap16(v);
}

static inline int32_t clamp_i32(int32_t v, int32_t lo, int32_t hi)
{
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

static inline float clamp_f32(float v, float lo, float hi)
{
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

static inline float smoothstep_f32(float e0, float e1, float x)
{
    float t = clamp_f32((x - e0) / (e1 - e0), 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

/* ============================================================================
 * 预计算静态查找表与当帧 3 道消光环极角 LUT（常驻 L1 DCache，零浮点/零除法热循环）
 * ============================================================================ */

/* 圆屏每行有效像素闭区间 [xmin, xmax]（R=180.0，跳过四角 21.5% 死区） */
static int16_t s_circle_xmin[FB_H];
static int16_t s_circle_xmax[FB_H];

/* 外缘 14px 纯黑暗角内界弦表 (R=164.0) 与最外 2px 纯黑内界弦表 (R=178.0) */
static int16_t s_outer_fade_xmin[FB_H];
static int16_t s_outer_fade_xmax[FB_H];
static int16_t s_outer_black_xmin[FB_H];
static int16_t s_outer_black_xmax[FB_H];

/* 预烘焙冷灰阶暗黑镜头消光壁 RGB565 大端直出表（128B L1，消灭每像素 3 通道乘法+bswap16） */
static uint16_t s_baffle_rgb565_be[64];

/* 云海 8-bit raw_a -> 5-bit a5 预查表（256B L1，仅 cloud_opacity_q8 变化时刷新，消灭每像素乘法） */
static uint8_t  s_cloud_a5_lut[256];
static uint32_t s_cloud_a5_lut_op = 0xFFFFFFFFU;

/* 高精度平方根表：索引 r² >> 5 ∈ [0..1023] -> 半径 r * 16 (Q4 定点，精度 0.0625px) */
static uint16_t s_sqrt_q4_lut[1024];

/* 无除法快速 512 极角查表（427B）：inv[m] = 65536/m，atan_oct[0..64] 映射 0..45° */
static uint16_t s_inv_u16[182];
static uint8_t  s_atan_oct[65];

/* 512 极角静态单位圆表（供帧头计算 3 阶环宽，零 sinf/cosf 调用） */
static int16_t  s_cos512_q14[512];
static int16_t  s_sin512_q14[512];

/* 512 极角暗黑镜头消光顶光调制表（顶部 -Y 极克制微枪灰，两侧微弱切向拉丝，底部纯黑） */
static uint8_t  s_baffle_top_q8[512];    /* 0..255：顶部方向主光照权重 */
static uint8_t  s_baffle_light_q8[512];  /* 0..255：含两侧微弱金属拉丝的综合光权 */

/* 3 道暗黑消光阶梯环的当帧 512 极角宽倒数表（Q12，仅 eye/zoom 变化时更新） */
static uint16_t s_baffle_inv_w1[512];    /* 第 1 阶环 (r1 -> R_outer) */
static uint16_t s_baffle_inv_w2[512];    /* 第 2 阶环 (r2 -> r1) */
static uint16_t s_baffle_inv_w3[512];    /* 第 3 阶深底环 (r0 -> r2) */

/* 3 道暗黑消光壁纵深衰减曲线（0=靠前口..255=阶梯深根 AO，Q8）与口缘 1.5px 微脊曲线 */
static uint8_t  s_baffle_atten_q8[256];
static uint8_t  s_baffle_lip_q8[256];

/* 外缘 16px 暗黑收边高次衰减表（索引 0..255 对应 r=164..180 -> 5-bit 保留亮度 32..0） */
static uint8_t  s_edge_fade_q5[256];

/* 中景云海靠 R1=170 镜筒内缘 22px 宽柔径向羽化表（最外 3px 严格归 0，3..22px 平滑消散） */
static uint8_t  s_cloud_r1_alpha_q5[24];
static uint8_t  s_cloud_r1_shade_q5[24];

/* 谷底 ~20% 暖白轻雾垂直与水平平滑包络表（0..32，仅覆于 V 型谷底低洼处） */
static uint8_t  s_valley_y_q5[VALLEY_H];
static uint8_t  s_valley_x_q5[FB_W];

/* 4x4 Bayer 有序抖动矩阵（消除暗黑镜头消光筒壁在 RGB565 下的色带，绝对 0 格栅） */
static const int8_t s_bayer4[4][4] = {
    {-3,  1, -2,  2},
    { 2, -2,  3, -1},
    {-2,  2, -3,  1},
    { 3, -1,  2, -2},
};

/* 夜间高寒月夜色温 LUT（共 256B，常驻 L1） */
static uint16_t s_night_r_lut[32];
static uint16_t s_night_g_lut[64];
static uint16_t s_night_b_lut[32];

/* 256 项定点正弦表（Q1.14，[-16384, +16384]，供风向、飘雪与罗盘查表） */
static int16_t  s_sin_lut[256];

/* 远景 480x480 每列精确天际线（960B）与全列最大天际线行（供下半圆 O(1) 跳过第 3 阶环与 R0 AO） */
static uint16_t s_peak_sky_y[PAN_COLOR_SIZE];
static int32_t  s_peak_sky_ymax = PAN_COLOR_SIZE;

/* 云带与近景每行最大 Alpha 剪枝表（整行全透明直接 0 开销跳过） */
static uint8_t  s_cloud_row_max_a[MAX_CLOUD_H_LUT];
static uint8_t  s_fg_row_max_a[MAX_FG_H_LUT];

/* HUD 毛玻璃圆角卡片每行水平边界（深海午夜蓝高空 Y=46..179，承托在峰顶 Y≈216 上方） */
#define HUD_CARD_X0     64
#define HUD_CARD_X1     295
#define HUD_CARD_Y0     46
#define HUD_CARD_Y1     179
#define HUD_CARD_H      (HUD_CARD_Y1 - HUD_CARD_Y0 + 1)
#define HUD_CARD_R      22

static int16_t s_hud_xmin[HUD_CARD_H];
static int16_t s_hud_xmax[HUD_CARD_H];

/* ============================================================================
 * 零外部依赖内置双点阵字库（5x7 通用大写/数字 + 8x12 现代纤细大字温度）
 * ============================================================================ */

#define CHAR_DEGREE_CODE  0x7F

static const uint8_t s_font_5x7[65][7] = {
    /* 32 ' ' */ {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},
    /* 33 '!' */ {0x04, 0x04, 0x04, 0x04, 0x04, 0x00, 0x04},
    /* 34 '"' */ {0x0A, 0x0A, 0x00, 0x00, 0x00, 0x00, 0x00},
    /* 35 '#' */ {0x0A, 0x1F, 0x0A, 0x0A, 0x1F, 0x0A, 0x00},
    /* 36 '$' */ {0x04, 0x0F, 0x14, 0x0E, 0x05, 0x1E, 0x04},
    /* 37 '%' */ {0x18, 0x19, 0x02, 0x04, 0x08, 0x13, 0x03},
    /* 38 '&' */ {0x0C, 0x12, 0x14, 0x08, 0x15, 0x12, 0x0D},
    /* 39 ''' */ {0x04, 0x04, 0x00, 0x00, 0x00, 0x00, 0x00},
    /* 40 '(' */ {0x02, 0x04, 0x08, 0x08, 0x08, 0x04, 0x02},
    /* 41 ')' */ {0x08, 0x04, 0x02, 0x02, 0x02, 0x04, 0x08},
    /* 42 '*' */ {0x00, 0x04, 0x15, 0x0E, 0x15, 0x04, 0x00},
    /* 43 '+' */ {0x00, 0x04, 0x04, 0x1F, 0x04, 0x04, 0x00},
    /* 44 ',' */ {0x00, 0x00, 0x00, 0x00, 0x00, 0x04, 0x08},
    /* 45 '-' */ {0x00, 0x00, 0x00, 0x1F, 0x00, 0x00, 0x00},
    /* 46 '.' */ {0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x0C},
    /* 47 '/' */ {0x01, 0x02, 0x02, 0x04, 0x08, 0x08, 0x10},
    /* 48 '0' */ {0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E},
    /* 49 '1' */ {0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E},
    /* 50 '2' */ {0x0E, 0x11, 0x01, 0x06, 0x08, 0x10, 0x1F},
    /* 51 '3' */ {0x0E, 0x11, 0x01, 0x0E, 0x01, 0x11, 0x0E},
    /* 52 '4' */ {0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02},
    /* 53 '5' */ {0x1F, 0x10, 0x1E, 0x01, 0x01, 0x11, 0x0E},
    /* 54 '6' */ {0x06, 0x08, 0x10, 0x1E, 0x11, 0x11, 0x0E},
    /* 55 '7' */ {0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08},
    /* 56 '8' */ {0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E},
    /* 57 '9' */ {0x0E, 0x11, 0x11, 0x0F, 0x01, 0x02, 0x0C},
    /* 58 ':' */ {0x00, 0x0C, 0x0C, 0x00, 0x0C, 0x0C, 0x00},
    /* 59 ';' */ {0x00, 0x04, 0x04, 0x00, 0x04, 0x04, 0x08},
    /* 60 '<' */ {0x02, 0x04, 0x08, 0x10, 0x08, 0x04, 0x02},
    /* 61 '=' */ {0x00, 0x00, 0x1F, 0x00, 0x1F, 0x00, 0x00},
    /* 62 '>' */ {0x08, 0x04, 0x02, 0x01, 0x02, 0x04, 0x08},
    /* 63 '?' */ {0x0E, 0x11, 0x01, 0x06, 0x04, 0x00, 0x04},
    /* 64 '@' */ {0x0E, 0x11, 0x17, 0x15, 0x17, 0x10, 0x0E},
    /* 65 'A' */ {0x0E, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11},
    /* 66 'B' */ {0x1E, 0x11, 0x11, 0x1E, 0x11, 0x11, 0x1E},
    /* 67 'C' */ {0x0E, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0E},
    /* 68 'D' */ {0x1E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x1E},
    /* 69 'E' */ {0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F},
    /* 70 'F' */ {0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10},
    /* 71 'G' */ {0x0E, 0x11, 0x10, 0x17, 0x11, 0x11, 0x0F},
    /* 72 'H' */ {0x11, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11},
    /* 73 'I' */ {0x0E, 0x04, 0x04, 0x04, 0x04, 0x04, 0x0E},
    /* 74 'J' */ {0x07, 0x02, 0x02, 0x02, 0x12, 0x12, 0x0C},
    /* 75 'K' */ {0x11, 0x12, 0x14, 0x18, 0x14, 0x12, 0x11},
    /* 76 'L' */ {0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1F},
    /* 77 'M' */ {0x11, 0x1B, 0x15, 0x15, 0x11, 0x11, 0x11},
    /* 78 'N' */ {0x11, 0x19, 0x15, 0x13, 0x11, 0x11, 0x11},
    /* 79 'O' */ {0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E},
    /* 80 'P' */ {0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10},
    /* 81 'Q' */ {0x0E, 0x11, 0x11, 0x11, 0x15, 0x12, 0x0D},
    /* 82 'R' */ {0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11},
    /* 83 'S' */ {0x0F, 0x10, 0x10, 0x0E, 0x01, 0x01, 0x1E},
    /* 84 'T' */ {0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04},
    /* 85 'U' */ {0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E},
    /* 86 'V' */ {0x11, 0x11, 0x11, 0x11, 0x11, 0x0A, 0x04},
    /* 87 'W' */ {0x11, 0x11, 0x11, 0x15, 0x15, 0x1B, 0x11},
    /* 88 'X' */ {0x11, 0x11, 0x0A, 0x04, 0x0A, 0x11, 0x11},
    /* 89 'Y' */ {0x11, 0x11, 0x0A, 0x04, 0x04, 0x04, 0x04},
    /* 90 'Z' */ {0x1F, 0x01, 0x02, 0x04, 0x08, 0x10, 0x1F},
    /* 91 '[' */ {0x0E, 0x08, 0x08, 0x08, 0x08, 0x08, 0x0E},
    /* 92 '\' */ {0x10, 0x08, 0x08, 0x04, 0x02, 0x02, 0x01},
    /* 93 ']' */ {0x0E, 0x02, 0x02, 0x02, 0x02, 0x02, 0x0E},
    /* 94 '^' */ {0x04, 0x0A, 0x11, 0x00, 0x00, 0x00, 0x00},
    /* 95 '_' */ {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1F},
    /* 64 '°' */ {0x06, 0x09, 0x09, 0x06, 0x00, 0x00, 0x00},
};

typedef struct {
    char    ch;
    uint8_t advance;
    uint8_t rows[12];
} big_glyph_t;

static const big_glyph_t s_font_big_8x12[] = {
    {'0', 8, {0x3C, 0x66, 0xC3, 0xC3, 0xC3, 0xC3, 0xC3, 0xC3, 0xC3, 0xC3, 0x66, 0x3C}},
    {'1', 6, {0x30, 0x70, 0xF0, 0x30, 0x30, 0x30, 0x30, 0x30, 0x30, 0x30, 0x30, 0xFC}},
    {'2', 8, {0x3C, 0x66, 0xC3, 0x03, 0x06, 0x0C, 0x18, 0x30, 0x60, 0xC0, 0xC0, 0xFF}},
    {'3', 8, {0x3C, 0x66, 0xC3, 0x03, 0x06, 0x1C, 0x06, 0x03, 0x03, 0xC3, 0x66, 0x3C}},
    {'4', 8, {0x06, 0x0E, 0x1E, 0x36, 0x66, 0xC6, 0xC6, 0xFF, 0x06, 0x06, 0x06, 0x06}},
    {'5', 8, {0xFE, 0xC0, 0xC0, 0xC0, 0xFC, 0x06, 0x03, 0x03, 0x03, 0xC3, 0x66, 0x3C}},
    {'6', 8, {0x1E, 0x30, 0x60, 0xC0, 0xDC, 0xE6, 0xC3, 0xC3, 0xC3, 0xC3, 0x66, 0x3C}},
    {'7', 8, {0xFF, 0x03, 0x06, 0x06, 0x0C, 0x0C, 0x18, 0x18, 0x30, 0x30, 0x30, 0x30}},
    {'8', 8, {0x3C, 0x66, 0xC3, 0xC3, 0x66, 0x3C, 0x66, 0xC3, 0xC3, 0xC3, 0x66, 0x3C}},
    {'9', 8, {0x3C, 0x66, 0xC3, 0xC3, 0xC3, 0x67, 0x3B, 0x03, 0x06, 0x0C, 0x18, 0x70}},
    {'-', 6, {0x00, 0x00, 0x00, 0x00, 0x00, 0xFC, 0xFC, 0x00, 0x00, 0x00, 0x00, 0x00}},
    {'+', 6, {0x00, 0x00, 0x00, 0x30, 0x30, 0xFC, 0xFC, 0x30, 0x30, 0x00, 0x00, 0x00}},
    {'.', 2, {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xC0, 0xC0}},
    {CHAR_DEGREE_CODE, 5, {0x70, 0xD8, 0x88, 0xD8, 0x70, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}},
    {'C', 8, {0x3C, 0x66, 0xC3, 0xC0, 0xC0, 0xC0, 0xC0, 0xC0, 0xC0, 0xC3, 0x66, 0x3C}},
};

/* ============================================================================
 * 稀疏近景飘雪粒子与双核共享只读帧上下文
 * ============================================================================ */

#define SNOW_BOX_R  154.0f

typedef struct {
    int32_t x_fp;      /* 16.16 相对圆心 X ∈ [-R, +R] */
    int32_t y_fp;      /* 16.16 相对圆心 Y ∈ [-R, +R] */
    uint8_t z_255;     /* 所在纵深 z ∈ [40..160] */
    uint8_t phase;     /* 摇曳相位 0..255 */
    uint8_t speed_var; /* 个体速度微差 180..255 */
    uint8_t alpha5;    /* 基础 5-bit Alpha (11..24) */
} snow_flake_t;

/**
 * @brief 双核并行共享只读帧上下文（写完经 __sync_synchronize 屏障后双核只读零竞争）
 */
typedef struct {
    uint16_t       *fb_be;

    /* Layer 1：远景哈苏珠峰（全景 480x480 1:1 / 推镜 720x720 1:1，RGB565 大端） */
    const uint16_t *bg_rgb565;
    int32_t         bg_w;
    int32_t         bg_h;
    int32_t         bg_w_max;
    int32_t         bg_h_max;
    int32_t         bg_u0_fp;       /* x=0 对应的远景 U（16.16，已含 +0.78*eye_x 偏移） */
    int32_t         bg_v0_fp;       /* y=0 对应的远景 V（16.16，已含 +0.78*eye_y 偏移） */
    int32_t         bg_step_fp;     /* 全景 480 与推镜 720 稳态均为严格 65536 (1:1) */
    bool            bg_is_pan480;   /* true 时启用 s_peak_sky_y[480] 天际线区分高空第 3 阶暗环 */

    /* 3 道偏心暗黑镜头消光圆（圆心与半径平方，推镜时平滑扩张退隐） */
    int32_t         c1_x;
    int32_t         c1_y;
    int32_t         r1_sq;
    int32_t         r1_q4;
    int32_t         r1_feather_sq;  /* (r1 - 12)²：仅外缘 12px 云海做径向羽化 */

    int32_t         c2_x;
    int32_t         c2_y;
    int32_t         r2_sq;
    int32_t         r2_q4;
    int32_t         r2_ao_sq;       /* (r2 - 7)²：仅内缘 7px 做接触微影 */

    int32_t         c0_x;
    int32_t         c0_y;
    int32_t         r0_sq;
    int32_t         r0_q4;
    int32_t         r0_ao_sq;       /* (r0 - 11)²：仅内缘 11px 高空做底口深影 AO */

    bool            baffle_visible; /* 推镜展开至屏外后置 false 彻底零开销 */

    /* Layer 2：中景横向 512px 无缝实拍流云（z=0.50，单流打包免 3 流 PSRAM Cache 争抢） */
    const uint8_t  *cloud_alpha;
    const uint16_t *cloud_rgb565;
    const uint32_t *cloud_packed;   /* PSRAM 单流 32-bit 打包: (raw_a << 16) | rgb565_le */
    int32_t         cloud_w;
    int32_t         cloud_h;
    int32_t         cloud_h_max;
    uint32_t        cloud_mask_x;   /* 512 -> 511，非 2 幂时降级取模 */
    bool            cloud_pow2_w;
    bool            cloud_enabled;
    bool            cloud_has_color;
    int32_t         cloud_u0_fp;    /* x=0 对应的云带 U（16.16，已含滚动与 +0.50*eye_x 偏移） */
    int32_t         cloud_v0_fp;    /* y=0 对应的云带 V（16.16，高空为负整行跳过） */
    int32_t         cloud_du_fp;
    int32_t         cloud_dv_fp;
    uint32_t        cloud_opacity_q8;  /* 0..256 */
    uint32_t        cloud_fallback_sp; /* 兜底展开色 */

    /* Layer 3：近景昆布冰川 V 型峡谷（z=0.24，推镜时平滑向下方两侧退场） */
    const uint16_t *fg_rgb565;
    const uint8_t  *fg_alpha;
    int32_t         fg_w;
    int32_t         fg_h;
    int32_t         fg_w_max;
    int32_t         fg_h_max;
    int32_t         fg_u0_fp;       /* x=0 对应的近景局部 U（16.16） */
    int32_t         fg_v0_fp;       /* y=0 对应的近景局部 V（16.16） */
    int32_t         fg_step_fp;     /* 全景稳态为严格 65536 (1:1) */
    uint32_t        fg_vis_q5;      /* 0..32（全景=32，推镜中平滑淡出至 0） */
    bool            fg_enabled;

    /* 谷底 ~18% 实时同源流动暖白轻雾前溢衔接（打破前后山剪纸感） */
    uint32_t        valley_mist_q8; /* 0..256（全景=256 对应峰值 ~18%，推镜时渐隐） */

    bool            is_day;
} render_frame_ctx_t;

/* ============================================================================
 * 静态引擎运行状态
 * ============================================================================ */

static everest_assets_t s_assets;
static bool s_initialized = false;

/* PSRAM 缓存加速资产（0 内部 SRAM 占用！） */
static uint16_t *s_peak_pan480 = NULL;    /* 480x480 RGB565 大端全景高清图（460.8KB PSRAM） */
static uint16_t  s_pan_w = 0;
static uint16_t  s_pan_h = 0;
static uint32_t *s_cloud_packed = NULL;   /* 512x220 单流打包云图 (raw_a<<16)|rgb565_le (450.6KB PSRAM) */
static uint16_t  s_cloud_pk_w = 0;
static uint16_t  s_cloud_pk_h = 0;

/* 双核独占内部 DRAM 64B 对齐行缓冲（共 1.44KB），行末一次性 memcpy 突发写回 PSRAM */
static uint16_t  s_line_buf[2][FB_W] __attribute__((aligned(64)));

/* 3 道偏心消光环宽表脏标记缓存（eye/zoom 未变时跳过重算） */
static bool  s_baffle_lut_valid = false;
static float s_baffle_lut_ex = 1e6f;
static float s_baffle_lut_ey = 1e6f;
static float s_baffle_lut_zt = -1.0f;

/* 动画、极速跟手 IMU 状态与云滚动相位 */
static atomic_bool s_zoom_target = false;
static float s_zoom_raw = 0.0f;
static float s_smooth_roll = 0.0f;
static float s_smooth_pitch = 0.0f;
static float s_idle_phase = 0.0f;
static float s_cloud_scroll_u = 0.0f;

/* 稀疏近景飘雪粒子池 */
static snow_flake_t s_flakes[MAX_SNOW_FLAKES];
static uint32_t s_prng_state = 0x54535645U;

/* 记住已清黑过圆外死区的最多 2 块 framebuffer 地址 */
static uint16_t *s_cleared_fbs[2] = {NULL, NULL};
static uint8_t   s_cleared_fb_count = 0;

/* 双核并行任务与静态同步原语 */
static render_frame_ctx_t s_frame_ctx;
static TaskHandle_t       s_worker_task = NULL;
static StaticSemaphore_t  s_done_sem_buf;
static SemaphoreHandle_t  s_done_sem = NULL;
static int                s_worker_core = 1;

/* 5 秒内部细分性能遥测累加器 */
static int64_t  s_prof_last_us = 0;
static int64_t  s_prof_prep_us = 0;
static int64_t  s_prof_stripes_us = 0;
static int64_t  s_prof_bg_us = 0;
static int64_t  s_prof_wall_us = 0;
static int64_t  s_prof_cloud_us = 0;
static int64_t  s_prof_fg_us = 0;
static int64_t  s_prof_snow_us = 0;
static int64_t  s_prof_hud_us = 0;
static uint32_t s_prof_frames = 0;
static uint32_t s_prof_sub_frames = 0;

/* ============================================================================
 * 内部辅助函数：PRNG、无除法 512 极角查表、大端混合、圆弦 O(1) 切分与死区清黑
 * ============================================================================ */

static inline uint32_t xorshift32(void)
{
    uint32_t x = s_prng_state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    s_prng_state = x;
    return x;
}

static inline bool is_power_of_two(uint16_t v)
{
    return (v != 0U) && ((v & (v - 1U)) == 0U);
}

static inline uint16_t apply_night_be(uint16_t pix_be)
{
    uint16_t c = bswap16_fast(pix_be);
    c = s_night_r_lut[c >> 11] | s_night_g_lut[(c >> 5) & 0x3FU] | s_night_b_lut[c & 0x1FU];
    return bswap16_fast(c);
}

/**
 * @brief 零除法、零浮点快速 512 极角查表（精度 ~0.7°，0=+X 东, 128=+Y 南, 256=-X 西, 384=-Y 北）
 */
static inline uint32_t fast_atan2_512(int32_t dy, int32_t dx)
{
    int32_t ax = (dx < 0) ? -dx : dx;
    int32_t ay = (dy < 0) ? -dy : dy;
    if (ax > 180) {
        ax = 180;
    }
    if (ay > 180) {
        ay = 180;
    }
    if ((ax | ay) == 0) {
        return 0U;
    }
    uint32_t a;
    if (ax >= ay) {
        uint32_t q = ((uint32_t)ay * (uint32_t)s_inv_u16[ax]) >> 10;
        if (q > 64U) {
            q = 64U;
        }
        a = s_atan_oct[q];
    } else {
        uint32_t q = ((uint32_t)ax * (uint32_t)s_inv_u16[ay]) >> 10;
        if (q > 64U) {
            q = 64U;
        }
        a = 128U - s_atan_oct[q];
    }
    if (dx >= 0) {
        return (dy >= 0) ? a : ((512U - a) & 511U);
    }
    return (dy >= 0) ? (256U - a) : (256U + a);
}

/**
 * @brief O(1) 求解偏心圆在扫描行 y 上的水平有效闭区间 [out_x0, out_x1]（已与 [clip_x0, clip_x1] 求交）
 * @return true 区间非空；false 该行与圆无交集
 */
static inline bool compute_circle_span(int y, int32_t cx, int32_t cy, int32_t r2,
                                       int clip_x0, int clip_x1, int *out_x0, int *out_x1)
{
    int32_t dy = y - cy;
    int32_t rem = r2 - dy * dy;
    if (rem <= 0) {
        return false;
    }
    uint32_t sq_idx = (uint32_t)rem >> 5;
    if (sq_idx > 1023U) {
        sq_idx = 1023U;
    }
    int32_t half_w = (int32_t)(s_sqrt_q4_lut[sq_idx] >> 4);
    int x0 = cx - half_w;
    int x1 = cx + half_w;
    if (x0 < clip_x0) {
        x0 = clip_x0;
    }
    if (x1 > clip_x1) {
        x1 = clip_x1;
    }
    if (x0 > x1) {
        return false;
    }
    *out_x0 = x0;
    *out_x1 = x1;
    return true;
}

static inline void blend_pixel_be(uint16_t *fb_be, int x, int y,
                                  uint32_t fg_spread, uint16_t fg_be, uint32_t alpha5)
{
    if ((unsigned)y >= FB_H || alpha5 == 0U) {
        return;
    }
    if (x < s_circle_xmin[y] || x > s_circle_xmax[y]) {
        return;
    }
    uint16_t *dst = &fb_be[y * FB_W + x];
    if (alpha5 >= 32U) {
        *dst = fg_be;
        return;
    }
    uint16_t bg_le = bswap16_fast(*dst);
    uint32_t bg_sp = RGB565_SPREAD(bg_le);
    uint32_t res = ((bg_sp * (32U - alpha5) + fg_spread * alpha5) >> 5) & 0x07E0F81FU;
    *dst = bswap16_fast(RGB565_PACK(res));
}

static void ensure_deadzone_cleared(uint16_t *fb_be)
{
    for (uint8_t i = 0; i < s_cleared_fb_count; i++) {
        if (s_cleared_fbs[i] == fb_be) {
            return;
        }
    }
    for (int y = 0; y < FB_H; y++) {
        uint16_t *row = &fb_be[y * FB_W];
        int xmin = s_circle_xmin[y];
        int xmax = s_circle_xmax[y];
        if (xmin > xmax) {
            memset(row, 0, FB_W * sizeof(uint16_t));
        } else {
            if (xmin > 0) {
                memset(row, 0, (size_t)xmin * sizeof(uint16_t));
            }
            if (xmax < FB_W - 1) {
                memset(&row[xmax + 1], 0, (size_t)(FB_W - 1 - xmax) * sizeof(uint16_t));
            }
        }
    }
    if (s_cleared_fb_count < 2) {
        s_cleared_fbs[s_cleared_fb_count++] = fb_be;
    } else {
        s_cleared_fbs[0] = s_cleared_fbs[1];
        s_cleared_fbs[1] = fb_be;
    }
}

/* ============================================================================
 * V3 30FPS 零格栅核心光栅化微内核（全部 IRAM + noinline，活跃寄存器 <= 9）
 *   1) render_bg_span             ：远景哈苏珠峰 1:1 整段 memcpy 零 bswap
 *   2) shade_baffle_ring_span     ：第 1/2 阶暗黑镜头消光筒壁（0 亮银圈、0 除法、4x4 Bayer）
 *   3) render_deep_baffle_and_ao  ：第 3 阶深底暗环（天际线区分）+ R0/R2 柔和接触 AO
 *   4) blend_v3_cloud_row         ：512px 横向无缝实拍流云（预展开零 bswap + R1 12px 径向羽化）
 *   5) blend_v3_fg_row            ：近景 V 型峡谷（a==0 跳过、a>=250 零 bswap 直覆）+ 谷底 18% 轻雾
 *   6) apply_outer_black_fade_row ：最外缘 16px 平滑暗黑收边无缝融入 #030508 物理黑框
 * ============================================================================ */

/* 32-bit 批量填充单色大端区间（用于最外 2px 纯黑 #030508 快速封边） */
static inline void fill_line_be(uint16_t *line_buf, int x0, int x1, uint16_t pix_be)
{
    int x = x0;
    if ((x & 1) != 0 && x <= x1) {
        line_buf[x++] = pix_be;
    }
    uint32_t pair = (uint32_t)pix_be | ((uint32_t)pix_be << 16);
    uint32_t *dst32 = (uint32_t *)&line_buf[x];
    int pairs = (x1 - x + 1) >> 1;
    for (int i = 0; i < pairs; i++) {
        dst32[i] = pair;
    }
    x += pairs << 1;
    if (x <= x1) {
        line_buf[x] = pix_be;
    }
}

/**
 * @brief 计算暗黑镜头消光筒壁亮度索引（3..49），叠加 Bayer 抖动 [-3..+3] 后直接查 s_baffle_rgb565_be[0..52]
 */
static inline uint32_t calc_baffle_lum_base(uint32_t ang, uint32_t t255, uint32_t base_dark,
                                            uint32_t top_peak, uint32_t ridge_boost, bool is_day)
{
    uint32_t light_q8 = s_baffle_light_q8[ang];
    uint32_t top_q8 = s_baffle_top_q8[ang];
    uint32_t atten_q8 = s_baffle_atten_q8[t255];
    uint32_t lip_q8 = s_baffle_lip_q8[t255];

    uint32_t lip_term = (lip_q8 * (72U + ((top_q8 * 184U) >> 8))) >> 8;
    uint32_t raw_lum = base_dark + ((top_peak * light_q8) >> 8) + ((12U * lip_term) >> 8);
    uint32_t lum = (raw_lum * atten_q8) >> 8;

    if (ridge_boost > 0U) {
        uint32_t r_lum = 8U + ((28U * top_q8) >> 8);
        lum += (r_lum * ridge_boost) >> 5;
    }
    if (__builtin_expect(!is_day, 0)) {
        lum = (lum * 25U) >> 5;
    }
    if (lum > 46U) {
        lum = 46U;
    }
    return lum + 3U; /* 偏置 +3 -> 加 dither [-3..+3] 恒落 [0..52] 零越界直查 s_baffle_rgb565_be */
}

/**
 * @brief 微内核 1：远景哈苏珠峰 1:1 连续拷贝（全景 480 & 推镜 720 稳态均走单次 memcpy 零 bswap！）
 */
static void IRAM_ATTR __attribute__((noinline))
render_bg_span(const render_frame_ctx_t *ctx, int y, int x0, int x1, uint16_t *const line_buf)
{
    const int32_t step_fp = ctx->bg_step_fp;
    int32_t sy = (ctx->bg_v0_fp + y * step_fp) >> 16;
    if (sy < 0) {
        sy = 0;
    } else if (sy > ctx->bg_h_max) {
        sy = ctx->bg_h_max;
    }
    const uint16_t *const row = &ctx->bg_rgb565[sy * ctx->bg_w];
    const bool is_day = ctx->is_day;

    if (is_day && step_fp == 65536) {
        int32_t sx0 = (ctx->bg_u0_fp >> 16) + x0;
        if (__builtin_expect(sx0 >= 0 && sx0 + (x1 - x0) <= ctx->bg_w_max, 1)) {
            memcpy(&line_buf[x0], &row[sx0], (size_t)(x1 - x0 + 1) * sizeof(uint16_t));
            return;
        }
    }

    int32_t u_fp = ctx->bg_u0_fp + x0 * step_fp;
    const int32_t w_max = ctx->bg_w_max;
    for (int x = x0; x <= x1; x++) {
        int32_t sx = u_fp >> 16;
        if (sx < 0) {
            sx = 0;
        } else if (sx > w_max) {
            sx = w_max;
        }
        uint16_t pix = row[sx];
        line_buf[x] = is_day ? pix : apply_night_be(pix);
        u_fp += step_fp;
    }
}

/**
 * @brief 微内核 2：第 1 / 第 2 阶偏心暗黑镜头消光筒壁（2px 共享几何 + 1x1 边界 + 1x1 Bayer 直出表）
 */
static void IRAM_ATTR __attribute__((noinline))
shade_baffle_ring_span(const render_frame_ctx_t *ctx, int y, int x0, int x1,
                       int ring_id, uint16_t *const line_buf)
{
    const int32_t cbx = (ring_id == 1) ? ctx->c1_x : ctx->c2_x;
    const int32_t cby = (ring_id == 1) ? ctx->c1_y : ctx->c2_y;
    const int32_t rb_q4 = (ring_id == 1) ? ctx->r1_q4 : ctx->r2_q4;
    const uint16_t *const inv_w = (ring_id == 1) ? s_baffle_inv_w1 : s_baffle_inv_w2;
    const uint32_t base_dark = (ring_id == 1) ? 4U : 6U;
    const uint32_t top_peak = (ring_id == 1) ? 26U : 22U;
    const int8_t *const bayer_row = s_bayer4[y & 3];
    const bool is_day = ctx->is_day;

    const int32_t dy = y - cby;
    const uint32_t dy2 = (uint32_t)(dy * dy);
    int x = x0;

    for (; x + 1 <= x1; x += 2) {
        int32_t dx = x - cbx;
        uint32_t sq_idx = (dy2 + (uint32_t)(dx * dx)) >> 5;
        if (sq_idx > 1023U) {
            sq_idx = 1023U;
        }
        int32_t d_in = (int32_t)s_sqrt_q4_lut[sq_idx] - rb_q4;
        if (d_in < 0) {
            d_in = 0;
        }
        uint32_t ang = fast_atan2_512(dy, dx);
        uint32_t prog = ((uint32_t)d_in * (uint32_t)inv_w[ang]) >> 12;
        uint32_t t255 = (prog >= 255U) ? 0U : (255U - prog);
        uint32_t ridge = (d_in < 28) ? (uint32_t)((28 - d_in) >> 1) : 0U;
        int32_t lum_b = (int32_t)calc_baffle_lum_base(ang, t255, base_dark, top_peak, ridge, is_day);

        line_buf[x]     = s_baffle_rgb565_be[lum_b + (int32_t)bayer_row[x & 3]];
        line_buf[x + 1] = s_baffle_rgb565_be[lum_b + (int32_t)bayer_row[(x + 1) & 3]];
    }
    if (x == x1) {
        int32_t dx = x - cbx;
        uint32_t sq_idx = (dy2 + (uint32_t)(dx * dx)) >> 5;
        if (sq_idx > 1023U) {
            sq_idx = 1023U;
        }
        int32_t d_in = (int32_t)s_sqrt_q4_lut[sq_idx] - rb_q4;
        if (d_in < 0) {
            d_in = 0;
        }
        uint32_t ang = fast_atan2_512(dy, dx);
        uint32_t prog = ((uint32_t)d_in * (uint32_t)inv_w[ang]) >> 12;
        uint32_t t255 = (prog >= 255U) ? 0U : (255U - prog);
        uint32_t ridge = (d_in < 28) ? (uint32_t)((28 - d_in) >> 1) : 0U;
        int32_t lum_b = (int32_t)calc_baffle_lum_base(ang, t255, base_dark, top_peak, ridge, is_day);
        line_buf[x] = s_baffle_rgb565_be[lum_b + (int32_t)bayer_row[x & 3]];
    }
}

/**
 * @brief 微内核 3A：第 3 阶深底暗环单段渲染（独立瘦核消除溢栈，2px 共享几何 + 天际线精准区分）
 */
static void IRAM_ATTR __attribute__((noinline))
render_deep_ring3_seg(const render_frame_ctx_t *ctx, int y, int sx0, int sx1,
                      int32_t bg_sy, uint16_t *const line_buf)
{
    const int8_t *const bayer_row = s_bayer4[y & 3];
    const bool use_skyline = ctx->bg_is_pan480;
    const bool is_day = ctx->is_day;
    const int32_t bg_u0_int = ctx->bg_u0_fp >> 16;
    const int32_t c0x = ctx->c0_x;
    const int32_t r0_q4 = ctx->r0_q4;
    const int32_t dy0 = y - ctx->c0_y;
    const uint32_t dy0_2 = (uint32_t)(dy0 * dy0);
    int x = sx0;

    for (; x + 1 <= sx1; x += 2) {
        bool sky0 = true;
        bool sky1 = true;
        if (use_skyline) {
            int32_t bx0 = clamp_i32(bg_u0_int + x, 0, PAN_COLOR_SIZE - 1);
            int32_t bx1 = (bx0 < PAN_COLOR_SIZE - 1) ? (bx0 + 1) : bx0;
            sky0 = (bg_sy < (int32_t)s_peak_sky_y[bx0]);
            sky1 = (bg_sy < (int32_t)s_peak_sky_y[bx1]);
            if (!sky0 && !sky1) {
                continue;
            }
        }
        int32_t dx0 = x - c0x;
        uint32_t sq_idx = (dy0_2 + (uint32_t)(dx0 * dx0)) >> 5;
        if (sq_idx > 1023U) {
            sq_idx = 1023U;
        }
        int32_t d_in = (int32_t)s_sqrt_q4_lut[sq_idx] - r0_q4;
        if (d_in < 0) {
            d_in = 0;
        }
        uint32_t ang = fast_atan2_512(dy0, dx0);
        uint32_t prog = ((uint32_t)d_in * (uint32_t)s_baffle_inv_w3[ang]) >> 12;
        uint32_t t255 = (prog >= 255U) ? 0U : (255U - prog);
        int32_t lum_b = (int32_t)calc_baffle_lum_base(ang, t255, 4U, 13U, 0U, is_day);
        if (sky0) {
            line_buf[x] = s_baffle_rgb565_be[lum_b + (int32_t)bayer_row[x & 3]];
        }
        if (sky1) {
            line_buf[x + 1] = s_baffle_rgb565_be[lum_b + (int32_t)bayer_row[(x + 1) & 3]];
        }
    }
    if (x == sx1) {
        if (!use_skyline || bg_sy < (int32_t)s_peak_sky_y[clamp_i32(bg_u0_int + x, 0, PAN_COLOR_SIZE - 1)]) {
            int32_t dx0 = x - c0x;
            uint32_t sq_idx = (dy0_2 + (uint32_t)(dx0 * dx0)) >> 5;
            if (sq_idx > 1023U) {
                sq_idx = 1023U;
            }
            int32_t d_in = (int32_t)s_sqrt_q4_lut[sq_idx] - r0_q4;
            if (d_in < 0) {
                d_in = 0;
            }
            uint32_t ang = fast_atan2_512(dy0, dx0);
            uint32_t prog = ((uint32_t)d_in * (uint32_t)s_baffle_inv_w3[ang]) >> 12;
            uint32_t t255 = (prog >= 255U) ? 0U : (255U - prog);
            int32_t lum_b = (int32_t)calc_baffle_lum_base(ang, t255, 4U, 13U, 0U, is_day);
            line_buf[x] = s_baffle_rgb565_be[lum_b + (int32_t)bayer_row[x & 3]];
        }
    }
}

/**
 * @brief 微内核 3B：底口 R0 内缘 11px 高空深影 AO 单段（独立瘦核，2px 共享 sh）
 */
static void IRAM_ATTR __attribute__((noinline))
apply_r0_sky_ao_seg(const render_frame_ctx_t *ctx, int y, int sx0, int sx1,
                    int32_t bg_sy, uint16_t *const line_buf)
{
    const bool use_skyline = ctx->bg_is_pan480;
    const int32_t bg_u0_int = ctx->bg_u0_fp >> 16;
    const int32_t c0x = ctx->c0_x;
    const int32_t r0_q4 = ctx->r0_q4;
    const int32_t dy0 = y - ctx->c0_y;
    const uint32_t dy0_2 = (uint32_t)(dy0 * dy0);
    int x = sx0;

    for (; x + 1 <= sx1; x += 2) {
        bool sky0 = true;
        bool sky1 = true;
        if (use_skyline) {
            int32_t bx0 = clamp_i32(bg_u0_int + x, 0, PAN_COLOR_SIZE - 1);
            int32_t bx1 = (bx0 < PAN_COLOR_SIZE - 1) ? (bx0 + 1) : bx0;
            sky0 = (bg_sy < (int32_t)s_peak_sky_y[bx0]);
            sky1 = (bg_sy < (int32_t)s_peak_sky_y[bx1]);
            if (!sky0 && !sky1) {
                continue;
            }
        }
        int32_t dx0 = x - c0x;
        uint32_t sq_idx = (dy0_2 + (uint32_t)(dx0 * dx0)) >> 5;
        if (sq_idx > 1023U) {
            sq_idx = 1023U;
        }
        int32_t rem_q4 = r0_q4 - (int32_t)s_sqrt_q4_lut[sq_idx];
        if (rem_q4 >= 176) {
            continue;
        }
        if (rem_q4 < 0) {
            rem_q4 = 0;
        }
        uint32_t k = (uint32_t)(176 - rem_q4) >> 4;
        uint32_t sh = 32U - ((k * k * 17U) >> 7);
        if (sh < 32U) {
            if (sky0) {
                uint16_t bg = bswap16_fast(line_buf[x]);
                line_buf[x] = bswap16_fast(RGB565_PACK(((RGB565_SPREAD(bg) * sh) >> 5) & 0x07E0F81FU));
            }
            if (sky1) {
                uint16_t bg = bswap16_fast(line_buf[x + 1]);
                line_buf[x + 1] = bswap16_fast(RGB565_PACK(((RGB565_SPREAD(bg) * sh) >> 5) & 0x07E0F81FU));
            }
        }
    }
    if (x == sx1) {
        if (!use_skyline || bg_sy < (int32_t)s_peak_sky_y[clamp_i32(bg_u0_int + x, 0, PAN_COLOR_SIZE - 1)]) {
            int32_t dx0 = x - c0x;
            uint32_t sq_idx = (dy0_2 + (uint32_t)(dx0 * dx0)) >> 5;
            if (sq_idx > 1023U) {
                sq_idx = 1023U;
            }
            int32_t rem_q4 = r0_q4 - (int32_t)s_sqrt_q4_lut[sq_idx];
            if (rem_q4 < 176) {
                if (rem_q4 < 0) {
                    rem_q4 = 0;
                }
                uint32_t k = (uint32_t)(176 - rem_q4) >> 4;
                uint32_t sh = 32U - ((k * k * 17U) >> 7);
                if (sh < 32U) {
                    uint16_t bg = bswap16_fast(line_buf[x]);
                    line_buf[x] = bswap16_fast(RGB565_PACK(((RGB565_SPREAD(bg) * sh) >> 5) & 0x07E0F81FU));
                }
            }
        }
    }
}

/**
 * @brief 微内核 3C：第 2 阶 R2 内缘 7px 嵌入接触微影单段（独立瘦核，2px 共享 sh）
 */
static void IRAM_ATTR __attribute__((noinline))
apply_r2_contact_ao_seg(const render_frame_ctx_t *ctx, int y, int sx0, int sx1, uint16_t *const line_buf)
{
    const int32_t c2x = ctx->c2_x;
    const int32_t r2_q4 = ctx->r2_q4;
    const int32_t dy2 = y - ctx->c2_y;
    const uint32_t dy2_2 = (uint32_t)(dy2 * dy2);
    int x = sx0;

    for (; x + 1 <= sx1; x += 2) {
        int32_t dx2 = x - c2x;
        uint32_t sq_idx = (dy2_2 + (uint32_t)(dx2 * dx2)) >> 5;
        if (sq_idx > 1023U) {
            sq_idx = 1023U;
        }
        int32_t rem_q4 = r2_q4 - (int32_t)s_sqrt_q4_lut[sq_idx];
        if (rem_q4 >= 112) {
            continue;
        }
        if (rem_q4 < 0) {
            rem_q4 = 0;
        }
        uint32_t k = (uint32_t)(112 - rem_q4) >> 4;
        uint32_t sh = 32U - ((k * k * 12U) >> 6);
        if (sh < 32U) {
            uint16_t bg0 = bswap16_fast(line_buf[x]);
            uint16_t bg1 = bswap16_fast(line_buf[x + 1]);
            line_buf[x]     = bswap16_fast(RGB565_PACK(((RGB565_SPREAD(bg0) * sh) >> 5) & 0x07E0F81FU));
            line_buf[x + 1] = bswap16_fast(RGB565_PACK(((RGB565_SPREAD(bg1) * sh) >> 5) & 0x07E0F81FU));
        }
    }
    if (x == sx1) {
        int32_t dx2 = x - c2x;
        uint32_t sq_idx = (dy2_2 + (uint32_t)(dx2 * dx2)) >> 5;
        if (sq_idx > 1023U) {
            sq_idx = 1023U;
        }
        int32_t rem_q4 = r2_q4 - (int32_t)s_sqrt_q4_lut[sq_idx];
        if (rem_q4 < 112) {
            if (rem_q4 < 0) {
                rem_q4 = 0;
            }
            uint32_t k = (uint32_t)(112 - rem_q4) >> 4;
            uint32_t sh = 32U - ((k * k * 12U) >> 6);
            if (sh < 32U) {
                uint16_t bg = bswap16_fast(line_buf[x]);
                line_buf[x] = bswap16_fast(RGB565_PACK(((RGB565_SPREAD(bg) * sh) >> 5) & 0x07E0F81FU));
            }
        }
    }
}

/**
 * @brief 微内核 3 调度：下半圆 bg_sy >= s_peak_sky_ymax O(1) 整行跳过第 3 阶环与 R0 AO！
 */
static void IRAM_ATTR __attribute__((noinline))
render_deep_baffle_and_ao(const render_frame_ctx_t *ctx, int y,
                          int r2_x0, int r2_x1, bool has_r0, int r0_x0, int r0_x1,
                          uint16_t *const line_buf)
{
    const int32_t bg_sy = clamp_i32((ctx->bg_v0_fp + y * ctx->bg_step_fp) >> 16, 0, ctx->bg_h_max);
    const bool may_have_sky = (!ctx->bg_is_pan480) || (bg_sy < s_peak_sky_ymax);

    if (may_have_sky) {
        /* A. R0 外、R2 内左右翼第 3 阶深黑消光壁 */
        if (!has_r0) {
            render_deep_ring3_seg(ctx, y, r2_x0, r2_x1, bg_sy, line_buf);
        } else {
            if (r2_x0 < r0_x0) {
                render_deep_ring3_seg(ctx, y, r2_x0, r0_x0 - 1, bg_sy, line_buf);
            }
            if (r0_x1 < r2_x1) {
                render_deep_ring3_seg(ctx, y, r0_x1 + 1, r2_x1, bg_sy, line_buf);
            }
            /* B. 底口 R0 内缘 11px 高空深影 AO */
            int ao_x0 = 0, ao_x1 = -1;
            bool has_inner_ao = compute_circle_span(y, ctx->c0_x, ctx->c0_y, ctx->r0_ao_sq,
                                                    r0_x0, r0_x1, &ao_x0, &ao_x1);
            if (!has_inner_ao) {
                apply_r0_sky_ao_seg(ctx, y, r0_x0, r0_x1, bg_sy, line_buf);
            } else {
                if (r0_x0 < ao_x0) {
                    apply_r0_sky_ao_seg(ctx, y, r0_x0, ao_x0 - 1, bg_sy, line_buf);
                }
                if (ao_x1 < r0_x1) {
                    apply_r0_sky_ao_seg(ctx, y, ao_x1 + 1, r0_x1, bg_sy, line_buf);
                }
            }
        }
    }

    /* C. 第 2 阶 R2 内缘 7px 嵌入接触微影 */
    int r2i_x0 = 0, r2i_x1 = -1;
    bool has_r2i = compute_circle_span(y, ctx->c2_x, ctx->c2_y, ctx->r2_ao_sq,
                                       r2_x0, r2_x1, &r2i_x0, &r2i_x1);
    if (!has_r2i) {
        apply_r2_contact_ao_seg(ctx, y, r2_x0, r2_x1, line_buf);
    } else {
        if (r2_x0 < r2i_x0) {
            apply_r2_contact_ao_seg(ctx, y, r2_x0, r2i_x0 - 1, line_buf);
        }
        if (r2i_x1 < r2_x1) {
            apply_r2_contact_ao_seg(ctx, y, r2i_x1 + 1, r2_x1, line_buf);
        }
    }
}

static inline uint32_t wrap_cloud_u(int32_t u_int, int32_t cw, uint32_t mask_x, bool pow2_w)
{
    if (__builtin_expect(pow2_w, 1)) {
        return (uint32_t)u_int & mask_x;
    }
    while (u_int < 0) {
        u_int += cw;
    }
    while (u_int >= cw) {
        u_int -= cw;
    }
    return (uint32_t)u_int;
}

/**
 * @brief 微内核 4A：中景实拍流云中央无羽化 1:1 极速单流连续指针核（仅 4 寄存器、0 溢栈、0 取模！）
 */
static void IRAM_ATTR __attribute__((noinline))
blend_cloud_core_1to1_seg(const uint32_t *src, uint16_t *dst, int count)
{
    const uint8_t *const a5_lut = s_cloud_a5_lut;
    for (int i = 0; i < count; i++) {
        uint32_t p = src[i];
        uint32_t a5 = a5_lut[p >> 16];
        if (a5 == 0U) {
            continue;
        }
        uint16_t fg_le = (uint16_t)p;
        if (a5 >= 32U) {
            dst[i] = bswap16_fast(fg_le);
        } else {
            uint16_t bg_le = bswap16_fast(dst[i]);
            uint32_t res = ((RGB565_SPREAD(bg_le) * (32U - a5) + RGB565_SPREAD(fg_le) * a5) >> 5) & 0x07E0F81FU;
            dst[i] = bswap16_fast(RGB565_PACK(res));
        }
    }
}

/**
 * @brief 微内核 4B：中景实拍流云靠 R1=170 左右 22px 宽柔径向羽化段（独立瘦核不污染主核寄存器）
 */
static void IRAM_ATTR __attribute__((noinline))
blend_cloud_feather_seg(const render_frame_ctx_t *ctx, int y, int sx0, int sx1,
                        const uint32_t *packed_row, uint16_t *const line_buf)
{
    const uint8_t *const a5_lut = s_cloud_a5_lut;
    const int32_t cw = ctx->cloud_w;
    const uint32_t mask_x = ctx->cloud_mask_x;
    const bool pow2_w = ctx->cloud_pow2_w;
    const int32_t du = ctx->cloud_du_fp;
    const int32_t c1x = ctx->c1_x;
    const int32_t r1_q4 = ctx->r1_q4;
    const int32_t dy1 = y - ctx->c1_y;
    const uint32_t dy1_2 = (uint32_t)(dy1 * dy1);
    int32_t u_fp = ctx->cloud_u0_fp + sx0 * du;

    for (int x = sx0; x <= sx1; x++) {
        uint32_t ui = wrap_cloud_u(u_fp >> 16, cw, mask_x, pow2_w);
        u_fp += du;
        uint32_t p = packed_row[ui];
        uint32_t a5 = a5_lut[p >> 16];
        if (a5 == 0U) {
            continue;
        }
        int32_t dx1 = x - c1x;
        uint32_t sq_idx = (dy1_2 + (uint32_t)(dx1 * dx1)) >> 5;
        if (sq_idx > 1023U) {
            sq_idx = 1023U;
        }
        int32_t dist_in = (r1_q4 - (int32_t)s_sqrt_q4_lut[sq_idx]) >> 4;
        if (dist_in < 0) {
            dist_in = 0;
        } else if (dist_in > 23) {
            dist_in = 23;
        }
        a5 = (a5 * s_cloud_r1_alpha_q5[dist_in]) >> 5;
        if (a5 == 0U) {
            continue;
        }
        uint16_t fg_le = (uint16_t)p;
        uint32_t fg_sp = ((RGB565_SPREAD(fg_le) * s_cloud_r1_shade_q5[dist_in]) >> 5) & 0x07E0F81FU;
        uint16_t bg_le = bswap16_fast(line_buf[x]);
        uint32_t res = ((RGB565_SPREAD(bg_le) * (32U - a5) + fg_sp * a5) >> 5) & 0x07E0F81FU;
        line_buf[x] = bswap16_fast(RGB565_PACK(res));
    }
}

/**
 * @brief 微内核 4C：中景实拍流云缩放过渡/夜间/v1 兜底冷函数（不污染日间 1:1 寄存器）
 */
static void IRAM_ATTR __attribute__((noinline))
blend_cloud_general_row(const render_frame_ctx_t *ctx, int y, int x0, int x1,
                        int fx0, int fx1, bool need_feather, uint32_t row_off, uint16_t *const line_buf)
{
    const uint8_t *const a5_lut = s_cloud_a5_lut;
    const uint8_t *const alpha_row = &ctx->cloud_alpha[row_off];
    const uint16_t *const be_row = ctx->cloud_has_color ? &ctx->cloud_rgb565[row_off] : NULL;
    const uint32_t *const pk_row = ctx->cloud_packed ? &ctx->cloud_packed[row_off] : NULL;
    const int32_t cw = ctx->cloud_w;
    const uint32_t mask_x = ctx->cloud_mask_x;
    const bool pow2_w = ctx->cloud_pow2_w;
    const int32_t du = ctx->cloud_du_fp;
    const uint32_t fb_sp = ctx->cloud_fallback_sp;
    const bool is_day = ctx->is_day;
    const int32_t dy1 = y - ctx->c1_y;
    const uint32_t dy1_2 = (uint32_t)(dy1 * dy1);
    int32_t u_fp = ctx->cloud_u0_fp + x0 * du;

    for (int x = x0; x <= x1; x++) {
        uint32_t ui = wrap_cloud_u(u_fp >> 16, cw, mask_x, pow2_w);
        u_fp += du;
        uint32_t a5 = (pk_row != NULL) ? a5_lut[pk_row[ui] >> 16] : a5_lut[alpha_row[ui]];
        if (a5 == 0U) {
            continue;
        }
        if (need_feather && (x < fx0 || x > fx1)) {
            int32_t dx1 = x - ctx->c1_x;
            uint32_t sq_idx = (dy1_2 + (uint32_t)(dx1 * dx1)) >> 5;
            if (sq_idx > 1023U) {
                sq_idx = 1023U;
            }
            int32_t dist_in = (ctx->r1_q4 - (int32_t)s_sqrt_q4_lut[sq_idx]) >> 4;
            if (dist_in < 0) {
                dist_in = 0;
            } else if (dist_in > 23) {
                dist_in = 23;
            }
            a5 = (a5 * s_cloud_r1_alpha_q5[dist_in]) >> 5;
            if (a5 == 0U) {
                continue;
            }
        }
        uint32_t fg_sp;
        if (pk_row != NULL) {
            uint16_t fg = (uint16_t)pk_row[ui];
            if (!is_day) {
                fg = s_night_r_lut[fg >> 11] | s_night_g_lut[(fg >> 5) & 0x3FU] | s_night_b_lut[fg & 0x1FU];
            }
            fg_sp = RGB565_SPREAD(fg);
        } else if (be_row != NULL) {
            uint16_t fg = bswap16_fast(be_row[ui]);
            if (!is_day) {
                fg = s_night_r_lut[fg >> 11] | s_night_g_lut[(fg >> 5) & 0x3FU] | s_night_b_lut[fg & 0x1FU];
            }
            fg_sp = RGB565_SPREAD(fg);
        } else {
            fg_sp = fb_sp;
        }
        uint16_t bg_le = bswap16_fast(line_buf[x]);
        uint32_t res = ((RGB565_SPREAD(bg_le) * (32U - a5) + fg_sp * a5) >> 5) & 0x07E0F81FU;
        line_buf[x] = bswap16_fast(RGB565_PACK(res));
    }
}

/**
 * @brief 微内核 4 调度：将 [x0, x1] 拆成左羽化 + 中央单流无取模 1:1 极速双段 + 右羽化
 */
static void IRAM_ATTR __attribute__((noinline))
blend_v3_cloud_row(const render_frame_ctx_t *ctx, int y, int x0, int x1, uint16_t *const line_buf)
{
    const int32_t cv = (ctx->cloud_v0_fp + y * ctx->cloud_dv_fp) >> 16;
    if (cv < 0 || cv > ctx->cloud_h_max) {
        return;
    }
    if (cv < MAX_CLOUD_H_LUT && s_cloud_row_max_a[cv] <= 4U) {
        return;
    }

    int fx0 = x0;
    int fx1 = x1;
    bool need_feather = ctx->baffle_visible;
    if (need_feather) {
        if (!compute_circle_span(y, ctx->c1_x, ctx->c1_y, ctx->r1_feather_sq, x0, x1, &fx0, &fx1)) {
            fx0 = x1 + 1;
            fx1 = x0 - 1;
        }
    }

    const int32_t cw = ctx->cloud_w;
    const uint32_t row_off = (uint32_t)cv * (uint32_t)cw;

    if (__builtin_expect(ctx->is_day && ctx->cloud_packed != NULL &&
                         ctx->cloud_du_fp == 65536 && ctx->cloud_pow2_w, 1)) {
        const uint32_t *const pk_row = &ctx->cloud_packed[row_off];
        if (!need_feather || fx0 > fx1) {
            if (need_feather) {
                blend_cloud_feather_seg(ctx, y, x0, x1, pk_row, line_buf);
                return;
            }
            fx0 = x0;
            fx1 = x1;
        } else {
            if (x0 < fx0) {
                blend_cloud_feather_seg(ctx, y, x0, fx0 - 1, pk_row, line_buf);
            }
            if (fx1 < x1) {
                blend_cloud_feather_seg(ctx, y, fx1 + 1, x1, pk_row, line_buf);
            }
        }
        /* 中央无羽化段按 512 周期边界最多拆 2 段连续指针，彻底 0 取模 0 羽化分支！ */
        int rem = fx1 - fx0 + 1;
        if (rem > 0) {
            uint32_t u_start = (uint32_t)((ctx->cloud_u0_fp >> 16) + fx0) & ctx->cloud_mask_x;
            int first_len = cw - (int)u_start;
            if (first_len >= rem) {
                blend_cloud_core_1to1_seg(&pk_row[u_start], &line_buf[fx0], rem);
            } else {
                blend_cloud_core_1to1_seg(&pk_row[u_start], &line_buf[fx0], first_len);
                int left = rem - first_len;
                int dst_off = fx0 + first_len;
                while (left > 0) {
                    int chunk = (left > cw) ? cw : left;
                    blend_cloud_core_1to1_seg(pk_row, &line_buf[dst_off], chunk);
                    dst_off += chunk;
                    left -= chunk;
                }
            }
        }
        return;
    }

    blend_cloud_general_row(ctx, y, x0, x1, fx0, fx1, need_feather, row_off, line_buf);
}

/* 单像素近景抗锯齿边缘混合内联辅助（仅占近景有效像素 <3%） */
static inline void blend_fg_edge_px(uint16_t *dst_px, uint16_t fg_be, uint32_t a)
{
    if (a == 0U) {
        return;
    }
    if (a >= 250U) {
        *dst_px = fg_be;
        return;
    }
    uint32_t a5 = (a + 4U) >> 3;
    if (a5 == 0U) {
        return;
    }
    if (a5 >= 32U) {
        *dst_px = fg_be;
        return;
    }
    uint16_t fg = bswap16_fast(fg_be);
    uint16_t bg = bswap16_fast(*dst_px);
    uint32_t res = ((RGB565_SPREAD(bg) * (32U - a5) + RGB565_SPREAD(fg) * a5) >> 5) & 0x07E0F81FU;
    *dst_px = bswap16_fast(RGB565_PACK(res));
}

/**
 * @brief 微内核 5A：近景 1:1 日间稳态极速核（4px 对齐块：全透 1 周期跳 4px / 全实心直拷 4px，0 溢栈！）
 */
static void IRAM_ATTR __attribute__((noinline))
blend_fg_row_1to1_day(const uint8_t *pa, const uint16_t *pc, uint16_t *dst, int count)
{
    /* 先走齐 pa 4 字节对齐边界（最多 3 像素） */
    while (count > 0 && (((uintptr_t)pa) & 3U) != 0U) {
        blend_fg_edge_px(dst, *pc++, *pa++);
        dst++;
        count--;
    }

    /* 主循环：32-bit 一次判定 4 像素全透明或全实心（命中率 >97%） */
    while (count >= 4) {
        uint32_t a4 = *(const uint32_t *)pa;
        if (a4 == 0U) {
            /* V 字豁口纯透明：1 条指令跳过 4 像素！ */
            pa += 4;
            pc += 4;
            dst += 4;
            count -= 4;
            continue;
        }
        if ((a4 & 0xFCFCFCFCU) == 0xFCFCFCFCU) {
            /* 实心山体（4 像素全 >=252）：0 次 bswap16 直接拷贝 4 像素！ */
            dst[0] = pc[0];
            dst[1] = pc[1];
            dst[2] = pc[2];
            dst[3] = pc[3];
            pa += 4;
            pc += 4;
            dst += 4;
            count -= 4;
            continue;
        }
        blend_fg_edge_px(&dst[0], pc[0], a4 & 0xFFU);
        blend_fg_edge_px(&dst[1], pc[1], (a4 >> 8) & 0xFFU);
        blend_fg_edge_px(&dst[2], pc[2], (a4 >> 16) & 0xFFU);
        blend_fg_edge_px(&dst[3], pc[3], a4 >> 24);
        pa += 4;
        pc += 4;
        dst += 4;
        count -= 4;
    }

    while (count > 0) {
        blend_fg_edge_px(dst, *pc++, *pa++);
        dst++;
        count--;
    }
}

/**
 * @brief 微内核 5B：近景推镜退场缩放/淡出或夜间冷核（独立不污染日间 1:1 寄存器）
 */
static void IRAM_ATTR __attribute__((noinline))
blend_fg_row_scaled(const render_frame_ctx_t *ctx, int x0, int x1,
                    const uint8_t *a_row, const uint16_t *c_row, uint16_t *const line_buf)
{
    const int32_t step_fp = ctx->fg_step_fp;
    const int32_t fw_max = ctx->fg_w_max;
    const uint32_t vis_q5 = ctx->fg_vis_q5;
    const bool is_day = ctx->is_day;
    int32_t u_fp = ctx->fg_u0_fp + x0 * step_fp;

    for (int x = x0; x <= x1; x++) {
        int32_t fx = u_fp >> 16;
        u_fp += step_fp;
        if ((uint32_t)fx > (uint32_t)fw_max) {
            continue;
        }
        uint32_t a = a_row[fx];
        if (a == 0U) {
            continue;
        }
        uint32_t a5 = ((a * vis_q5) + 128U) >> 8;
        if (a5 == 0U) {
            continue;
        }
        uint16_t fg_be = c_row[fx];
        if (!is_day) {
            fg_be = apply_night_be(fg_be);
        }
        if (a5 >= 32U) {
            line_buf[x] = fg_be;
        } else {
            uint16_t fg = bswap16_fast(fg_be);
            uint16_t bg = bswap16_fast(line_buf[x]);
            uint32_t res = ((RGB565_SPREAD(bg) * (32U - a5) + RGB565_SPREAD(fg) * a5) >> 5) & 0x07E0F81FU;
            line_buf[x] = bswap16_fast(RGB565_PACK(res));
        }
    }
}

/**
 * @brief 微内核 5C：谷底 ~20% 实时同源流动暖白轻雾前溢衔接（独立瘦核 + 单流云图 + 2px 共享雾权）
 */
static void IRAM_ATTR __attribute__((noinline))
blend_valley_mist_row(const render_frame_ctx_t *ctx, int y, int x0, int x1,
                      const uint8_t *fg_a_row, uint16_t *const line_buf)
{
    uint32_t vw_q5 = s_valley_y_q5[y - VALLEY_Y0];
    if (vw_q5 == 0U) {
        return;
    }
    int32_t cv = (ctx->cloud_v0_fp + y * ctx->cloud_dv_fp) >> 16;
    if (cv < 0 || cv > ctx->cloud_h_max) {
        return;
    }

    const uint32_t c_row_off = (uint32_t)cv * (uint32_t)ctx->cloud_w;
    const uint32_t *const pk_row = (ctx->is_day && ctx->cloud_packed != NULL)
                                       ? &ctx->cloud_packed[c_row_off] : NULL;
    const uint8_t *const cl_a_row = (pk_row == NULL) ? &ctx->cloud_alpha[c_row_off] : NULL;
    const uint32_t mist_scale = (vw_q5 * ctx->valley_mist_q8) >> 8;
    const int32_t du_c = ctx->cloud_du_fp << 1;
    const uint32_t mask_c = ctx->cloud_mask_x;
    const bool pow2_c = ctx->cloud_pow2_w;
    const int32_t fw_max = ctx->fg_w_max;
    const int32_t fx_off = ctx->fg_u0_fp >> 16;
    const uint32_t warm_sp = ctx->is_day
                                 ? RGB565_SPREAD(RGB565_LE(240, 236, 230))
                                 : RGB565_SPREAD(RGB565_LE(128, 154, 192));

    /* 仅扫全景谷底中央有效带，2px 共享单流云采样与低频雾权，彻底消除整行三流 PSRAM 争抢 */
    int sx0 = x0;
    int sx1 = x1;
    if (ctx->fg_step_fp == 65536) {
        if (fx_off + sx0 < 0) {
            sx0 = -fx_off;
        }
        if (fx_off + sx1 > fw_max) {
            sx1 = fw_max - fx_off;
        }
    }
    if (sx0 > sx1) {
        return;
    }

    int32_t u_c_fp = ctx->cloud_u0_fp + sx0 * ctx->cloud_du_fp;
    int x = sx0;
    for (; x + 1 <= sx1; x += 2) {
        int32_t fx = fx_off + x;
        uint32_t fa0 = fg_a_row[fx];
        uint32_t fa1 = fg_a_row[fx + 1];
        if ((fa0 | fa1) <= 28U) {
            u_c_fp += du_c;
            continue;
        }
        uint32_t ui = wrap_cloud_u(u_c_fp >> 16, ctx->cloud_w, mask_c, pow2_c);
        u_c_fp += du_c;
        uint32_t ca, sp;
        if (pk_row != NULL) {
            uint32_t p = pk_row[ui];
            ca = p >> 16;
            sp = RGB565_SPREAD((uint16_t)p);
        } else {
            ca = cl_a_row[ui];
            sp = warm_sp;
        }
        if (ca <= 18U) {
            continue;
        }
        uint32_t w = (mist_scale * (uint32_t)s_valley_x_q5[x]) >> 5;
        uint32_t a5 = (ca * w * 7U) >> 13;
        if (a5 > 7U) {
            a5 = 7U;
        }
        if (a5 > 0U) {
            uint32_t inv_a = 32U - a5;
            uint32_t sp_term = sp * a5;
            if (fa0 > 28U) {
                uint16_t bg0 = bswap16_fast(line_buf[x]);
                line_buf[x] = bswap16_fast(RGB565_PACK(((RGB565_SPREAD(bg0) * inv_a + sp_term) >> 5) & 0x07E0F81FU));
            }
            if (fa1 > 28U) {
                uint16_t bg1 = bswap16_fast(line_buf[x + 1]);
                line_buf[x + 1] = bswap16_fast(RGB565_PACK(((RGB565_SPREAD(bg1) * inv_a + sp_term) >> 5) & 0x07E0F81FU));
            }
        }
    }
}

/**
 * @brief 微内核 5 调度：近景昆布冰川 V 型峡谷 + 谷底 ~20% 流动晨雾前溢衔接
 */
static void IRAM_ATTR __attribute__((noinline))
blend_v3_fg_row(const render_frame_ctx_t *ctx, int y, int x0, int x1, uint16_t *const line_buf)
{
    const int32_t step_fp = ctx->fg_step_fp;
    const int32_t fy = (ctx->fg_v0_fp + y * step_fp) >> 16;
    if (fy < 0 || fy > ctx->fg_h_max) {
        return;
    }
    if (fy < MAX_FG_H_LUT && s_fg_row_max_a[fy] <= 2U) {
        return;
    }

    const uint32_t row_off = (uint32_t)fy * (uint32_t)ctx->fg_w;
    const uint8_t *const a_row = &ctx->fg_alpha[row_off];
    const uint16_t *const c_row = &ctx->fg_rgb565[row_off];

    if (__builtin_expect(ctx->is_day && step_fp == 65536 && ctx->fg_vis_q5 >= 32U, 1)) {
        const int32_t fx_off = ctx->fg_u0_fp >> 16;
        int sx0 = x0;
        int sx1 = x1;
        if (fx_off + sx0 < 0) {
            sx0 = -fx_off;
        }
        if (fx_off + sx1 > ctx->fg_w_max) {
            sx1 = ctx->fg_w_max - fx_off;
        }
        if (sx0 <= sx1) {
            blend_fg_row_1to1_day(&a_row[fx_off + sx0], &c_row[fx_off + sx0],
                                  &line_buf[sx0], sx1 - sx0 + 1);
        }
    } else {
        blend_fg_row_scaled(ctx, x0, x1, a_row, c_row, line_buf);
    }

    if (ctx->valley_mist_q8 > 8U && ctx->cloud_enabled &&
        ctx->fg_step_fp == 65536 && y >= VALLEY_Y0 && y <= VALLEY_Y1) {
        blend_valley_mist_row(ctx, y, x0, x1, a_row, line_buf);
    }
}

/**
 * @brief 微内核 6：外缘 14px 窄带（R ∈ [164..178]）高次纯黑收边（2px 共享 keep5，零冗余暗色乘法！）
 *
 * 最外 2px（R > 178）已直接 32-bit 填纯黑 #030508，中央 R < 164 占 83% 面积零触碰。
 */
static void IRAM_ATTR __attribute__((noinline))
apply_outer_black_fade_row(int y, int bx0, int bx1, uint16_t *const line_buf)
{
    const int in_x0 = s_outer_fade_xmin[y];
    const int in_x1 = s_outer_fade_xmax[y];

    int seg_s[2], seg_e[2], seg_n = 0;
    if (in_x0 > in_x1) {
        seg_s[0] = bx0;
        seg_e[0] = bx1;
        seg_n = 1;
    } else {
        if (bx0 < in_x0) {
            seg_s[seg_n] = bx0;
            seg_e[seg_n] = in_x0 - 1;
            seg_n++;
        }
        if (in_x1 < bx1) {
            seg_s[seg_n] = in_x1 + 1;
            seg_e[seg_n] = bx1;
            seg_n++;
        }
    }
    if (seg_n == 0) {
        return;
    }

    const int32_t dy2 = (y << 1) - 359;
    const uint32_t dy2_sq = (uint32_t)(dy2 * dy2);
    const uint16_t dark_be = bswap16_fast(RGB565_LE(3, 5, 8));

    for (int s = 0; s < seg_n; s++) {
        int x = seg_s[s];
        int xe = seg_e[s];
        for (; x + 1 <= xe; x += 2) {
            int32_t dx2 = (x << 1) - 359;
            uint32_t sq_idx = (dy2_sq + (uint32_t)(dx2 * dx2)) >> 7;
            if (sq_idx > 1023U) {
                sq_idx = 1023U;
            }
            int32_t d_q4 = (int32_t)s_sqrt_q4_lut[sq_idx] - (164 * 16);
            if (d_q4 <= 0) {
                continue;
            }
            if (d_q4 >= 224) {
                line_buf[x]     = dark_be;
                line_buf[x + 1] = dark_be;
                continue;
            }
            uint32_t keep5 = s_edge_fade_q5[d_q4];
            if (keep5 >= 32U) {
                continue;
            }
            if (keep5 == 0U) {
                line_buf[x]     = dark_be;
                line_buf[x + 1] = dark_be;
            } else {
                uint16_t bg0 = bswap16_fast(line_buf[x]);
                uint16_t bg1 = bswap16_fast(line_buf[x + 1]);
                line_buf[x]     = bswap16_fast(RGB565_PACK(((RGB565_SPREAD(bg0) * keep5) >> 5) & 0x07E0F81FU));
                line_buf[x + 1] = bswap16_fast(RGB565_PACK(((RGB565_SPREAD(bg1) * keep5) >> 5) & 0x07E0F81FU));
            }
        }
        if (x == xe) {
            int32_t dx2 = (x << 1) - 359;
            uint32_t sq_idx = (dy2_sq + (uint32_t)(dx2 * dx2)) >> 7;
            if (sq_idx > 1023U) {
                sq_idx = 1023U;
            }
            int32_t d_q4 = (int32_t)s_sqrt_q4_lut[sq_idx] - (164 * 16);
            if (d_q4 > 0) {
                uint32_t keep5 = (d_q4 >= 224) ? 0U : s_edge_fade_q5[d_q4];
                if (keep5 == 0U) {
                    line_buf[x] = dark_be;
                } else if (keep5 < 32U) {
                    uint16_t bg = bswap16_fast(line_buf[x]);
                    line_buf[x] = bswap16_fast(RGB565_PACK(((RGB565_SPREAD(bg) * keep5) >> 5) & 0x07E0F81FU));
                }
            }
        }
    }
}

/**
 * @brief 单行 5 层穿插合成主管道（最外 2px 直接 32-bit 填黑跳过重复绘，行末突发 memcpy 写回 PSRAM）
 */
static void IRAM_ATTR __attribute__((noinline))
render_single_row(const render_frame_ctx_t *ctx, int y, uint16_t *const line_buf)
{
    const int xmin = s_circle_xmin[y];
    const int xmax = s_circle_xmax[y];
    if (xmin > xmax) {
        return;
    }

    const uint16_t dark_be = bswap16_fast(RGB565_LE(3, 5, 8));
    const int bx0 = s_outer_black_xmin[y];
    const int bx1 = s_outer_black_xmax[y];
    if (bx0 > bx1) {
        /* 极顶/极底 2 行全部落入纯黑物理收边，直接 32-bit 填黑并回写 PSRAM */
        fill_line_be(line_buf, xmin, xmax, dark_be);
        memcpy(&ctx->fb_be[y * FB_W + xmin], &line_buf[xmin],
               (size_t)(xmax - xmin + 1) * sizeof(uint16_t));
        return;
    }
    if (xmin < bx0) {
        fill_line_be(line_buf, xmin, bx0 - 1, dark_be);
    }
    if (bx1 < xmax) {
        fill_line_be(line_buf, bx1 + 1, xmax, dark_be);
    }

    if (!ctx->baffle_visible) {
        render_bg_span(ctx, y, bx0, bx1, line_buf);
        if (ctx->cloud_enabled) {
            blend_v3_cloud_row(ctx, y, bx0, bx1, line_buf);
        }
        if (ctx->fg_enabled) {
            blend_v3_fg_row(ctx, y, bx0, bx1, line_buf);
        }
        apply_outer_black_fade_row(y, bx0, bx1, line_buf);
        memcpy(&ctx->fb_be[y * FB_W + xmin], &line_buf[xmin],
               (size_t)(xmax - xmin + 1) * sizeof(uint16_t));
        return;
    }

    /* 1. O(1) 切分 3 道偏心消光圆水平区间（均严格裁剪至 [bx0, bx1] 跳过最外 2px 纯黑区） */
    int r1_x0 = 0, r1_x1 = -1;
    int r2_x0 = 0, r2_x1 = -1;
    int r0_x0 = 0, r0_x1 = -1;
    bool has_r1 = compute_circle_span(y, ctx->c1_x, ctx->c1_y, ctx->r1_sq, bx0, bx1, &r1_x0, &r1_x1);
    bool has_r2 = has_r1 && compute_circle_span(y, ctx->c2_x, ctx->c2_y, ctx->r2_sq, r1_x0, r1_x1, &r2_x0, &r2_x1);
    bool has_r0 = has_r2 && compute_circle_span(y, ctx->c0_x, ctx->c0_y, ctx->r0_sq, r2_x0, r2_x1, &r0_x0, &r0_x1);

    /* 2. 远景哈苏珠峰（裁于 R2=160 内）+ 第 3 阶深底暗环（高空）+ 第 2/1 阶偏心暗黑消光壁 */
    if (!has_r1) {
        shade_baffle_ring_span(ctx, y, bx0, bx1, 1, line_buf);
    } else {
        if (bx0 < r1_x0) {
            shade_baffle_ring_span(ctx, y, bx0, r1_x0 - 1, 1, line_buf);
        }
        if (!has_r2) {
            shade_baffle_ring_span(ctx, y, r1_x0, r1_x1, 2, line_buf);
        } else {
            if (r1_x0 < r2_x0) {
                shade_baffle_ring_span(ctx, y, r1_x0, r2_x0 - 1, 2, line_buf);
            }
            render_bg_span(ctx, y, r2_x0, r2_x1, line_buf);
            render_deep_baffle_and_ao(ctx, y, r2_x0, r2_x1, has_r0, r0_x0, r0_x1, line_buf);
            if (r2_x1 < r1_x1) {
                shade_baffle_ring_span(ctx, y, r2_x1 + 1, r1_x1, 2, line_buf);
            }
        }
        if (r1_x1 < bx1) {
            shade_baffle_ring_span(ctx, y, r1_x1 + 1, bx1, 1, line_buf);
        }
    }

    /* 3. 中景实拍无缝流云（z=0.50，裁于 R1=170 内并带 22px 宽柔径向羽化） */
    if (ctx->cloud_enabled && has_r1) {
        blend_v3_cloud_row(ctx, y, r1_x0, r1_x1, line_buf);
    }

    /* 4. 近景昆布冰川 V 型峡谷（z=0.24，4px 块极速跳过全透/直覆全实心）+ 谷底 ~20% 轻雾 */
    if (ctx->fg_enabled) {
        blend_v3_fg_row(ctx, y, bx0, bx1, line_buf);
    }

    /* 5. 外缘 14px 窄带平滑暗黑收边 + 整行一次性突发写回 PSRAM */
    apply_outer_black_fade_row(y, bx0, bx1, line_buf);
    memcpy(&ctx->fb_be[y * FB_W + xmin], &line_buf[xmin],
           (size_t)(xmax - xmin + 1) * sizeof(uint16_t));
}

/* 仅每 16 帧主核调用的细分计时冷路径（不污染常规热循环寄存器） */
static void __attribute__((noinline))
render_single_row_prof(const render_frame_ctx_t *ctx, int y, uint16_t *const line_buf,
                       int64_t *bg_acc, int64_t *wall_acc, int64_t *cloud_acc, int64_t *fg_acc)
{
    const int xmin = s_circle_xmin[y];
    const int xmax = s_circle_xmax[y];
    if (xmin > xmax) {
        return;
    }

    const uint16_t dark_be = bswap16_fast(RGB565_LE(3, 5, 8));
    const int bx0 = s_outer_black_xmin[y];
    const int bx1 = s_outer_black_xmax[y];
    if (bx0 > bx1) {
        int64_t t0 = esp_timer_get_time();
        fill_line_be(line_buf, xmin, xmax, dark_be);
        memcpy(&ctx->fb_be[y * FB_W + xmin], &line_buf[xmin],
               (size_t)(xmax - xmin + 1) * sizeof(uint16_t));
        *wall_acc += (esp_timer_get_time() - t0);
        return;
    }
    if (xmin < bx0) {
        fill_line_be(line_buf, xmin, bx0 - 1, dark_be);
    }
    if (bx1 < xmax) {
        fill_line_be(line_buf, bx1 + 1, xmax, dark_be);
    }

    if (!ctx->baffle_visible) {
        int64_t t0 = esp_timer_get_time();
        render_bg_span(ctx, y, bx0, bx1, line_buf);
        int64_t t1 = esp_timer_get_time();
        if (ctx->cloud_enabled) {
            blend_v3_cloud_row(ctx, y, bx0, bx1, line_buf);
        }
        int64_t t2 = esp_timer_get_time();
        if (ctx->fg_enabled) {
            blend_v3_fg_row(ctx, y, bx0, bx1, line_buf);
        }
        int64_t t3 = esp_timer_get_time();
        apply_outer_black_fade_row(y, bx0, bx1, line_buf);
        memcpy(&ctx->fb_be[y * FB_W + xmin], &line_buf[xmin],
               (size_t)(xmax - xmin + 1) * sizeof(uint16_t));
        int64_t t4 = esp_timer_get_time();
        *bg_acc += (t1 - t0);
        *cloud_acc += (t2 - t1);
        *fg_acc += (t3 - t2);
        *wall_acc += (t4 - t3);
        return;
    }

    int r1_x0 = 0, r1_x1 = -1;
    int r2_x0 = 0, r2_x1 = -1;
    int r0_x0 = 0, r0_x1 = -1;
    bool has_r1 = compute_circle_span(y, ctx->c1_x, ctx->c1_y, ctx->r1_sq, bx0, bx1, &r1_x0, &r1_x1);
    bool has_r2 = has_r1 && compute_circle_span(y, ctx->c2_x, ctx->c2_y, ctx->r2_sq, r1_x0, r1_x1, &r2_x0, &r2_x1);
    bool has_r0 = has_r2 && compute_circle_span(y, ctx->c0_x, ctx->c0_y, ctx->r0_sq, r2_x0, r2_x1, &r0_x0, &r0_x1);

    int64_t t0 = esp_timer_get_time();
    if (has_r2) {
        render_bg_span(ctx, y, r2_x0, r2_x1, line_buf);
    }
    int64_t t1 = esp_timer_get_time();

    if (!has_r1) {
        shade_baffle_ring_span(ctx, y, bx0, bx1, 1, line_buf);
    } else {
        if (bx0 < r1_x0) {
            shade_baffle_ring_span(ctx, y, bx0, r1_x0 - 1, 1, line_buf);
        }
        if (!has_r2) {
            shade_baffle_ring_span(ctx, y, r1_x0, r1_x1, 2, line_buf);
        } else {
            if (r1_x0 < r2_x0) {
                shade_baffle_ring_span(ctx, y, r1_x0, r2_x0 - 1, 2, line_buf);
            }
            render_deep_baffle_and_ao(ctx, y, r2_x0, r2_x1, has_r0, r0_x0, r0_x1, line_buf);
            if (r2_x1 < r1_x1) {
                shade_baffle_ring_span(ctx, y, r2_x1 + 1, r1_x1, 2, line_buf);
            }
        }
        if (r1_x1 < bx1) {
            shade_baffle_ring_span(ctx, y, r1_x1 + 1, bx1, 1, line_buf);
        }
    }
    int64_t t2 = esp_timer_get_time();

    if (ctx->cloud_enabled && has_r1) {
        blend_v3_cloud_row(ctx, y, r1_x0, r1_x1, line_buf);
    }
    int64_t t3 = esp_timer_get_time();

    if (ctx->fg_enabled) {
        blend_v3_fg_row(ctx, y, bx0, bx1, line_buf);
    }
    int64_t t4 = esp_timer_get_time();

    apply_outer_black_fade_row(y, bx0, bx1, line_buf);
    memcpy(&ctx->fb_be[y * FB_W + xmin], &line_buf[xmin],
           (size_t)(xmax - xmin + 1) * sizeof(uint16_t));
    int64_t t5 = esp_timer_get_time();

    *bg_acc += (t1 - t0);
    *wall_acc += (t2 - t1) + (t5 - t4);
    *cloud_acc += (t3 - t2);
    *fg_acc += (t4 - t3);
}

/**
 * @brief 按 4 行条带交错调度双核渲染（4×360×2B = 2,880B 严格 64B 对齐，共享整块 64KB D-Cache）
 */
static void IRAM_ATTR render_stripes(const render_frame_ctx_t *ctx, int stripe_phase, int slot,
                                     int64_t *out_bg, int64_t *out_wall,
                                     int64_t *out_cloud, int64_t *out_fg)
{
    uint16_t *const line_buf = s_line_buf[slot];
    const int step = (stripe_phase < 0) ? PARALLEL_STRIPE_H : (PARALLEL_STRIPE_H * 2);
    const int y0 = (stripe_phase < 0) ? 0 : (stripe_phase * PARALLEL_STRIPE_H);

    if (out_bg == NULL) {
        for (int ys = y0; ys < FB_H; ys += step) {
            render_single_row(ctx, ys,     line_buf);
            render_single_row(ctx, ys + 1, line_buf);
            render_single_row(ctx, ys + 2, line_buf);
            render_single_row(ctx, ys + 3, line_buf);
        }
    } else {
        int64_t bg_acc = 0, wall_acc = 0, cl_acc = 0, fg_acc = 0;
        for (int ys = y0; ys < FB_H; ys += step) {
            render_single_row_prof(ctx, ys,     line_buf, &bg_acc, &wall_acc, &cl_acc, &fg_acc);
            render_single_row_prof(ctx, ys + 1, line_buf, &bg_acc, &wall_acc, &cl_acc, &fg_acc);
            render_single_row_prof(ctx, ys + 2, line_buf, &bg_acc, &wall_acc, &cl_acc, &fg_acc);
            render_single_row_prof(ctx, ys + 3, line_buf, &bg_acc, &wall_acc, &cl_acc, &fg_acc);
        }
        *out_bg = bg_acc;
        *out_wall = wall_acc;
        *out_cloud = cl_acc;
        *out_fg = fg_acc;
    }
}

/**
 * @brief 常驻从核并行渲染任务（处理 4 行交错奇条带，独占 s_line_buf[1]）
 */
static void render_worker_task(void *arg)
{
    (void)arg;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        render_stripes(&s_frame_ctx, 1, 1, NULL, NULL, NULL, NULL);
        xSemaphoreGive(s_done_sem);
    }
}

/* ============================================================================
 * 极克制稀疏近景微雪晶（约束于镜头腔内部，柔和清透不喧宾夺主）
 * ============================================================================ */

static void snow_init_particles(void)
{
    const int32_t r_int = (int32_t)SNOW_BOX_R;
    const int32_t r2_max = r_int * r_int;
    for (int i = 0; i < MAX_SNOW_FLAKES; i++) {
        int32_t rx = 0, ry = 0;
        for (int tries = 0; tries < 12; tries++) {
            uint32_t u = xorshift32();
            rx = (int32_t)(u % (uint32_t)(r_int * 2 + 1)) - r_int;
            ry = (int32_t)((u >> 16) % (uint32_t)(r_int * 2 + 1)) - r_int;
            if (rx * rx + ry * ry <= r2_max) {
                break;
            }
            rx = 0;
            ry = 0;
        }
        uint32_t r = xorshift32();
        s_flakes[i].x_fp = rx << 16;
        s_flakes[i].y_fp = ry << 16;
        s_flakes[i].z_255 = (uint8_t)(42U + (r % 118U));
        s_flakes[i].phase = (uint8_t)((r >> 8) & 0xFFU);
        s_flakes[i].speed_var = (uint8_t)(180U + ((r >> 16) % 76U));
        s_flakes[i].alpha5 = (uint8_t)(11U + ((r >> 24) % 12U));
    }
}

static int compute_active_snow_count(const everest_weather_t *w)
{
    if (w == NULL) {
        return 18;
    }
    uint8_t code = w->weather_code;
    if (code == 75 || code == 86 || code == 95 || code == 96 || code == 99 || w->snowfall_cm >= 1.0f) {
        return MAX_SNOW_FLAKES;
    }
    if (code == 71 || code == 73 || code == 77 || code == 85 || w->snowfall_cm > 0.05f) {
        return 30;
    }
    if (w->wind_speed_kmh >= 50.0f) {
        return 24;
    }
    return 16; /* 日常克制稀疏微雪晶，保持实拍摄影通透感 */
}

static void snow_update_and_draw(uint16_t *fb_be, const everest_weather_t *w,
                                 float dt_sec, float eye_x, float eye_y)
{
    const int count = compute_active_snow_count(w);
    const float wind_kmh = (w != NULL && isfinite(w->wind_speed_kmh))
                               ? clamp_f32(w->wind_speed_kmh, 0.0f, 140.0f) : 36.0f;
    const float wind_dir = (w != NULL && isfinite(w->wind_dir_deg)) ? w->wind_dir_deg : 270.0f;
    const bool is_day = (w != NULL) ? w->is_day : true;

    int dir_idx = ((int)lrintf(wind_dir * (256.0f / 360.0f))) & 255;
    float sin_dir = (float)s_sin_lut[dir_idx] * (1.0f / 16384.0f);
    float horz_sign = -sin_dir;
    if (horz_sign > -0.22f && horz_sign < 0.22f) {
        horz_sign = (horz_sign >= 0.0f) ? 0.22f : -0.22f;
    }
    float wind_vx_base = horz_sign * (10.0f + wind_kmh * 1.05f);
    float fall_vy_base = 18.0f + wind_kmh * 0.25f;

    uint16_t snow_le = is_day ? RGB565_LE(246, 250, 255) : RGB565_LE(188, 218, 250);
    uint32_t snow_sp = RGB565_SPREAD(snow_le);
    uint16_t snow_be = bswap16_fast(snow_le);

    const uint8_t phase_step = (uint8_t)clamp_i32((int32_t)lrintf(dt_sec * 85.0f), 1, 16);
    const float r2_limit = SNOW_BOX_R * SNOW_BOX_R;
    const float clip_r2 = 166.0f * 166.0f;

    for (int i = 0; i < count; i++) {
        snow_flake_t *f = &s_flakes[i];
        f->phase = (uint8_t)(f->phase + phase_step + (uint8_t)(i & 3));

        float fx = (float)f->x_fp * (1.0f / 65536.0f);
        float fy = (float)f->y_fp * (1.0f / 65536.0f);
        float z_f = (float)f->z_255 * (1.0f / 255.0f);
        float nearness = 1.15f - z_f;
        float var = (float)f->speed_var * (1.0f / 255.0f);
        float sway = (float)s_sin_lut[f->phase] * (8.5f / 16384.0f);

        fx += (wind_vx_base * nearness * var + sway) * dt_sec;
        fy += (fall_vy_base * nearness * var) * dt_sec;

        if (fx * fx + fy * fy > r2_limit) {
            fx = -fx * 0.92f;
            fy = -fy * 0.92f;
        }
        f->x_fp = (int32_t)lrintf(fx * 65536.0f);
        f->y_fp = (int32_t)lrintf(fy * 65536.0f);

        int px = (int)lrintf((float)FB_HALF_W + fx - z_f * eye_x);
        int py = (int)lrintf((float)FB_HALF_H + fy - z_f * eye_y);
        float dcx = (float)px - 179.5f;
        float dcy = (float)py - 179.5f;
        float d2 = dcx * dcx + dcy * dcy;
        if (d2 >= clip_r2) {
            continue; /* 不落入外缘 14px 纯黑框 */
        }

        float edge_fade = clamp_f32((1.0f - d2 / clip_r2) * 3.5f, 0.0f, 1.0f);
        uint32_t a5 = (uint32_t)lrintf((float)f->alpha5 * edge_fade);
        if (a5 == 0U) {
            continue;
        }

        if (f->z_255 > 110U) {
            blend_pixel_be(fb_be, px, py, snow_sp, snow_be, a5);
        } else if (f->z_255 > 68U) {
            uint32_t a_soft = (a5 * 18U) >> 5;
            blend_pixel_be(fb_be, px,     py,     snow_sp, snow_be, a5);
            blend_pixel_be(fb_be, px + 1, py,     snow_sp, snow_be, a_soft);
            blend_pixel_be(fb_be, px,     py + 1, snow_sp, snow_be, a_soft);
        } else {
            uint32_t a_halo = a5 >> 1;
            blend_pixel_be(fb_be, px,     py,     snow_sp, snow_be, a5);
            blend_pixel_be(fb_be, px - 1, py,     snow_sp, snow_be, a_halo);
            blend_pixel_be(fb_be, px + 1, py,     snow_sp, snow_be, a_halo);
            blend_pixel_be(fb_be, px,     py - 1, snow_sp, snow_be, a_halo);
            blend_pixel_be(fb_be, px,     py + 1, snow_sp, snow_be, a_halo);
        }
    }
}

/* ============================================================================
 * 山顶极简高级毛玻璃气象 HUD（1px 全周渐变冷蓝玻璃细描边，zoom_t > 0.55 淡入）
 * ============================================================================ */

static void hud_draw_hline(uint16_t *fb_be, int x0, int x1, int y,
                           uint32_t fg_sp, uint16_t fg_be, uint32_t alpha5)
{
    if ((unsigned)y >= FB_H || alpha5 == 0U) {
        return;
    }
    if (x0 < s_circle_xmin[y]) {
        x0 = s_circle_xmin[y];
    }
    if (x1 > s_circle_xmax[y]) {
        x1 = s_circle_xmax[y];
    }
    for (int x = x0; x <= x1; x++) {
        blend_pixel_be(fb_be, x, y, fg_sp, fg_be, alpha5);
    }
}

static void hud_draw_vline(uint16_t *fb_be, int x, int y0, int y1,
                           uint32_t fg_sp, uint16_t fg_be, uint32_t alpha5)
{
    if (alpha5 == 0U) {
        return;
    }
    if (y0 < 0) {
        y0 = 0;
    }
    if (y1 >= FB_H) {
        y1 = FB_H - 1;
    }
    for (int y = y0; y <= y1; y++) {
        blend_pixel_be(fb_be, x, y, fg_sp, fg_be, alpha5);
    }
}

static void hud_draw_line(uint16_t *fb_be, int x0, int y0, int x1, int y1,
                          uint32_t fg_sp, uint16_t fg_be, uint32_t alpha5)
{
    int dx = (x1 >= x0) ? (x1 - x0) : (x0 - x1);
    int sx = (x0 < x1) ? 1 : -1;
    int dy = -((y1 >= y0) ? (y1 - y0) : (y0 - y1));
    int sy = (y0 < y1) ? 1 : -1;
    int err = dx + dy;

    for (;;) {
        blend_pixel_be(fb_be, x0, y0, fg_sp, fg_be, alpha5);
        if (x0 == x1 && y0 == y1) {
            break;
        }
        int e2 = err << 1;
        if (e2 >= dy) {
            err += dy;
            x0 += sx;
        }
        if (e2 <= dx) {
            err += dx;
            y0 += sy;
        }
    }
}

static void hud_draw_filled_circle(uint16_t *fb_be, int cx, int cy, int r,
                                   uint32_t fg_sp, uint16_t fg_be, uint32_t alpha5)
{
    int r2 = r * r;
    for (int dy = -r; dy <= r; dy++) {
        for (int dx = -r; dx <= r; dx++) {
            if (dx * dx + dy * dy <= r2) {
                blend_pixel_be(fb_be, cx + dx, cy + dy, fg_sp, fg_be, alpha5);
            }
        }
    }
}

static void hud_draw_circle_ring(uint16_t *fb_be, int cx, int cy, int r,
                                 uint32_t fg_sp, uint16_t fg_be, uint32_t alpha5)
{
    int x = r;
    int y = 0;
    int err = 1 - r;
    while (x >= y) {
        blend_pixel_be(fb_be, cx + x, cy + y, fg_sp, fg_be, alpha5);
        blend_pixel_be(fb_be, cx + y, cy + x, fg_sp, fg_be, alpha5);
        blend_pixel_be(fb_be, cx - y, cy + x, fg_sp, fg_be, alpha5);
        blend_pixel_be(fb_be, cx - x, cy + y, fg_sp, fg_be, alpha5);
        blend_pixel_be(fb_be, cx - x, cy - y, fg_sp, fg_be, alpha5);
        blend_pixel_be(fb_be, cx - y, cy - x, fg_sp, fg_be, alpha5);
        blend_pixel_be(fb_be, cx + y, cy - x, fg_sp, fg_be, alpha5);
        blend_pixel_be(fb_be, cx + x, cy - y, fg_sp, fg_be, alpha5);
        y++;
        if (err < 0) {
            err += (y << 1) + 1;
        } else {
            x--;
            err += ((y - x) << 1) + 1;
        }
    }
}

static const uint8_t *lookup_glyph_5x7(char c)
{
    if ((uint8_t)c == CHAR_DEGREE_CODE) {
        return s_font_5x7[64];
    }
    if (c >= 'a' && c <= 'z') {
        c = (char)(c - 'a' + 'A');
    }
    if (c >= 32 && c <= 95) {
        return s_font_5x7[(int)c - 32];
    }
    return s_font_5x7[0];
}

static int measure_text_5x7(const char *str, int scale)
{
    if (str == NULL || str[0] == '\0') {
        return 0;
    }
    int len = (int)strlen(str);
    return len * 6 * scale - scale;
}

static void hud_draw_text_5x7(uint16_t *fb_be, int x, int y, const char *str,
                              int scale, uint16_t color_le, uint32_t alpha5)
{
    if (str == NULL || alpha5 == 0U) {
        return;
    }
    uint32_t fg_sp = RGB565_SPREAD(color_le);
    uint16_t fg_be = bswap16_fast(color_le);
    int cur_x = x;

    while (*str != '\0') {
        const uint8_t *glyph = lookup_glyph_5x7(*str++);
        for (int row = 0; row < 7; row++) {
            uint8_t bits = glyph[row];
            if (bits == 0U) {
                continue;
            }
            for (int col = 0; col < 5; col++) {
                if ((bits & (0x10U >> col)) != 0U) {
                    if (scale == 1) {
                        blend_pixel_be(fb_be, cur_x + col, y + row, fg_sp, fg_be, alpha5);
                    } else {
                        int px0 = cur_x + col * scale;
                        int py0 = y + row * scale;
                        for (int sy = 0; sy < scale; sy++) {
                            for (int sx = 0; sx < scale; sx++) {
                                blend_pixel_be(fb_be, px0 + sx, py0 + sy, fg_sp, fg_be, alpha5);
                            }
                        }
                    }
                }
            }
        }
        cur_x += 6 * scale;
    }
}

static const big_glyph_t *lookup_glyph_big(char c)
{
    const size_t n = sizeof(s_font_big_8x12) / sizeof(s_font_big_8x12[0]);
    for (size_t i = 0; i < n; i++) {
        if (s_font_big_8x12[i].ch == c) {
            return &s_font_big_8x12[i];
        }
    }
    return NULL;
}

static int measure_text_big_2x(const char *str)
{
    if (str == NULL || str[0] == '\0') {
        return 0;
    }
    int w = 0;
    while (*str != '\0') {
        const big_glyph_t *g = lookup_glyph_big(*str++);
        if (g != NULL) {
            w += (int)g->advance * 2 + 2;
        } else {
            w += 8;
        }
    }
    return (w > 2) ? (w - 2) : w;
}

static void hud_draw_text_big_2x(uint16_t *fb_be, int x, int y, const char *str,
                                 uint16_t color_le, uint32_t alpha5)
{
    if (str == NULL || alpha5 == 0U) {
        return;
    }
    uint32_t fg_sp = RGB565_SPREAD(color_le);
    uint16_t fg_be = bswap16_fast(color_le);
    uint16_t sh_le = RGB565_LE(4, 10, 20);
    uint32_t sh_sp = RGB565_SPREAD(sh_le);
    uint16_t sh_be = bswap16_fast(sh_le);
    uint32_t sh_a5 = (alpha5 * 14U) >> 5;

    int cur_x = x;
    while (*str != '\0') {
        const big_glyph_t *g = lookup_glyph_big(*str++);
        if (g == NULL) {
            cur_x += 8;
            continue;
        }
        if (sh_a5 > 0U) {
            for (int row = 0; row < 12; row++) {
                uint8_t bits = g->rows[row];
                if (bits == 0U) {
                    continue;
                }
                int py0 = y + row * 2 + 1;
                for (int col = 0; col < 8; col++) {
                    if ((bits & (0x80U >> col)) != 0U) {
                        int px0 = cur_x + col * 2 + 1;
                        blend_pixel_be(fb_be, px0,     py0,     sh_sp, sh_be, sh_a5);
                        blend_pixel_be(fb_be, px0 + 1, py0,     sh_sp, sh_be, sh_a5);
                        blend_pixel_be(fb_be, px0,     py0 + 1, sh_sp, sh_be, sh_a5);
                        blend_pixel_be(fb_be, px0 + 1, py0 + 1, sh_sp, sh_be, sh_a5);
                    }
                }
            }
        }
        for (int row = 0; row < 12; row++) {
            uint8_t bits = g->rows[row];
            if (bits == 0U) {
                continue;
            }
            int py0 = y + row * 2;
            for (int col = 0; col < 8; col++) {
                if ((bits & (0x80U >> col)) != 0U) {
                    int px0 = cur_x + col * 2;
                    blend_pixel_be(fb_be, px0,     py0,     fg_sp, fg_be, alpha5);
                    blend_pixel_be(fb_be, px0 + 1, py0,     fg_sp, fg_be, alpha5);
                    blend_pixel_be(fb_be, px0,     py0 + 1, fg_sp, fg_be, alpha5);
                    blend_pixel_be(fb_be, px0 + 1, py0 + 1, fg_sp, fg_be, alpha5);
                }
            }
        }
        cur_x += (int)g->advance * 2 + 2;
    }
}

static void hud_draw_glass_card(uint16_t *fb_be, uint32_t hud_a5)
{
    uint32_t bg_a5 = (hud_a5 * 20U) >> 5;
    uint16_t bg_le = RGB565_LE(6, 14, 28);
    uint32_t bg_sp = RGB565_SPREAD(bg_le);

    for (int i = 0; i < HUD_CARD_H; i++) {
        int y = HUD_CARD_Y0 + i;
        int x0 = s_hud_xmin[i];
        int x1 = s_hud_xmax[i];
        if (x0 > x1) {
            continue;
        }
        if (x0 < s_circle_xmin[y]) {
            x0 = s_circle_xmin[y];
        }
        if (x1 > s_circle_xmax[y]) {
            x1 = s_circle_xmax[y];
        }

        uint16_t *row = &fb_be[y * FB_W];
        uint32_t inv_bg = 32U - bg_a5;
        for (int x = x0; x <= x1; x++) {
            uint16_t dst_le = bswap16_fast(row[x]);
            uint32_t dst_sp = RGB565_SPREAD(dst_le);
            uint32_t res = ((dst_sp * inv_bg + bg_sp * bg_a5) >> 5) & 0x07E0F81FU;
            row[x] = bswap16_fast(RGB565_PACK(res));
        }

        /* 顶部偏亮、底部柔敛的 1px VisionOS 冷蓝玻璃细描边 */
        uint32_t top_b = (uint32_t)((HUD_CARD_H - 1 - i) * 255 / HUD_CARD_H);
        uint32_t br = 36U + ((36U * top_b) >> 8);
        uint32_t bg_c = 62U + ((54U * top_b) >> 8);
        uint32_t bb = 98U + ((68U * top_b) >> 8);
        uint16_t bd_le = RGB565_LE(br, bg_c, bb);
        uint32_t bd_sp = RGB565_SPREAD(bd_le);
        uint16_t bd_be = bswap16_fast(bd_le);
        uint32_t border_a5 = (hud_a5 * (12U + ((6U * top_b) >> 8))) >> 5;

        if (i == 0 || i == HUD_CARD_H - 1) {
            hud_draw_hline(fb_be, x0, x1, y, bd_sp, bd_be, border_a5);
        } else {
            int adj_x0 = (i < HUD_CARD_H / 2) ? s_hud_xmin[i - 1] : s_hud_xmin[i + 1];
            int adj_x1 = (i < HUD_CARD_H / 2) ? s_hud_xmax[i - 1] : s_hud_xmax[i + 1];
            int left_end = (adj_x0 > x0 + 1) ? (adj_x0 - 1) : x0;
            int right_start = (adj_x1 < x1 - 1) ? (adj_x1 + 1) : x1;
            hud_draw_hline(fb_be, x0, left_end, y, bd_sp, bd_be, border_a5);
            hud_draw_hline(fb_be, right_start, x1, y, bd_sp, bd_be, border_a5);
        }
    }
}

static void hud_draw_wind_compass(uint16_t *fb_be, int cx, int cy, int radius,
                                  float wind_dir_deg, uint32_t hud_a5)
{
    uint16_t ring_le = RGB565_LE(105, 148, 190);
    uint32_t ring_sp = RGB565_SPREAD(ring_le);
    uint16_t ring_be = bswap16_fast(ring_le);
    uint32_t ring_a5 = (hud_a5 * 18U) >> 5;

    hud_draw_circle_ring(fb_be, cx, cy, radius, ring_sp, ring_be, ring_a5);

    uint16_t north_le = RGB565_LE(248, 180, 90);
    uint32_t north_sp = RGB565_SPREAD(north_le);
    uint16_t north_be = bswap16_fast(north_le);
    blend_pixel_be(fb_be, cx, cy - radius + 2, north_sp, north_be, hud_a5);
    blend_pixel_be(fb_be, cx, cy - radius + 3, north_sp, north_be, hud_a5);
    blend_pixel_be(fb_be, cx, cy + radius - 2, ring_sp, ring_be, ring_a5);
    blend_pixel_be(fb_be, cx + radius - 2, cy, ring_sp, ring_be, ring_a5);
    blend_pixel_be(fb_be, cx - radius + 2, cy, ring_sp, ring_be, ring_a5);

    int blow_idx = ((int)lrintf((wind_dir_deg + 180.0f) * (256.0f / 360.0f))) & 255;
    int32_t vx = s_sin_lut[blow_idx];
    int32_t vy = -s_sin_lut[(blow_idx + 64) & 255];

    int len = radius - 4;
    int tip_x = cx + ((vx * len) >> 14);
    int tip_y = cy + ((vy * len) >> 14);
    int tail_x = cx - ((vx * (len - 2)) >> 14);
    int tail_y = cy - ((vy * (len - 2)) >> 14);

    int w1_idx = (blow_idx + 104) & 255;
    int w2_idx = (blow_idx - 104) & 255;
    int wing_len = 5;
    int w1_x = tip_x + ((s_sin_lut[w1_idx] * wing_len) >> 14);
    int w1_y = tip_y - ((s_sin_lut[(w1_idx + 64) & 255] * wing_len) >> 14);
    int w2_x = tip_x + ((s_sin_lut[w2_idx] * wing_len) >> 14);
    int w2_y = tip_y - ((s_sin_lut[(w2_idx + 64) & 255] * wing_len) >> 14);

    uint16_t arr_le = RGB565_LE(104, 232, 218);
    uint32_t arr_sp = RGB565_SPREAD(arr_le);
    uint16_t arr_be = bswap16_fast(arr_le);

    hud_draw_line(fb_be, tail_x, tail_y, tip_x, tip_y, arr_sp, arr_be, hud_a5);
    hud_draw_line(fb_be, tip_x, tip_y, w1_x, w1_y, arr_sp, arr_be, hud_a5);
    hud_draw_line(fb_be, tip_x, tip_y, w2_x, w2_y, arr_sp, arr_be, hud_a5);
    hud_draw_filled_circle(fb_be, cx, cy, 1, arr_sp, arr_be, hud_a5);
}

static void hud_draw_weather_icon(uint16_t *fb_be, int cx, int cy,
                                  uint8_t wmo_code, bool is_day, uint32_t hud_a5)
{
    if (wmo_code == 0 || wmo_code == 1) {
        if (is_day) {
            uint16_t sun_le = RGB565_LE(255, 208, 86);
            uint32_t sun_sp = RGB565_SPREAD(sun_le);
            uint16_t sun_be = bswap16_fast(sun_le);
            hud_draw_filled_circle(fb_be, cx, cy, 4, sun_sp, sun_be, hud_a5);
            hud_draw_line(fb_be, cx - 7, cy, cx - 6, cy, sun_sp, sun_be, hud_a5);
            hud_draw_line(fb_be, cx + 6, cy, cx + 7, cy, sun_sp, sun_be, hud_a5);
            hud_draw_line(fb_be, cx, cy - 7, cx, cy - 6, sun_sp, sun_be, hud_a5);
            hud_draw_line(fb_be, cx, cy + 6, cx, cy + 7, sun_sp, sun_be, hud_a5);
            blend_pixel_be(fb_be, cx - 5, cy - 5, sun_sp, sun_be, hud_a5);
            blend_pixel_be(fb_be, cx + 5, cy - 5, sun_sp, sun_be, hud_a5);
            blend_pixel_be(fb_be, cx - 5, cy + 5, sun_sp, sun_be, hud_a5);
            blend_pixel_be(fb_be, cx + 5, cy + 5, sun_sp, sun_be, hud_a5);
        } else {
            uint16_t moon_le = RGB565_LE(210, 228, 255);
            uint32_t moon_sp = RGB565_SPREAD(moon_le);
            uint16_t moon_be = bswap16_fast(moon_le);
            for (int dy = -5; dy <= 5; dy++) {
                for (int dx = -5; dx <= 5; dx++) {
                    int d1 = dx * dx + dy * dy;
                    int d2 = (dx - 3) * (dx - 3) + (dy + 1) * (dy + 1);
                    if (d1 <= 25 && d2 > 18) {
                        blend_pixel_be(fb_be, cx + dx, cy + dy, moon_sp, moon_be, hud_a5);
                    }
                }
            }
        }
    } else if (wmo_code == 71 || wmo_code == 73 || wmo_code == 75 ||
               wmo_code == 77 || wmo_code == 85 || wmo_code == 86) {
        uint16_t ice_le = RGB565_LE(148, 224, 255);
        uint32_t ice_sp = RGB565_SPREAD(ice_le);
        uint16_t ice_be = bswap16_fast(ice_le);
        hud_draw_line(fb_be, cx - 6, cy, cx + 6, cy, ice_sp, ice_be, hud_a5);
        hud_draw_line(fb_be, cx, cy - 6, cx, cy + 6, ice_sp, ice_be, hud_a5);
        hud_draw_line(fb_be, cx - 4, cy - 4, cx + 4, cy + 4, ice_sp, ice_be, hud_a5);
        hud_draw_line(fb_be, cx - 4, cy + 4, cx + 4, cy - 4, ice_sp, ice_be, hud_a5);
        hud_draw_filled_circle(fb_be, cx, cy, 1, RGB565_SPREAD(0xFFFFU), 0xFFFFU, hud_a5);
    } else if (wmo_code >= 95) {
        uint16_t cl_le = RGB565_LE(180, 198, 220);
        uint32_t cl_sp = RGB565_SPREAD(cl_le);
        uint16_t cl_be = bswap16_fast(cl_le);
        hud_draw_filled_circle(fb_be, cx - 3, cy - 1, 3, cl_sp, cl_be, hud_a5);
        hud_draw_filled_circle(fb_be, cx + 2, cy - 2, 4, cl_sp, cl_be, hud_a5);
        uint16_t bolt_le = RGB565_LE(255, 214, 70);
        uint32_t bolt_sp = RGB565_SPREAD(bolt_le);
        uint16_t bolt_be = bswap16_fast(bolt_le);
        hud_draw_line(fb_be, cx + 1, cy + 1, cx - 2, cy + 4, bolt_sp, bolt_be, hud_a5);
        hud_draw_line(fb_be, cx - 2, cy + 4, cx + 2, cy + 4, bolt_sp, bolt_be, hud_a5);
        hud_draw_line(fb_be, cx + 2, cy + 4, cx - 1, cy + 7, bolt_sp, bolt_be, hud_a5);
    } else {
        uint16_t cl_le = RGB565_LE(205, 224, 245);
        uint32_t cl_sp = RGB565_SPREAD(cl_le);
        uint16_t cl_be = bswap16_fast(cl_le);
        hud_draw_filled_circle(fb_be, cx - 4, cy + 1, 3, cl_sp, cl_be, hud_a5);
        hud_draw_filled_circle(fb_be, cx + 1, cy - 1, 4, cl_sp, cl_be, hud_a5);
        hud_draw_filled_circle(fb_be, cx + 5, cy + 1, 3, cl_sp, cl_be, hud_a5);
        hud_draw_hline(fb_be, cx - 5, cx + 6, cy + 4, cl_sp, cl_be, hud_a5);
    }
}

static const char *wmo_code_to_label(uint8_t code)
{
    switch (code) {
        case 0:
            return "CLEAR";
        case 1:
        case 2:
            return "CLOUDY";
        case 3:
            return "OVERCAST";
        case 45:
        case 48:
            return "FOG";
        case 51:
        case 53:
        case 55:
        case 56:
        case 57:
            return "DRIZZLE";
        case 61:
        case 63:
        case 65:
        case 66:
        case 67:
            return "RAIN";
        case 71:
            return "LT SNOW";
        case 73:
            return "SNOW";
        case 75:
            return "HVY SNOW";
        case 77:
            return "ICE SNOW";
        case 80:
        case 81:
        case 82:
            return "SHOWERS";
        case 85:
        case 86:
            return "SNOW";
        case 95:
        case 96:
        case 99:
            return "STORM";
        default:
            return "ALPINE";
    }
}

static void format_fixed1(char *out, size_t out_sz, float val, float min_v, float max_v, float fallback_v)
{
    float v = isfinite(val) ? clamp_f32(val, min_v, max_v) : fallback_v;
    int t10 = (int)lrintf(v * 10.0f);
    bool neg = (t10 < 0);
    unsigned int abs_t10 = (unsigned int)(neg ? -t10 : t10);
    unsigned int ip = (abs_t10 / 10U) % 1000U;
    unsigned int fp = abs_t10 % 10U;
    snprintf(out, out_sz, "%s%u.%u", neg ? "-" : "", ip, fp);
}

static void hud_draw_summit_card(uint16_t *fb_be, const everest_weather_t *w, float zoom_t)
{
    if (zoom_t <= 0.55f) {
        return;
    }
    float t = clamp_f32((zoom_t - 0.55f) / 0.45f, 0.0f, 1.0f);
    float smooth = t * t * (3.0f - 2.0f * t);
    uint32_t hud_a5 = (uint32_t)lrintf(smooth * 32.0f);
    if (hud_a5 == 0U) {
        return;
    }

    everest_weather_t fallback = {
        .temp_c = -24.5f,
        .apparent_temp_c = -36.8f,
        .wind_speed_kmh = 42.0f,
        .wind_gusts_kmh = 58.0f,
        .wind_dir_deg = 270.0f,
        .snowfall_cm = 0.2f,
        .humidity_pct = 58,
        .cloud_cover_pct = 35,
        .weather_code = 71,
        .is_day = true,
        .is_live = false,
        .updated_str = "DEMO",
    };
    const everest_weather_t *cw = (w != NULL) ? w : &fallback;

    hud_draw_glass_card(fb_be, hud_a5);

    hud_draw_text_5x7(fb_be, 83, 56, "MT. EVEREST 8848M", 1,
                      RGB565_LE(164, 212, 252), hud_a5);

    uint16_t status_le = cw->is_live ? RGB565_LE(52, 211, 153) : RGB565_LE(245, 168, 36);
    uint32_t status_sp = RGB565_SPREAD(status_le);
    uint16_t status_be = bswap16_fast(status_le);
    hud_draw_filled_circle(fb_be, 241, 59, 3, status_sp, status_be, hud_a5);
    hud_draw_text_5x7(fb_be, 248, 56, cw->is_live ? "LIVE" : "DEMO", 1, status_le, hud_a5);

    char num_buf[16];
    char buf[48];
    format_fixed1(num_buf, sizeof(num_buf), cw->temp_c, -99.9f, 99.9f, -24.5f);
    snprintf(buf, sizeof(buf), "%s%cC", num_buf, CHAR_DEGREE_CODE);
    int temp_w = measure_text_big_2x(buf);
    hud_draw_text_big_2x(fb_be, FB_HALF_W - temp_w / 2, 70, buf,
                         RGB565_LE(255, 252, 244), hud_a5);

    format_fixed1(num_buf, sizeof(num_buf), cw->apparent_temp_c, -99.9f, 99.9f, -36.8f);
    unsigned int rh = (cw->humidity_pct <= 100U) ? (unsigned int)cw->humidity_pct : 100U;
    snprintf(buf, sizeof(buf), "FEELS %s%cC  RH %u%%", num_buf, CHAR_DEGREE_CODE, rh);
    int sub_w = measure_text_5x7(buf, 1);
    hud_draw_text_5x7(fb_be, FB_HALF_W - sub_w / 2, 100, buf, 1,
                      RGB565_LE(184, 212, 238), (hud_a5 * 28U) >> 5);

    uint16_t div_le = RGB565_LE(96, 136, 178);
    uint32_t div_sp = RGB565_SPREAD(div_le);
    uint16_t div_be = bswap16_fast(div_le);
    hud_draw_hline(fb_be, 80, 279, 113, div_sp, div_be, (hud_a5 * 11U) >> 5);
    hud_draw_vline(fb_be, 200, 122, 166, div_sp, div_be, (hud_a5 * 11U) >> 5);

    float wind_dir_safe = isfinite(cw->wind_dir_deg) ? cw->wind_dir_deg : 270.0f;
    hud_draw_wind_compass(fb_be, 94, 144, 14, wind_dir_safe, hud_a5);

    float wind_safe = isfinite(cw->wind_speed_kmh) ? clamp_f32(cw->wind_speed_kmh, 0.0f, 999.0f) : 42.0f;
    unsigned int wind_u = (unsigned int)lrintf(wind_safe);
    snprintf(buf, sizeof(buf), "%u", wind_u);
    hud_draw_text_5x7(fb_be, 116, 124, buf, 2, RGB565_LE(244, 250, 255), hud_a5);
    int wind_num_w = measure_text_5x7(buf, 2);
    hud_draw_text_5x7(fb_be, 116 + wind_num_w + 4, 131, "KM/H", 1,
                      RGB565_LE(140, 188, 222), (hud_a5 * 26U) >> 5);

    float gust_safe = isfinite(cw->wind_gusts_kmh) ? clamp_f32(cw->wind_gusts_kmh, 0.0f, 999.0f) : 58.0f;
    unsigned int gust_u = (unsigned int)lrintf(gust_safe);
    snprintf(buf, sizeof(buf), "GUST %u KM/H", gust_u);
    hud_draw_text_5x7(fb_be, 116, 144, buf, 1, RGB565_LE(160, 196, 226), (hud_a5 * 26U) >> 5);

    float snow_safe = isfinite(cw->snowfall_cm) ? cw->snowfall_cm : 0.0f;
    if (snow_safe >= 0.05f) {
        format_fixed1(num_buf, sizeof(num_buf), snow_safe, 0.0f, 99.9f, 0.0f);
        snprintf(buf, sizeof(buf), "SNOW %s CM", num_buf);
    } else {
        unsigned int cld = (cw->cloud_cover_pct <= 100U) ? (unsigned int)cw->cloud_cover_pct : 100U;
        snprintf(buf, sizeof(buf), "CLOUD %u%%", cld);
    }
    hud_draw_text_5x7(fb_be, 116, 156, buf, 1, RGB565_LE(132, 172, 206), (hud_a5 * 24U) >> 5);

    const int right_cx = 246;
    hud_draw_weather_icon(fb_be, right_cx, 130, cw->weather_code, cw->is_day, hud_a5);

    const char *wmo_lbl = wmo_code_to_label(cw->weather_code);
    int wmo_w = measure_text_5x7(wmo_lbl, 1);
    hud_draw_text_5x7(fb_be, right_cx - wmo_w / 2, 144, wmo_lbl, 1,
                      RGB565_LE(238, 248, 255), hud_a5);

    char upd_buf[14];
    if (cw->is_live && cw->updated_str[0] != '\0') {
        const char *t_pos = strchr(cw->updated_str, 'T');
        const char *src = (t_pos != NULL && t_pos[1] != '\0') ? (t_pos + 1) : cw->updated_str;
        snprintf(upd_buf, sizeof(upd_buf), "%.10s", src);
    } else {
        snprintf(upd_buf, sizeof(upd_buf), "PEAK 8848M");
    }
    int upd_w = measure_text_5x7(upd_buf, 1);
    hud_draw_text_5x7(fb_be, right_cx - upd_w / 2, 156, upd_buf, 1,
                      RGB565_LE(132, 172, 206), (hud_a5 * 22U) >> 5);
}

static void hud_draw_fps_indicator(uint16_t *fb_be, float fps, float zoom_t)
{
    char buf[24];
    if (isfinite(fps) && fps > 0.5f && fps < 999.0f) {
        unsigned int fps_u = (unsigned int)lrintf(fps);
        snprintf(buf, sizeof(buf), "%u FPS", fps_u);
    } else {
        snprintf(buf, sizeof(buf), "-- FPS");
    }
    uint32_t a5 = (uint32_t)lrintf(7.0f + zoom_t * 6.0f);
    hud_draw_text_5x7(fb_be, 108, 326, buf, 1, RGB565_LE(182, 208, 232), a5);
}

/* ============================================================================
 * 离线预计算查找表、480x480 精确 3:2 远景图、天际线扫描与云色预展开
 * ============================================================================ */

static void build_lookup_tables(void)
{
    /* 1. 圆屏有效弦表 (R=180.0)、外缘 14px 纯黑收边内界弦表 (R=164.0) 与最外 2px 纯黑内界弦表 (R=178.0) */
    const float cx = 179.5f;
    const float cy = 179.5f;
    const float r2_max = LENS_R_OUTER * LENS_R_OUTER;
    const float r2_fade = LENS_OUTER_FADE_R * LENS_OUTER_FADE_R;
    const float r2_black = LENS_OUTER_BLACK_R * LENS_OUTER_BLACK_R;

    for (int y = 0; y < FB_H; y++) {
        float dy = (float)y - cy;
        float rem = r2_max - dy * dy;
        if (rem < 0.0f) {
            s_circle_xmin[y] = FB_W;
            s_circle_xmax[y] = -1;
        } else {
            float half = sqrtf(rem);
            s_circle_xmin[y] = (int16_t)clamp_i32((int)ceilf(cx - half), 0, FB_W - 1);
            s_circle_xmax[y] = (int16_t)clamp_i32((int)floorf(cx + half), 0, FB_W - 1);
        }

        float rem_f = r2_fade - dy * dy;
        if (rem_f < 0.0f) {
            s_outer_fade_xmin[y] = FB_W;
            s_outer_fade_xmax[y] = -1;
        } else {
            float half_f = sqrtf(rem_f);
            s_outer_fade_xmin[y] = (int16_t)clamp_i32((int)ceilf(cx - half_f), 0, FB_W - 1);
            s_outer_fade_xmax[y] = (int16_t)clamp_i32((int)floorf(cx + half_f), 0, FB_W - 1);
        }

        float rem_b = r2_black - dy * dy;
        if (rem_b < 0.0f) {
            s_outer_black_xmin[y] = FB_W;
            s_outer_black_xmax[y] = -1;
        } else {
            float half_b = sqrtf(rem_b);
            s_outer_black_xmin[y] = (int16_t)clamp_i32((int)ceilf(cx - half_b), 0, FB_W - 1);
            s_outer_black_xmax[y] = (int16_t)clamp_i32((int)floorf(cx + half_b), 0, FB_W - 1);
        }
    }

    /* 2. 1024 项高精度平方根表（r²>>5 -> Q4 半径，精度 1/16px） */
    for (int i = 0; i < 1024; i++) {
        float r = sqrtf((float)(i << 5));
        s_sqrt_q4_lut[i] = (uint16_t)clamp_i32((int)lrintf(r * 16.0f), 0, 4095);
    }

    /* 3. 无除法快速 512 极角查表 */
    s_inv_u16[0] = 65535U;
    for (int m = 1; m <= 181; m++) {
        uint32_t inv = (65536U + (uint32_t)(m >> 1)) / (uint32_t)m;
        if (inv > 65535U) {
            inv = 65535U;
        }
        s_inv_u16[m] = (uint16_t)inv;
    }
    const float rad_to_512 = 512.0f / 6.28318530718f;
    for (int k = 0; k <= 64; k++) {
        float a = atanf((float)k / 64.0f) * rad_to_512;
        s_atan_oct[k] = (uint8_t)clamp_i32((int)lrintf(a), 0, 64);
    }

    /* 4. 512 项单位圆表 + 相机镜头暗黑消光壁方位顶光调制表（严格压在纯黑 -> 顶微暗枪灰） */
    const float two_pi_512 = 6.28318530718f / 512.0f;
    for (int i = 0; i < 512; i++) {
        float th = (float)i * two_pi_512;
        float ca = cosf(th);
        float sa = sinf(th);
        s_cos512_q14[i] = (int16_t)lrintf(ca * 16384.0f);
        s_sin512_q14[i] = (int16_t)lrintf(sa * 16384.0f);

        float top_raw = clamp_f32(0.50f - 0.50f * sa, 0.0f, 1.0f);
        float top_light = powf(top_raw, 1.45f);
        float sd = (fabsf(ca) - 0.78f) * (1.0f / 0.28f);
        float side_micro = expf(-(sd * sd)) * 0.14f;
        float combined = clamp_f32(top_light * 0.85f + side_micro, 0.0f, 1.0f);

        s_baffle_top_q8[i] = (uint8_t)clamp_i32((int)lrintf(top_light * 255.0f), 0, 255);
        s_baffle_light_q8[i] = (uint8_t)clamp_i32((int)lrintf(combined * 255.0f), 0, 255);
        s_baffle_inv_w1[i] = 1U;
        s_baffle_inv_w2[i] = 1U;
        s_baffle_inv_w3[i] = 1U;
    }

    /* 5. 暗黑消光壁纵深衰减与台阶口缘微脊曲线（0=靠前口..255=阶梯深根 AO） */
    for (int i = 0; i < 256; i++) {
        float t = (float)i / 255.0f;
        float atten = (1.0f - 0.58f * powf(t, 1.15f)) * (1.0f - 0.45f * smoothstep_f32(0.76f, 1.0f, t));
        float lip = expf(-(((t - 0.055f) / 0.055f) * ((t - 0.055f) / 0.055f)));
        s_baffle_atten_q8[i] = (uint8_t)clamp_i32((int)lrintf(atten * 255.0f), 0, 255);
        s_baffle_lip_q8[i] = (uint8_t)clamp_i32((int)lrintf(lip * 255.0f), 0, 255);
    }

    /* 5B. 预烘焙冷灰阶暗黑镜头消光壁 RGB565 大端直出表（idx=lum+3+dither ∈ [0..63]） */
    for (int i = 0; i < 64; i++) {
        int l_eff = i - 3;
        int r8 = clamp_i32((l_eff * 26) / 32 + 3, 2, 52);
        int g8 = clamp_i32((l_eff * 30) / 32 + 4, 3, 58);
        int b8 = clamp_i32((l_eff * 37) / 32 + 6, 5, 72);
        s_baffle_rgb565_be[i] = bswap16_fast(RGB565_LE((uint32_t)r8, (uint32_t)g8, (uint32_t)b8));
    }

    /* 6. 最外缘 14px 高次纯黑收边曲线（0=r164 -> 32, 224=r178 -> 0 丝滑沉入 #030508） */
    for (int i = 0; i < 256; i++) {
        float t = clamp_f32((float)i / 224.0f, 0.0f, 1.0f);
        float keep = 1.0f - t * t * (0.35f + 0.65f * t);
        s_edge_fade_q5[i] = (uint8_t)clamp_i32((int)lrintf(keep * 32.0f), 0, 32);
    }

    /* 7. 中景实拍流云靠 R1=170 筒壁 22px 宽柔径向羽化表（最外 3px 严格归 0，3..22px 平滑消散） */
    for (int d = 0; d < 24; d++) {
        float cw = clamp_f32(((float)d - 3.0f) / 19.0f, 0.0f, 1.0f);
        float a_mul = cw * cw * (3.0f - 2.0f * cw);
        float sh_mul = 0.28f + 0.72f * cw;
        s_cloud_r1_alpha_q5[d] = (uint8_t)clamp_i32((int)lrintf(a_mul * 32.0f), 0, 32);
        s_cloud_r1_shade_q5[d] = (uint8_t)clamp_i32((int)lrintf(sh_mul * 32.0f), 9, 32);
    }

    /* 8. 谷底 ~20% 暖白轻雾垂直与水平平滑包络表（对齐 EVST v3 预览 y∈[230..350]） */
    for (int i = 0; i < VALLEY_H; i++) {
        float yf = (float)(VALLEY_Y0 + i);
        float vy = smoothstep_f32(230.0f, 290.0f, yf) * smoothstep_f32(352.0f, 312.0f, yf);
        s_valley_y_q5[i] = (uint8_t)clamp_i32((int)lrintf(vy * 32.0f), 0, 32);
    }
    for (int x = 0; x < FB_W; x++) {
        float dx = ((float)x - 179.5f) / 128.0f;
        float h = 0.45f + 0.55f * expf(-(dx * dx));
        s_valley_x_q5[x] = (uint8_t)clamp_i32((int)lrintf(h * 32.0f), 0, 32);
    }

    /* 9. 夜间高寒月夜色温表 */
    for (int r = 0; r < 32; r++) {
        int ro = (r * 54 + 50) / 100;
        s_night_r_lut[r] = (uint16_t)((uint32_t)clamp_i32(ro, 0, 31) << 11);
    }
    for (int g = 0; g < 64; g++) {
        int go = (g * 72 + 50) / 100;
        s_night_g_lut[g] = (uint16_t)((uint32_t)clamp_i32(go, 0, 63) << 5);
    }
    for (int b = 0; b < 32; b++) {
        int bo = (b * 96 + 50) / 100 + 2;
        s_night_b_lut[b] = (uint16_t)clamp_i32(bo, 0, 31);
    }

    /* 10. 256 项定点正弦表 (Q1.14) */
    const float two_pi_256 = 6.28318530718f / 256.0f;
    for (int i = 0; i < 256; i++) {
        s_sin_lut[i] = (int16_t)lrintf(sinf((float)i * two_pi_256) * 16384.0f);
    }

    /* 11. HUD 毛玻璃圆角卡片水平边界 */
    for (int i = 0; i < HUD_CARD_H; i++) {
        int inset = 0;
        if (i < HUD_CARD_R) {
            float dy = (float)(HUD_CARD_R - i) - 0.5f;
            float dx = sqrtf(fmaxf(0.0f, (float)(HUD_CARD_R * HUD_CARD_R) - dy * dy));
            inset = HUD_CARD_R - (int)floorf(dx + 0.5f);
        } else if (i >= HUD_CARD_H - HUD_CARD_R) {
            float dy = (float)(i - (HUD_CARD_H - 1 - HUD_CARD_R)) - 0.5f;
            float dx = sqrtf(fmaxf(0.0f, (float)(HUD_CARD_R * HUD_CARD_R) - dy * dy));
            inset = HUD_CARD_R - (int)floorf(dx + 0.5f);
        }
        if (inset < 0) {
            inset = 0;
        }
        s_hud_xmin[i] = (int16_t)(HUD_CARD_X0 + inset);
        s_hud_xmax[i] = (int16_t)(HUD_CARD_X1 - inset);
    }
}

/**
 * @brief 720x720 -> 480x480 精确 3:2 区域加权滤波（4:2:2:1 / 9），输出大端 RGB565_BE 高清远景图
 */
static void downsample_rgb565_be_720_to_480(const uint16_t *src, uint16_t *dst)
{
    for (uint32_t dy = 0; dy < PAN_COLOR_SIZE; dy++) {
        uint32_t by = (dy >> 1) * 3U;
        uint32_t sy0, sy1, wy0, wy1;
        if ((dy & 1U) == 0U) {
            sy0 = by;
            sy1 = by + 1U;
            wy0 = 2U;
            wy1 = 1U;
        } else {
            sy0 = by + 1U;
            sy1 = by + 2U;
            wy0 = 1U;
            wy1 = 2U;
        }
        const uint16_t *r0 = &src[sy0 * 720U];
        const uint16_t *r1 = &src[sy1 * 720U];
        uint16_t *out = &dst[dy * PAN_COLOR_SIZE];

        for (uint32_t dx = 0; dx < PAN_COLOR_SIZE; dx++) {
            uint32_t bx = (dx >> 1) * 3U;
            uint32_t sx0, sx1, wx0, wx1;
            if ((dx & 1U) == 0U) {
                sx0 = bx;
                sx1 = bx + 1U;
                wx0 = 2U;
                wx1 = 1U;
            } else {
                sx0 = bx + 1U;
                sx1 = bx + 2U;
                wx0 = 1U;
                wx1 = 2U;
            }
            uint16_t p00 = bswap16_fast(r0[sx0]);
            uint16_t p01 = bswap16_fast(r0[sx1]);
            uint16_t p10 = bswap16_fast(r1[sx0]);
            uint16_t p11 = bswap16_fast(r1[sx1]);

            uint32_t w00 = wy0 * wx0;
            uint32_t w01 = wy0 * wx1;
            uint32_t w10 = wy1 * wx0;
            uint32_t w11 = wy1 * wx1;

            uint32_t r = ((p00 >> 11) * w00 + (p01 >> 11) * w01 +
                          (p10 >> 11) * w10 + (p11 >> 11) * w11 + 4U) / 9U;
            uint32_t g = (((p00 >> 5) & 0x3FU) * w00 + ((p01 >> 5) & 0x3FU) * w01 +
                          ((p10 >> 5) & 0x3FU) * w10 + ((p11 >> 5) & 0x3FU) * w11 + 4U) / 9U;
            uint32_t b = ((p00 & 0x1FU) * w00 + (p01 & 0x1FU) * w01 +
                          (p10 & 0x1FU) * w10 + (p11 & 0x1FU) * w11 + 4U) / 9U;

            out[dx] = bswap16_fast((uint16_t)((r << 11) | (g << 5) | b));
        }
    }
}

static void downsample_rgb565_be_bilinear(const uint16_t *src, uint16_t sw, uint16_t sh,
                                          uint16_t *dst, uint16_t dw, uint16_t dh)
{
    for (uint32_t y = 0; y < dh; y++) {
        uint32_t sy_fp = ((y * (uint32_t)(sh - 1U)) << 8) / (uint32_t)(dh - 1U);
        uint32_t sy0 = sy_fp >> 8;
        uint32_t sy1 = (sy0 + 1U < sh) ? (sy0 + 1U) : sy0;
        uint32_t fy = sy_fp & 0xFFU;
        uint32_t iy = 256U - fy;
        const uint16_t *r0 = &src[sy0 * sw];
        const uint16_t *r1 = &src[sy1 * sw];
        uint16_t *out = &dst[y * dw];

        for (uint32_t x = 0; x < dw; x++) {
            uint32_t sx_fp = ((x * (uint32_t)(sw - 1U)) << 8) / (uint32_t)(dw - 1U);
            uint32_t sx0 = sx_fp >> 8;
            uint32_t sx1 = (sx0 + 1U < sw) ? (sx0 + 1U) : sx0;
            uint32_t fx = sx_fp & 0xFFU;
            uint32_t ix = 256U - fx;

            uint16_t p00 = bswap16_fast(r0[sx0]);
            uint16_t p01 = bswap16_fast(r0[sx1]);
            uint16_t p10 = bswap16_fast(r1[sx0]);
            uint16_t p11 = bswap16_fast(r1[sx1]);

            uint32_t w00 = (iy * ix) >> 8;
            uint32_t w01 = (iy * fx) >> 8;
            uint32_t w10 = (fy * ix) >> 8;
            uint32_t w11 = (fy * fx) >> 8;

            uint32_t r = ((p00 >> 11) * w00 + (p01 >> 11) * w01 +
                          (p10 >> 11) * w10 + (p11 >> 11) * w11 + 128U) >> 8;
            uint32_t g = (((p00 >> 5) & 0x3FU) * w00 + ((p01 >> 5) & 0x3FU) * w01 +
                          ((p10 >> 5) & 0x3FU) * w10 + ((p11 >> 5) & 0x3FU) * w11 + 128U) >> 8;
            uint32_t b = ((p00 & 0x1FU) * w00 + (p01 & 0x1FU) * w01 +
                          (p10 & 0x1FU) * w10 + (p11 & 0x1FU) * w11 + 128U) >> 8;
            if (r > 31U) {
                r = 31U;
            }
            if (g > 63U) {
                g = 63U;
            }
            if (b > 31U) {
                b = 31U;
            }
            out[x] = bswap16_fast((uint16_t)((r << 11) | (g << 5) | b));
        }
    }
}

/**
 * @brief 扫描 480x480 远景哈苏珠峰每列天际线 s_peak_sky_y[480]
 *
 * 用于在第 3 阶深底暗环（R0 外、R2 内）精准区分「纯蓝高空 -> 显示第 3 阶暗黑消光壁」
 * 与「珠峰山体 -> 山体扎根 R2=160 绝无底口黑弧缝」。
 */
static void build_peak_skyline_480(const uint16_t *pan480, uint16_t peak_sky_row_src, uint16_t src_h)
{
    uint8_t sky_r[PAN_COLOR_SIZE];
    uint8_t sky_g[PAN_COLOR_SIZE];
    uint8_t sky_b[PAN_COLOR_SIZE];
    static const int k_edge_xs[6] = {10, 22, 36, PAN_COLOR_SIZE - 37, PAN_COLOR_SIZE - 23, PAN_COLOR_SIZE - 11};

    uint32_t last_r = 6U, last_g = 32U, last_b = 76U;
    for (int y = 0; y < PAN_COLOR_SIZE; y++) {
        const uint16_t *row = &pan480[y * PAN_COLOR_SIZE];
        uint32_t rs = 0, gs = 0, bs = 0, cnt = 0;
        for (int k = 0; k < 6; k++) {
            uint16_t c = bswap16_fast(row[k_edge_xs[k]]);
            uint32_t r = ((c >> 11) & 0x1FU) * 255U / 31U;
            uint32_t g = ((c >> 5) & 0x3FU) * 255U / 63U;
            uint32_t b = (c & 0x1FU) * 255U / 31U;
            if (b > r + 20U && r < 72U) {
                rs += r;
                gs += g;
                bs += b;
                cnt++;
            }
        }
        if (cnt > 0U) {
            last_r = rs / cnt;
            last_g = gs / cnt;
            last_b = bs / cnt;
        }
        sky_r[y] = (uint8_t)last_r;
        sky_g[y] = (uint8_t)last_g;
        sky_b[y] = (uint8_t)last_b;
    }

    int y_start = 72;
    if (peak_sky_row_src > 0 && src_h > 0) {
        int mapped = ((int)peak_sky_row_src * PAN_COLOR_SIZE) / (int)src_h - 14;
        y_start = clamp_i32(mapped, 48, 220);
    }

    int max_sky_y = 0;
    for (int x = 0; x < PAN_COLOR_SIZE; x++) {
        int found = (PAN_COLOR_SIZE * 70) / 100;
        for (int y = y_start; y < (PAN_COLOR_SIZE * 82) / 100; y++) {
            uint16_t c = bswap16_fast(pan480[y * PAN_COLOR_SIZE + x]);
            int r = (int)(((c >> 11) & 0x1FU) * 255U / 31U);
            int g = (int)(((c >> 5) & 0x3FU) * 255U / 63U);
            int b = (int)((c & 0x1FU) * 255U / 31U);
            int dr = r - (int)sky_r[y];
            int dg = g - (int)sky_g[y];
            int db = b - (int)sky_b[y];
            int ad = ((dr < 0) ? -dr : dr) + ((dg < 0) ? -dg : dg) + ((db < 0) ? -db : db);
            if (dr > 24 || ad > 64) {
                found = y;
                break;
            }
        }
        s_peak_sky_y[x] = (uint16_t)found;
        if (found > max_sky_y) {
            max_sky_y = found;
        }
    }
    s_peak_sky_ymax = max_sky_y;
}

/**
 * @brief 准备 V3 PSRAM 缓存资产（0 内部 SRAM 大缓存，最大化释放内部堆余量至 ~85~95KB）
 */
static void prepare_v3_caches(void)
{
    /* 1. PSRAM 480x480 精确 3:2 滤波远景主峰高清图（460.8KB，64B 对齐） */
    if (s_assets.color_w > PAN_COLOR_SIZE && s_assets.color_h > PAN_COLOR_SIZE) {
        if (s_peak_pan480 == NULL) {
            size_t pan_bytes = (size_t)PAN_COLOR_SIZE * PAN_COLOR_SIZE * sizeof(uint16_t);
            s_peak_pan480 = (uint16_t *)heap_caps_aligned_alloc(
                64, pan_bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT
            );
            if (s_peak_pan480 == NULL) {
                s_peak_pan480 = (uint16_t *)heap_caps_malloc(
                    pan_bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT
                );
            }
        }
        if (s_peak_pan480 != NULL) {
            s_pan_w = PAN_COLOR_SIZE;
            s_pan_h = PAN_COLOR_SIZE;
            if (s_assets.color_w == 720 && s_assets.color_h == 720) {
                downsample_rgb565_be_720_to_480(s_assets.color_rgb565, s_peak_pan480);
            } else {
                downsample_rgb565_be_bilinear(s_assets.color_rgb565, s_assets.color_w, s_assets.color_h,
                                               s_peak_pan480, PAN_COLOR_SIZE, PAN_COLOR_SIZE);
            }
            build_peak_skyline_480(s_peak_pan480, s_assets.peak_sky_row, s_assets.color_h);
        }
    }

    /* 2. PSRAM 512x220 预展开日间云色表（450.6KB PSRAM，0 内部堆，热循环免 bswap16+SPREAD） */
    memset(s_cloud_row_max_a, 255, sizeof(s_cloud_row_max_a));
    if (s_assets.cloud_alpha != NULL && s_assets.cloud_w >= 32 && s_assets.cloud_h >= 16) {
        int lim_h = (s_assets.cloud_h < MAX_CLOUD_H_LUT) ? (int)s_assets.cloud_h : MAX_CLOUD_H_LUT;
        for (int y = 0; y < lim_h; y++) {
            const uint8_t *row = &s_assets.cloud_alpha[(uint32_t)y * (uint32_t)s_assets.cloud_w];
            uint8_t mx = 0;
            for (int x = 0; x < (int)s_assets.cloud_w; x++) {
                if (row[x] > mx) {
                    mx = row[x];
                }
            }
            s_cloud_row_max_a[y] = mx;
        }
    }

    if (s_assets.cloud_rgb565 != NULL && s_assets.cloud_alpha != NULL &&
        s_assets.cloud_w >= 32 && s_assets.cloud_h >= 16) {
        if (s_cloud_packed != NULL &&
            (s_cloud_pk_w != s_assets.cloud_w || s_cloud_pk_h != s_assets.cloud_h)) {
            heap_caps_free(s_cloud_packed);
            s_cloud_packed = NULL;
        }
        size_t total_px = (size_t)s_assets.cloud_w * (size_t)s_assets.cloud_h;
        if (s_cloud_packed == NULL) {
            s_cloud_packed = (uint32_t *)heap_caps_aligned_alloc(
                64, total_px * sizeof(uint32_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT
            );
            if (s_cloud_packed == NULL) {
                s_cloud_packed = (uint32_t *)heap_caps_malloc(
                    total_px * sizeof(uint32_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT
                );
            }
        }
        if (s_cloud_packed != NULL) {
            s_cloud_pk_w = s_assets.cloud_w;
            s_cloud_pk_h = s_assets.cloud_h;
            /* 单流打包：(raw_a << 16) | rgb565_le，彻底消灭 3 张 PSRAM 表交叉读取的 Cache 颠簸！ */
            for (size_t i = 0; i < total_px; i++) {
                uint16_t le = bswap16_fast(s_assets.cloud_rgb565[i]);
                s_cloud_packed[i] = ((uint32_t)s_assets.cloud_alpha[i] << 16) | (uint32_t)le;
            }
        }
    }

    /* 3. 近景峡谷行最大 Alpha 剪枝表（0 额外像素拷贝，顶部全透明行整行 0 开销跳过） */
    memset(s_fg_row_max_a, 255, sizeof(s_fg_row_max_a));
    if (s_assets.fg_alpha != NULL && s_assets.fg_w >= 32 && s_assets.fg_h >= 16) {
        int lim_h = (s_assets.fg_h < MAX_FG_H_LUT) ? (int)s_assets.fg_h : MAX_FG_H_LUT;
        for (int y = 0; y < lim_h; y++) {
            const uint8_t *row = &s_assets.fg_alpha[(uint32_t)y * (uint32_t)s_assets.fg_w];
            uint8_t mx = 0;
            for (int x = 0; x < (int)s_assets.fg_w; x++) {
                if (row[x] > mx) {
                    mx = row[x];
                }
            }
            s_fg_row_max_a[y] = mx;
        }
    }

    ESP_LOGI(TAG, "V3 caches ready: pan480=%s(%ux%u BE, sky_ymax=%ld), cloud_pk=%s(%ux%u), fg=%s(%ux%u yoff=%d), cl_yoff=%d, int_free=%u B",
             (s_peak_pan480 != NULL) ? "ON" : "OFF", s_pan_w, s_pan_h, (long)s_peak_sky_ymax,
             (s_cloud_packed != NULL) ? "PACKED-1STRM" : "RAW", s_cloud_pk_w, s_cloud_pk_h,
             (s_assets.fg_rgb565 != NULL && s_assets.fg_alpha != NULL) ? "ON" : "NONE",
             s_assets.fg_w, s_assets.fg_h, (int)s_assets.fg_y_offset, (int)s_assets.cloud_y_offset,
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
}

/**
 * @brief 精确计算一对偏心同轴阶梯圆 (内圆 B -> 外圆 A) 沿 512 极角方向的环宽倒数 Q12 表
 */
static void fill_ring_inv_w_lut(uint16_t *dst_inv_w,
                                float r_out, float cx_out, float cy_out,
                                float r_in, float cx_in, float cy_in)
{
    const float vx = cx_out - cx_in;
    const float vy = cy_out - cy_in;
    const float v2 = vx * vx + vy * vy;
    const float ro2 = r_out * r_out;

    for (int i = 0; i < 512; i++) {
        float ca = (float)s_cos512_q14[i] * (1.0f / 16384.0f);
        float sa = (float)s_sin512_q14[i] * (1.0f / 16384.0f);
        float udotv = ca * vx + sa * vy;
        float disc = ro2 - (v2 - udotv * udotv);
        float s = udotv + sqrtf((disc > 1.0f) ? disc : 1.0f);
        float w = s - r_in;
        if (w < 1.5f) {
            w = 1.5f;
        }
        /* d_in_q4 * inv_w_q12 >> 12 = 255 * d_in / w */
        float inv_q12 = (255.0f / (w * 16.0f)) * 4096.0f;
        dst_inv_w[i] = (uint16_t)clamp_i32((int)lrintf(inv_q12), 1, 65535);
    }
}

/**
 * @brief 按当前离轴偏移 (eye_x, eye_y) 与推镜进度 zoom_t 刷新 3 道偏心消光暗环极角宽表
 */
static void update_baffle_polar_luts(float eye_x, float eye_y, float zoom_t,
                                     float r1, float r2, float r0)
{
    if (s_baffle_lut_valid &&
        fabsf(eye_x - s_baffle_lut_ex) < 0.08f &&
        fabsf(eye_y - s_baffle_lut_ey) < 0.08f &&
        fabsf(zoom_t - s_baffle_lut_zt) < 0.004f) {
        return;
    }

    const float c1x = -0.34f * eye_x, c1y = -0.34f * eye_y;
    const float c2x = -0.66f * eye_x, c2y = -0.66f * eye_y;
    const float c0x = -1.00f * eye_x, c0y = -1.00f * eye_y;

    fill_ring_inv_w_lut(s_baffle_inv_w1, LENS_R_OUTER, 0.0f, 0.0f, r1, c1x, c1y);
    fill_ring_inv_w_lut(s_baffle_inv_w2, r1, c1x, c1y, r2, c2x, c2y);
    fill_ring_inv_w_lut(s_baffle_inv_w3, r2, c2x, c2y, r0, c0x, c0y);

    s_baffle_lut_valid = true;
    s_baffle_lut_ex = eye_x;
    s_baffle_lut_ey = eye_y;
    s_baffle_lut_zt = zoom_t;
}

/* ============================================================================
 * 对外公共 API 实现（签名 100% 保持不变）
 * ============================================================================ */

esp_err_t everest_renderer_init(const everest_assets_t *assets)
{
    if (assets == NULL || assets->color_rgb565 == NULL ||
        assets->color_w < 64 || assets->color_h < 64) {
        ESP_LOGE(TAG, "Invalid everest_assets_t parameters");
        return ESP_ERR_INVALID_ARG;
    }

    s_assets = *assets;
    s_cleared_fb_count = 0;
    s_cleared_fbs[0] = NULL;
    s_cleared_fbs[1] = NULL;
    s_baffle_lut_valid = false;
    s_cloud_a5_lut_op = 0xFFFFFFFFU;

    if (!s_initialized) {
        build_lookup_tables();
        snow_init_particles();

        s_done_sem = xSemaphoreCreateBinaryStatic(&s_done_sem_buf);
        if (s_done_sem == NULL) {
            ESP_LOGE(TAG, "Failed to create render sync semaphore");
            return ESP_ERR_NO_MEM;
        }

        int caller_core = xPortGetCoreID();
        s_worker_core = (caller_core == 0) ? 1 : 0;

        BaseType_t ok = xTaskCreatePinnedToCore(
            render_worker_task,
            "everest_ren_w",
            WORKER_STACK_BYTES,
            NULL,
            WORKER_TASK_PRIO,
            &s_worker_task,
            s_worker_core
        );
        if (ok != pdPASS) {
            s_worker_task = NULL;
            ESP_LOGW(TAG, "Dual-core worker task creation failed, falling back to single-core");
        } else {
            ESP_LOGI(TAG, "V3 Multi-Plane Dark-Lens dual-core renderer ready (caller core=%d, worker core=%d)",
                     caller_core, s_worker_core);
        }
        s_initialized = true;
    }

    prepare_v3_caches();

    ESP_LOGI(TAG, "Assets bound (EVST v%u): peak_img=%ux%u, cloud=%ux%u(rgb=%d), fg=%ux%u, peak=(%u,%u), sky_row=%u, flash=%d",
             (unsigned)s_assets.format_version,
             s_assets.color_w, s_assets.color_h,
             s_assets.cloud_w, s_assets.cloud_h, (s_assets.cloud_rgb565 != NULL) ? 1 : 0,
             s_assets.fg_w, s_assets.fg_h,
             s_assets.peak_x, s_assets.peak_y, s_assets.peak_sky_row,
             (int)s_assets.from_flash);

    return ESP_OK;
}

void everest_renderer_toggle_zoom(void)
{
    bool cur = atomic_load(&s_zoom_target);
    atomic_store(&s_zoom_target, !cur);
}

bool everest_renderer_is_zoomed(void)
{
    return atomic_load(&s_zoom_target);
}

void everest_renderer_render_frame(uint16_t *fb_rgb565_be,
                                   const imu_pose_t *pose,
                                   const everest_weather_t *weather,
                                   float dt_sec,
                                   float fps)
{
    if (!s_initialized || fb_rgb565_be == NULL || s_assets.color_rgb565 == NULL) {
        return;
    }

    const int64_t t0_us = esp_timer_get_time();

    /* 1. 限幅帧间隔防止异常跳变 */
    float dt = clamp_f32(dt_sec, 0.001f, 0.100f);

    /* 2. 1.25s Cubic Ease-In-Out 穿筒推镜动画 */
    float z_goal = atomic_load(&s_zoom_target) ? 1.0f : 0.0f;
    float z_step = dt / ZOOM_DURATION_SEC;
    if (s_zoom_raw < z_goal) {
        s_zoom_raw += z_step;
        if (s_zoom_raw > z_goal) {
            s_zoom_raw = z_goal;
        }
    } else if (s_zoom_raw > z_goal) {
        s_zoom_raw -= z_step;
        if (s_zoom_raw < z_goal) {
            s_zoom_raw = z_goal;
        }
    }

    float z = s_zoom_raw;
    float zoom_t;
    if (z < 0.5f) {
        zoom_t = 4.0f * z * z * z;
    } else {
        float inv = 1.0f - z;
        zoom_t = 1.0f - 4.0f * inv * inv * inv;
    }

    /* 3. ±15° 极速跟手 IMU 映射（高跟手响应，轻歪手腕即见震撼三层错位与 3 道暗环拉开） */
    float target_roll;
    float target_pitch;
    if (pose != NULL && pose->valid && isfinite(pose->roll_deg) && isfinite(pose->pitch_deg)) {
        target_roll = clamp_f32(pose->roll_deg, -IMU_MAX_ANGLE_DEG, IMU_MAX_ANGLE_DEG) / IMU_MAX_ANGLE_DEG;
        target_pitch = clamp_f32(pose->pitch_deg, -IMU_MAX_ANGLE_DEG, IMU_MAX_ANGLE_DEG) / IMU_MAX_ANGLE_DEG;
    } else {
        /* 传感器失效时的轻柔 3D 巡航呼吸微摆 */
        s_idle_phase += dt * 30.0f;
        if (s_idle_phase >= 256.0f) {
            s_idle_phase -= 256.0f;
        }
        int p1 = ((int)s_idle_phase) & 255;
        int p2 = ((int)(s_idle_phase * 0.7f + 64.0f)) & 255;
        target_roll = (float)s_sin_lut[p1] * (0.24f / 16384.0f);
        target_pitch = (float)s_sin_lut[p2] * (0.16f / 16384.0f);
    }

    float imu_alpha = clamp_f32(dt * 45.0f, 0.65f, 0.92f);
    s_smooth_roll += (target_roll - s_smooth_roll) * imu_alpha;
    s_smooth_pitch += (target_pitch - s_smooth_pitch) * imu_alpha;

    /* 4. 3 道偏心暗黑镜头消光圆几何（满行程 eye = ±28 px，严格矢量模长护栏永不交叉） */
    float max_eye = LENS_MAX_EYE_PAN + (LENS_MAX_EYE_ZOOM - LENS_MAX_EYE_PAN) * zoom_t;
    float eye_x = s_smooth_roll * max_eye;
    float eye_y = s_smooth_pitch * max_eye * 0.88f;
    float eye_mag2 = eye_x * eye_x + eye_y * eye_y;
    if (eye_mag2 > max_eye * max_eye) {
        float scale_e = max_eye / sqrtf(eye_mag2);
        eye_x *= scale_e;
        eye_y *= scale_e;
    }
    float eye_mag = sqrtf(eye_x * eye_x + eye_y * eye_y);

    float r1 = LENS_R1_PAN + 26.0f * zoom_t;
    float r2 = LENS_R2_PAN + 36.0f * zoom_t;
    float r0 = LENS_R0_PAN + 48.0f * zoom_t;
    /* 当最深底口环 R0 均完全扩出屏幕外缘 R_outer=180 时彻底关闭 3 阶暗环零开销 */
    bool baffle_visible = ((r0 - eye_mag) < (LENS_R_OUTER - 0.5f));
    if (baffle_visible) {
        update_baffle_polar_luts(eye_x, eye_y, zoom_t, r1, r2, r0);
    }

    /* 5. Layer 1：远景哈苏珠峰双级 1:1 纹理与焦点轨迹（全景 480x480 1:1 / 推镜 720x720 1:1） */
    const float cw_f = (float)s_assets.color_w;
    const float ch_f = (float)s_assets.color_h;
    const float base_ratio = ((cw_f < ch_f) ? cw_f : ch_f) / (float)FB_W;

    const float scale_pan = base_ratio * 0.75f;  /* 720 -> 1.50 (480 空间严格 1.000) */
    const float scale_zoom = base_ratio * 0.50f; /* 720 -> 1.00 (720 原画严格 1:1 清晰度) */
    const float cur_scale = scale_pan + (scale_zoom - scale_pan) * zoom_t;

    const float pan_cx = cw_f * 0.500f;
    const float pan_cy = ch_f * 0.465f; /* 峰尖居于 V 谷中央偏上，高空留足 3 道暗环与纯蓝天 */
    float peak_x = (s_assets.peak_x > 0 && s_assets.peak_x < s_assets.color_w)
                       ? (float)s_assets.peak_x : pan_cx;
    float peak_y = (s_assets.peak_y > 0 && s_assets.peak_y < s_assets.color_h)
                       ? (float)s_assets.peak_y : (ch_f * 0.34f);

    float half_span_zoom = (float)FB_HALF_W * scale_zoom + 12.0f * scale_zoom;
    float min_cx = (half_span_zoom < cw_f * 0.48f) ? half_span_zoom : (cw_f * 0.48f);
    float min_cy = (half_span_zoom < ch_f * 0.48f) ? half_span_zoom : (ch_f * 0.48f);
    float goal_cx = clamp_f32(peak_x, min_cx, cw_f - 1.0f - min_cx);
    float goal_cy = clamp_f32(peak_y - 36.0f * scale_zoom, min_cy, ch_f - 1.0f - min_cy);

    float cur_cx = pan_cx + (goal_cx - pan_cx) * zoom_t;
    float cur_cy = pan_cy + (goal_cy - pan_cy) * zoom_t;

    const bool use_pan480 = (s_peak_pan480 != NULL) && (cur_scale >= 1.26f);
    const uint16_t *active_bg = use_pan480 ? s_peak_pan480 : s_assets.color_rgb565;
    const uint16_t active_bg_w = use_pan480 ? s_pan_w : s_assets.color_w;
    const uint16_t active_bg_h = use_pan480 ? s_pan_h : s_assets.color_h;
    const float bg_ratio_x = (float)active_bg_w / cw_f;
    const float bg_ratio_y = (float)active_bg_h / ch_f;
    const float bg_step = cur_scale * bg_ratio_x;
    const float bg_z_mul = 0.78f + (0.30f - 0.78f) * zoom_t;

    /* 6. Layer 2：中景横向无缝实拍流云（z=0.50，16~40 px/s 肉眼清晰飘动并联动实时风速风向） */
    const float wind_kmh = (weather != NULL && isfinite(weather->wind_speed_kmh))
                               ? clamp_f32(weather->wind_speed_kmh, 0.0f, 140.0f) : 36.0f;
    const float wind_dir = (weather != NULL && isfinite(weather->wind_dir_deg))
                               ? weather->wind_dir_deg : 270.0f;
    const uint8_t cloud_pct = (weather != NULL) ? weather->cloud_cover_pct : 45;
    const bool is_day = (weather != NULL) ? weather->is_day : true;

    const bool has_cloud = (s_assets.cloud_alpha != NULL) &&
                           (s_assets.cloud_w >= 32) && (s_assets.cloud_h >= 16);
    const float cl_w_f = has_cloud ? (float)s_assets.cloud_w : 512.0f;

    int wind_idx = ((int)lrintf(wind_dir * (256.0f / 360.0f))) & 255;
    float sin_dir = (float)s_sin_lut[wind_idx] * (1.0f / 16384.0f);
    float horz_sign = -sin_dir; /* 西风 270° -> +1 向右流淌 */
    if (horz_sign > -0.35f && horz_sign < 0.35f) {
        horz_sign = (horz_sign >= 0.0f) ? 0.35f : -0.35f;
    }
    /* 确保静止握持 1 秒即可清晰看见真实大云缓缓流淌：基础 18 px/s，随风速加速至 ~42 px/s */
    float cloud_speed_px = 18.0f + wind_kmh * 0.24f;
    float cloud_vx = horz_sign * cloud_speed_px;
    if (cloud_vx > -16.0f && cloud_vx < 16.0f) {
        cloud_vx = (cloud_vx >= 0.0f) ? 16.0f : -16.0f;
    }
    /* 视觉向右飘 -> 纹理采样起始 U 递减 */
    s_cloud_scroll_u -= cloud_vx * dt;
    while (s_cloud_scroll_u < 0.0f) {
        s_cloud_scroll_u += cl_w_f;
    }
    while (s_cloud_scroll_u >= cl_w_f) {
        s_cloud_scroll_u -= cl_w_f;
    }

    float cl_op_pan = 0.84f + 0.16f * ((float)cloud_pct / 100.0f);
    float cl_op = cl_op_pan + (0.30f - cl_op_pan) * zoom_t;
    uint32_t cloud_opacity_q8 = (uint32_t)clamp_i32((int)lrintf(cl_op * 256.0f), 0, 256);

    /* 7. 确保新帧缓冲圆外 21.5% 死区已清黑 */
    ensure_deadzone_cleared(fb_rgb565_be);

    /* 8. 填充双核共享只读帧上下文 */
    render_frame_ctx_t *ctx = &s_frame_ctx;
    ctx->fb_be = fb_rgb565_be;

    ctx->bg_rgb565 = active_bg;
    ctx->bg_w = active_bg_w;
    ctx->bg_h = active_bg_h;
    ctx->bg_w_max = (int32_t)active_bg_w - 1;
    ctx->bg_h_max = (int32_t)active_bg_h - 1;
    ctx->bg_step_fp = (int32_t)lrintf(bg_step * 65536.0f);
    ctx->bg_u0_fp = (int32_t)lrintf(((cur_cx * bg_ratio_x) + (bg_z_mul * eye_x - (float)FB_HALF_W) * bg_step) * 65536.0f);
    ctx->bg_v0_fp = (int32_t)lrintf(((cur_cy * bg_ratio_y) + (bg_z_mul * eye_y - (float)FB_HALF_H) * bg_step) * 65536.0f);
    ctx->bg_is_pan480 = use_pan480;

    /* 3 道偏心消光暗环几何参数 */
    ctx->c1_x = FB_HALF_W - (int32_t)lrintf(0.34f * eye_x);
    ctx->c1_y = FB_HALF_H - (int32_t)lrintf(0.34f * eye_y);
    ctx->r1_sq = (int32_t)lrintf(r1 * r1);
    ctx->r1_q4 = (int32_t)lrintf(r1 * 16.0f);
    float r1_f = (r1 > 22.0f) ? (r1 - 22.0f) : 0.0f;
    ctx->r1_feather_sq = (int32_t)lrintf(r1_f * r1_f);

    ctx->c2_x = FB_HALF_W - (int32_t)lrintf(0.66f * eye_x);
    ctx->c2_y = FB_HALF_H - (int32_t)lrintf(0.66f * eye_y);
    ctx->r2_sq = (int32_t)lrintf(r2 * r2);
    ctx->r2_q4 = (int32_t)lrintf(r2 * 16.0f);
    float r2_a = (r2 > 7.5f) ? (r2 - 7.5f) : 0.0f;
    ctx->r2_ao_sq = (int32_t)lrintf(r2_a * r2_a);

    ctx->c0_x = FB_HALF_W - (int32_t)lrintf(eye_x);
    ctx->c0_y = FB_HALF_H - (int32_t)lrintf(eye_y);
    ctx->r0_sq = (int32_t)lrintf(r0 * r0);
    ctx->r0_q4 = (int32_t)lrintf(r0 * 16.0f);
    float r0_a = (r0 > 11.5f) ? (r0 - 11.5f) : 0.0f;
    ctx->r0_ao_sq = (int32_t)lrintf(r0_a * r0_a);

    ctx->baffle_visible = baffle_visible;

    /* 中景实拍流云配置（EVST v3 采用精确 1:1 水平与垂直行映射，基准 Y = cloud_y_offset = 136） */
    ctx->cloud_enabled = has_cloud && (cloud_opacity_q8 > 4U);
    if (ctx->cloud_enabled) {
        const float cl_z_mul = 0.50f + (0.18f - 0.50f) * zoom_t;
        const float base_yoff = (s_assets.format_version >= 3 && s_assets.cloud_y_offset > 0)
                                    ? (float)s_assets.cloud_y_offset : 136.0f;
        const float cl_y0 = base_yoff + (238.0f - base_yoff) * zoom_t - cl_z_mul * eye_y;
        float du_cl, dv_cl;
        if (s_assets.format_version >= 3) {
            /* EVST v3 512x220 专配真机 1:1 映射（推镜时轻微向外放大飘散） */
            du_cl = 1.0f - 0.18f * zoom_t;
            dv_cl = 1.0f - 0.14f * zoom_t;
        } else {
            du_cl = (cl_w_f / 460.0f) * (1.0f - 0.22f * zoom_t);
            dv_cl = ((float)(s_assets.cloud_h - 1)) / 200.0f;
        }

        /* 仅当云层不透明度变化时刷新 256B L1 查表，消灭热循环每像素乘法与双层 if */
        if (s_cloud_a5_lut_op != cloud_opacity_q8) {
            for (uint32_t a = 0; a < 256U; a++) {
                if (a <= 4U) {
                    s_cloud_a5_lut[a] = 0U;
                } else {
                    uint32_t a5 = (a * cloud_opacity_q8 + 1024U) >> 11;
                    s_cloud_a5_lut[a] = (uint8_t)((a5 > 32U) ? 32U : a5);
                }
            }
            s_cloud_a5_lut_op = cloud_opacity_q8;
        }

        ctx->cloud_alpha = s_assets.cloud_alpha;
        ctx->cloud_rgb565 = s_assets.cloud_rgb565;
        ctx->cloud_packed = s_cloud_packed;
        ctx->cloud_w = s_assets.cloud_w;
        ctx->cloud_h = s_assets.cloud_h;
        ctx->cloud_h_max = (int32_t)s_assets.cloud_h - 1;
        ctx->cloud_pow2_w = is_power_of_two(s_assets.cloud_w);
        ctx->cloud_mask_x = (uint32_t)s_assets.cloud_w - 1U;
        ctx->cloud_has_color = (s_assets.cloud_rgb565 != NULL);
        ctx->cloud_du_fp = (int32_t)lrintf(du_cl * 65536.0f);
        ctx->cloud_dv_fp = (int32_t)lrintf(dv_cl * 65536.0f);
        ctx->cloud_u0_fp = (int32_t)lrintf((s_cloud_scroll_u + (cl_z_mul * eye_x) * du_cl) * 65536.0f);
        ctx->cloud_v0_fp = (int32_t)lrintf((-cl_y0 * dv_cl) * 65536.0f);
        ctx->cloud_opacity_q8 = cloud_opacity_q8;

        uint16_t fb_cl_le = is_day ? RGB565_LE(242, 240, 238) : RGB565_LE(120, 148, 190);
        ctx->cloud_fallback_sp = RGB565_SPREAD(fb_cl_le);
    }

    /* Layer 3：近景昆布冰川 V 型峡谷（z=0.24，推镜时平滑向下方两侧退场让出 1:1 珠峰特写） */
    const bool has_fg = (s_assets.fg_rgb565 != NULL && s_assets.fg_alpha != NULL &&
                         s_assets.fg_w >= 64 && s_assets.fg_h >= 32);
    float fg_vis = has_fg ? (1.0f - smoothstep_f32(0.0f, 0.72f, zoom_t)) : 0.0f;
    uint32_t fg_vis_q5 = (uint32_t)clamp_i32((int)lrintf(fg_vis * 32.0f), 0, 32);
    ctx->fg_enabled = has_fg && (fg_vis_q5 > 0U);
    if (ctx->fg_enabled) {
        float fg_scale = 1.0f - 0.24f * zoom_t; /* 推镜时向两侧放大展开退场 */
        float fg_drop_y = 56.0f * zoom_t;       /* 推镜时向下方沉出视野 */
        float fg_full_cx = (float)s_assets.fg_w * 0.500f;
        float fg_full_cy = (float)s_assets.fg_w * 0.505f;
        float fg_local_cy = fg_full_cy - (float)s_assets.fg_y_offset;

        ctx->fg_rgb565 = s_assets.fg_rgb565;
        ctx->fg_alpha = s_assets.fg_alpha;
        ctx->fg_w = s_assets.fg_w;
        ctx->fg_h = s_assets.fg_h;
        ctx->fg_w_max = (int32_t)s_assets.fg_w - 1;
        ctx->fg_h_max = (int32_t)s_assets.fg_h - 1;
        ctx->fg_step_fp = (zoom_t < 0.001f) ? 65536 : (int32_t)lrintf(fg_scale * 65536.0f);
        ctx->fg_u0_fp = (int32_t)lrintf((fg_full_cx + (0.24f * eye_x) - (float)FB_HALF_W * fg_scale) * 65536.0f);
        ctx->fg_v0_fp = (int32_t)lrintf((fg_local_cy + (0.24f * eye_y) - ((float)FB_HALF_H + fg_drop_y) * fg_scale) * 65536.0f);
        ctx->fg_vis_q5 = fg_vis_q5;
    }

    /* 谷底 ~18% 暖白晨雾前溢权重（全景拉满柔化衔接前后光影，推镜随近景峡谷同步退场） */
    ctx->valley_mist_q8 = (uint32_t)clamp_i32((int)lrintf(fg_vis * 256.0f), 0, 256);
    ctx->is_day = is_day;

    /* 9. 内存屏障 + 双核 4 行交错协同渲染（零伪共享 + 共享 64KB MSPI D-Cache） */
    __sync_synchronize();
    const int64_t t1_us = esp_timer_get_time();

    int64_t bg_us = 0, wall_us = 0, cloud_us = 0, fg_us = 0;
    const bool sample_sub = ((s_prof_frames & 15U) == 0U);
    if (s_worker_task != NULL && s_done_sem != NULL) {
        xTaskNotifyGive(s_worker_task);
        if (sample_sub) {
            render_stripes(ctx, 0, 0, &bg_us, &wall_us, &cloud_us, &fg_us);
        } else {
            render_stripes(ctx, 0, 0, NULL, NULL, NULL, NULL);
        }
        xSemaphoreTake(s_done_sem, portMAX_DELAY);
    } else {
        if (sample_sub) {
            render_stripes(ctx, -1, 0, &bg_us, &wall_us, &cloud_us, &fg_us);
        } else {
            render_stripes(ctx, -1, 0, NULL, NULL, NULL, NULL);
        }
    }
    const int64_t t2_us = esp_timer_get_time();

    /* 10. 极克制稀疏近景微雪粒子 */
    snow_update_and_draw(fb_rgb565_be, weather, dt, eye_x, eye_y);
    const int64_t t3_us = esp_timer_get_time();

    /* 11. 山顶毛玻璃 Open-Meteo 气象 HUD（zoom_t > 0.55 平滑淡入）与左下微弱 FPS */
    hud_draw_summit_card(fb_rgb565_be, weather, zoom_t);
    hud_draw_fps_indicator(fb_rgb565_be, fps, zoom_t);
    const int64_t t4_us = esp_timer_get_time();

    /* 12. 5 秒细分性能遥测（total / prep / stripes [bg cloud fg wall] / snow / hud） */
    s_prof_prep_us += (t1_us - t0_us);
    s_prof_stripes_us += (t2_us - t1_us);
    if (sample_sub) {
        s_prof_bg_us += bg_us;
        s_prof_wall_us += wall_us;
        s_prof_cloud_us += cloud_us;
        s_prof_fg_us += fg_us;
        s_prof_sub_frames++;
    }
    s_prof_snow_us += (t3_us - t2_us);
    s_prof_hud_us += (t4_us - t3_us);
    s_prof_frames++;
    if (s_prof_last_us == 0) {
        s_prof_last_us = t4_us;
        ESP_LOGI(TAG, "First frame fb_be probe: sky(180,60)=0x%04X peak(180,120)=0x%04X mid(180,180)=0x%04X fg(180,300)=0x%04X",
                 (unsigned)fb_rgb565_be[60 * FB_W + 180],
                 (unsigned)fb_rgb565_be[120 * FB_W + 180],
                 (unsigned)fb_rgb565_be[180 * FB_W + 180],
                 (unsigned)fb_rgb565_be[300 * FB_W + 180]);
    } else if ((t4_us - s_prof_last_us) >= 5000000LL && s_prof_frames > 0U) {
        float inv_f = 1.0f / (1000.0f * (float)s_prof_frames);
        float inv_sub = (s_prof_sub_frames > 0U) ? (1.0f / (1000.0f * (float)s_prof_sub_frames)) : 0.0f;
        float prep_ms = (float)s_prof_prep_us * inv_f;
        float stripes_ms = (float)s_prof_stripes_us * inv_f;
        float bg_ms = (float)s_prof_bg_us * inv_sub;
        float cloud_ms = (float)s_prof_cloud_us * inv_sub;
        float fg_ms = (float)s_prof_fg_us * inv_sub;
        float wall_ms = (float)s_prof_wall_us * inv_sub;
        float snow_ms = (float)s_prof_snow_us * inv_f;
        float hud_ms = (float)s_prof_hud_us * inv_f;
        ESP_LOGI(TAG, "[ren_prof] total=%.1fms (prep=%.2f stripes=%.1f [bg=%.1f cloud=%.1f fg=%.1f wall=%.1f] snow=%.2f hud=%.2f) pan480=%d baffle=%d cl_u=%.0f eye=(%.1f,%.1f) px=(%04X,%04X,%04X,%04X)",
                 prep_ms + stripes_ms + snow_ms + hud_ms,
                 prep_ms, stripes_ms, bg_ms, cloud_ms, fg_ms, wall_ms, snow_ms, hud_ms,
                 (int)ctx->bg_is_pan480, (int)ctx->baffle_visible, s_cloud_scroll_u, eye_x, eye_y,
                 (unsigned)fb_rgb565_be[60 * FB_W + 180],
                 (unsigned)fb_rgb565_be[120 * FB_W + 180],
                 (unsigned)fb_rgb565_be[180 * FB_W + 180],
                 (unsigned)fb_rgb565_be[300 * FB_W + 180]);
        s_prof_last_us = t4_us;
        s_prof_prep_us = 0;
        s_prof_stripes_us = 0;
        s_prof_bg_us = 0;
        s_prof_wall_us = 0;
        s_prof_cloud_us = 0;
        s_prof_fg_us = 0;
        s_prof_snow_us = 0;
        s_prof_hud_us = 0;
        s_prof_frames = 0;
        s_prof_sub_frames = 0;
    }
}
