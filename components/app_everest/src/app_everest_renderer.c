/**
 * @file app_everest_renderer.c
 * @brief 珠峰 V4「球内微缩珠峰（Sphere Diorama）」双核渲染引擎实现
 *
 * 【所属分层】App（应用表现层，components/app_everest）
 * 【核心职责】
 *   在 ESP32-S3（双核 240MHz + 16MB Octal PSRAM + 360x360 圆屏 RGB565 大端）上，以
 *   零外部图形库依赖、热循环零浮点/零除法/零超越函数的方式，实现「把孤峰放进玻璃球体」
 *   的立体沉浸视觉效果（完全消除 V3 的望远镜/黑环窗户感）：
 *
 *   1. Layer 0 — 程序化午夜藏蓝球腔背板（z=1.00，R_BACK=142.0，圆心 179.5 - 1.00*eye）：
 *      - 0 PSRAM 纹理访存，中心偏上 #0D2558 -> 四周 #040E2A（夜间 #071638 -> #030A1C），
 *        近 R_BACK 边界 10px 投影 AO + 4x4 Bayer 有序抖动 0 色带。
 *   2. Layer 1 — 连续光滑圆球/亚克力内腔壁（z∈[0,1]，R_BACK=142.0 -> R_WALL_OUT=175.5）：
 *      - 单张 512 极角环宽倒数表（替代 V3 的 3 张），满行程 LENS_MAX_EYE_PAN=30.0（永不穿帮）；
 *      - 深烟灰蓝基底 #0A0F1A，顶部/侧上冷灰蓝漫反射（最高约 #2A3B54），左右侧微妙切向导光，
 *        近内底圆平滑收暗 AO，4x4 Bayer 抖动 0 色带；
 *      - 内底圆 R_BACK ±1.5px 叠加克制细腻的冷蓝倒角高光线（顶/侧微亮、底隐暗）。
 *   3. Layer 2 — 独立抠像微缩珠峰孤峰（z=0.52，裁于 R_INNER_CLIP=174.5）：
 *      - PSRAM 480x480 Premultiplied-Alpha 3:2 精确滤波双缓冲 + 行非透明区间剪枝；
 *      - 倾斜时实实在在越过内底圆边缘、遮挡在光滑球腔内壁前方；
 *      - 4 像素块 32-bit Alpha 极速核（全透明 1 指令跳 4px、全实心零 bswap16 直拷 4px）；
 *      - 推镜平滑过渡至 720x720 1:1 全高清原画（保留 peak_alpha 叠于午夜藏蓝高空）。
 *   4. Layer 3 — 缠绕山腰的蓬松暖粉白流云（z=0.38，裁于 R_CLOUD=173.5 + 18px 宽柔羽化）：
 *      - 单流打包 `(raw_a << 16) | rgb565_le` 极速 1:1 渲染核，推镜透明度柔和降至 ~0.26。
 *   5. Layer 4 — 极低矮球底暗蓝雪麓底座（z=0.25）：
 *      - 4 像素块极速近景核（顶部 ~80% 整行跳过），兼容 EVST v4 (460x160, yoff=300) 与 v3 (460x280)。
 *   6. Layer 5 — 最前景球面玻璃外壳（z=0.00）：
 *      - R∈[173.0, 177.5] 细腻透明玻璃厚壁折光唇边 + R∈[177.5, 180.0] 抗锯齿沉入 #030508；
 *      - 顶弧 y∈[14..66] 极克制玻璃球面新月反光（a5∈[0..4]，最高 ~10%~12%），推镜淡出。
 */

#include "app_everest_renderer.h"

#include <math.h>
#include <stdatomic.h>
#include <stdio.h>
#include <string.h>

#ifdef __wasm__
#include <stdlib.h>
#define IRAM_ATTR
#define heap_caps_aligned_alloc(a, n, flags) aligned_alloc(a, n)
#define heap_caps_malloc(n, flags)           malloc(n)
#define heap_caps_free                       free
#define esp_timer_get_time()                 0LL
#define ESP_LOGI(...)                        ((void)0)
#define ESP_LOGW(...)                        ((void)0)
#define ESP_LOGE(...)                        ((void)0)
#else
#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#endif

#ifndef __wasm__
static const char *TAG = "everest_ren";
#endif

/* ============================================================================
 * 常量与基础定点/色彩宏定义
 * ============================================================================ */

#define FB_W      EVEREST_RENDER_WIDTH
#define FB_H      EVEREST_RENDER_HEIGHT
#define FB_HALF_W (FB_W / 2)
#define FB_HALF_H (FB_H / 2)

/* 4 行交错条带：4 * 360 * 2B = 2,880 B = 45 * 64 B，严格 64B 对齐零伪共享 */
#define PARALLEL_STRIPE_H 4

/* V4 球内微缩珠峰光学几何参数（中心 179.5，R_OUTER = 180.0） */
#define LENS_R_OUTER        180.0f
#define LENS_R_BLACK_SOLID  179.0f /* 最外 1px 直接 32-bit 填纯黑 #030508 */
#define LENS_R_RIM_FADE_IN  177.5f /* [177.5, 180.0] 抗锯齿沉入 #030508 贴合物理黑框 */
#define LENS_R_WALL_OUT     175.5f /* 连续光滑钢琴黑暗腔内壁外沿 */
#define LENS_R_INNER_CLIP   174.8f /* 孤峰与球底雪麓裁剪内口（严格大于 R_BACK=152） */
#define LENS_R_CLOUD_Z      167.5f /* z=0.38 3D 偏心球腔截面流云裁剪圆 */
#define LENS_R_GLASS_LIP_IN 174.0f /* 蓝宝石级极细透明玻璃折光唇边内沿 [174.4, 177.8] */
#define LENS_R_BACK_PAN     152.0f /* 午夜钴蓝球腔背板半径 (z=1.00，收窄宽管感) */

#define LENS_MAX_EYE_PAN  21.5f /* ±15° 满行程（175.5 - 152.0 = 23.5px > 21.5px 永不穿帮） */
#define LENS_MAX_EYE_ZOOM 5.5f  /* 推镜到山顶后保留细腻微呼吸视差 */
#define IMU_MAX_ANGLE_DEG 15.0f /* ±15° 满行程极速跟手 */
#define ZOOM_DURATION_SEC 1.25f /* 点击穿镜时长（秒） */

/* 缓存尺寸上限 */
#define PAN_COLOR_SIZE  480  /* 480x480 PSRAM 全景双缓冲 */
#define MAX_PEAK_FULL_H 1024 /* 孤峰全尺寸原画行剪枝表上限 */
#define MAX_CLOUD_H_LUT 320  /* 云带行最大 Alpha 剪枝表上限 */
#define MAX_FG_H_LUT    512  /* 雪麓底座行最大 Alpha 剪枝表上限 */

/* 云海靠球壁 9px 极窄洁净亮白纯 Alpha 径向消散羽化 */
#define CLOUD_FEATHER_PX 9

/* 玻璃外唇边与沉黑查找表：以 2x 坐标 (dx2^2 + dy2^2) >> 7 索引 */
#define LIP_LUT_BASE 928U /* (2 * 172.3)^2 >> 7 ≈ 928 */
#define LIP_LUT_LEN  128U /* 覆盖至 (2 * 183.7)^2 >> 7 ≈ 1055 */

/* 顶弧极克制玻璃球面柔弧反光（y ∈ [4..76]，8-bit 连续渐变溶入球腔顶部） */
#define GLINT_Y0 4
#define GLINT_Y1 76
#define GLINT_H  (GLINT_Y1 - GLINT_Y0 + 1)

/* 稀疏近景微雪晶约束于球腔内部 R < 168 */
#define MAX_SNOW_FLAKES 52
#define SNOW_BOX_R      156.0f
#define SNOW_CLIP_R     168.0f

#define WORKER_STACK_BYTES 4096
#define WORKER_TASK_PRIO   (tskIDLE_PRIORITY + 5)

/* 快速 RGB565 32-bit 通道位展开（0x07E0F81F：R/G/B 均具 5+ bit 净空，5-bit Alpha 零溢出） */
#define RGB565_LE(r8, g8, b8)                                                                                          \
    ((uint16_t)((((uint16_t)(r8) & 0xF8U) << 8) | (((uint16_t)(g8) & 0xFCU) << 3) | ((uint16_t)(b8) >> 3)))

#define RGB565_SPREAD(c16) ((((uint32_t)(c16)) | (((uint32_t)(c16)) << 16)) & 0x07E0F81FU)

#define RGB565_PACK(sp32) ((uint16_t)(((sp32) & 0xFFFFU) | ((sp32) >> 16)))

static inline uint16_t bswap16_fast(uint16_t v) { return __builtin_bswap16(v); }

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
 * 预计算静态查找表（常驻 L1 DCache，热循环零浮点/零除法/零超越函数）
 * ============================================================================ */

/* 圆屏每行有效像素闭区间 [xmin, xmax]（R=180.0，跳过四角 21.5% 死区） */
static int16_t s_circle_xmin[FB_H];
static int16_t s_circle_xmax[FB_H];

/* 玻璃外唇边内界弦表 (R=173.0) 与最外 1px 纯黑内界弦表 (R=179.0) */
static int16_t s_lip_in_xmin[FB_H];
static int16_t s_lip_in_xmax[FB_H];
static int16_t s_outer_black_xmin[FB_H];
static int16_t s_outer_black_xmax[FB_H];

/* 高精度平方根表：索引 r² >> 5 ∈ [0..1023] -> 半径 r * 16 (Q4 定点，精度 0.0625px) */
static uint16_t s_sqrt_q4_lut[1024];

/* 无除法快速 512 极角查表（inv[m] = 65536/m，atan_oct[0..64] 映射 0..45°） */
static uint16_t s_inv_u16[182];
static uint8_t  s_atan_oct[65];

/* 512 极角静态单位圆表（供帧头刷新 1 张环宽表，零 sinf/cosf 调用） */
static int16_t s_cos512_q14[512];
static int16_t s_sin512_q14[512];

/* Layer 0：程序化午夜钴蓝背板 16 相位标准 4x4 Bayer 预烘焙 RGB565 直出表（消除同心圆色带！） */
static uint16_t s_back_day_bayer[16][128];
static uint16_t s_back_night_bayer[16][128];
/* 背板线性半径亮度等级表（索引 r_q4 >> 4 ∈ [0..255]，覆盖 r ∈ [0..255px]） */
static uint8_t s_back_grad_lvl[256];

/* Layer 1：连续光滑钢琴黑/深海曜石球腔内壁（仅 1 张 512 极角环宽倒数表！） */
static uint16_t s_wall_inv_w[512];           /* Q12：d_in_q4 * inv_w >> 12 = 255 * d_in / w */
static uint8_t  s_wall_light_q8[512];        /* 顶部/侧上微弱冷蓝环境漫反射 + 两侧切向导光柔带 */
static uint8_t  s_bevel_dir_q8[512];         /* 内底圆 R_BACK ±1.5px 极克制微折角光方向权重 */
static uint8_t  s_wall_atten_q8[256];        /* 0=靠前口..255=近内底圆 AO 平滑收暗 */
static uint16_t s_wall_day_bayer[16][128];   /* #03050B -> #131D2F 16 相位 Bayer 预烘焙直出表 */
static uint16_t s_wall_night_bayer[16][128]; /* #020408 -> #0C1322 16 相位 Bayer 预烘焙直出表 */

/* Layer 3：云海 8-bit raw_a -> 5-bit a5 预查表 + R_CLOUD 内缘 9px 纯 Alpha 径向羽化表 */
static uint8_t  s_cloud_a5_lut[256];
static uint32_t s_cloud_a5_lut_key = 0xFFFFFFFFU;
static uint8_t  s_cloud_edge_alpha_q5[CLOUD_FEATHER_PX + 2];

/* Layer 5A：蓝宝石级 1.8px 极细清透玻璃折光唇边 [174.4, 177.8] + 沉黑 [177.8, 180.0] */
static uint8_t  s_lip_alpha_q5[LIP_LUT_LEN];
static uint8_t  s_rim_keep_q5[LIP_LUT_LEN];
static uint8_t  s_lip_dir_q5[512];
static uint16_t s_lip_color_le[512];

/* 标准递归 4x4 Bayer 有序抖动矩阵（值域 0..15）与 5-bit 展开格式无溢出舍入偏置 */
static const uint8_t s_bayer16[4][4] = {
    {0, 8, 2, 10},
    {12, 4, 14, 6},
    {3, 11, 1, 9},
    {15, 7, 13, 5},
};
static uint32_t s_bayer5_spread[4][4];

/* 夜间高寒月夜色温 LUT（共 256B，常驻 L1） */
static uint16_t s_night_r_lut[32];
static uint16_t s_night_g_lut[64];
static uint16_t s_night_b_lut[32];

/* 256 项定点正弦表（Q1.14，[-16384, +16384]，供风向、飘雪与罗盘查表） */
static int16_t s_sin_lut[256];

/* 孤峰/云带/雪麓每行非透明区 [begin, end) 与最大 Alpha 剪枝表 */
typedef struct {
    uint16_t begin;
    uint16_t end;
} alpha_span_u16_t;

static uint8_t          s_peak480_row_max_a[PAN_COLOR_SIZE];
static alpha_span_u16_t s_peak480_row_span[PAN_COLOR_SIZE];
static uint8_t          s_peak720_row_max_a[MAX_PEAK_FULL_H];
static alpha_span_u16_t s_peak720_row_span[MAX_PEAK_FULL_H];
static uint8_t          s_cloud_row_max_a[MAX_CLOUD_H_LUT];
static uint8_t          s_fg_row_max_a[MAX_FG_H_LUT];

/* 实测原画 peak_alpha 最顶端像素 Y（辅助构图校验） */
static int32_t s_peak_src_top_y = -1;

/* HUD 毛玻璃圆角卡片每行水平边界（深邃午夜藏蓝高空 Y=46..179） */
#define HUD_CARD_X0 64
#define HUD_CARD_X1 295
#define HUD_CARD_Y0 46
#define HUD_CARD_Y1 179
#define HUD_CARD_H  (HUD_CARD_Y1 - HUD_CARD_Y0 + 1)
#define HUD_CARD_R  22

static int16_t s_hud_xmin[HUD_CARD_H];
static int16_t s_hud_xmax[HUD_CARD_H];

/* ============================================================================
 * 零外部依赖内置双点阵字库（5x7 通用大写/数字 + 8x12 现代纤细大字温度）
 * ============================================================================ */

#define CHAR_DEGREE_CODE 0x7F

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

typedef struct {
    int32_t x_fp;      /* 16.16 相对圆心 X ∈ [-SNOW_BOX_R, +SNOW_BOX_R] */
    int32_t y_fp;      /* 16.16 相对圆心 Y ∈ [-SNOW_BOX_R, +SNOW_BOX_R] */
    uint8_t z_255;     /* 所在纵深 z ∈ [42..159] */
    uint8_t phase;     /* 摇曳相位 0..255 */
    uint8_t speed_var; /* 个体速度微差 180..255 */
    uint8_t alpha5;    /* 基础 5-bit Alpha (11..22) */
} snow_flake_t;

/**
 * @brief 双核并行共享只读帧上下文（写完经 __sync_synchronize 屏障后双核只读零竞争）
 */
typedef struct {
    uint16_t *fb_be;

    /* Layer 0 / Layer 1：程序化午夜藏蓝背板与连续光滑球腔内壁 */
    int32_t c_back_x;
    int32_t c_back_y;
    int32_t light_cx; /* 背板高光中心（中心偏上） */
    int32_t light_cy;
    int32_t r_back_sq;
    int32_t r_back_q4;
    bool    wall_visible; /* 推镜 R_BACK 扩张出屏后置 false */

    /* 固定屏幕中心的球壳内口 R_INNER_CLIP 与 z=0.38 偏心流云裁剪圆 */
    int32_t r_inner_clip_sq;
    int32_t c_cloud_x;
    int32_t c_cloud_y;
    int32_t r_cloud_clip_sq;
    int32_t r_cloud_clip_q4;
    int32_t r_cloud_feather_sq; /* (r_cloud - 9)^2 */

    /* Layer 2：独立抠像微缩珠峰孤峰（z=0.52） */
    const uint16_t         *peak_rgb565;
    const uint8_t          *peak_alpha; /* V4 非空；V3 兼容路径为 NULL */
    const uint8_t          *peak_row_max_a;
    const alpha_span_u16_t *peak_row_span;
    int32_t                 peak_w;
    int32_t                 peak_h;
    int32_t                 peak_w_max;
    int32_t                 peak_h_max;
    int32_t                 peak_u0_fp;
    int32_t                 peak_v0_fp;
    int32_t                 peak_step_fp;
    bool                    peak_is_pan480;

    /* Layer 3：缠绕山腰的蓬松暖粉白流云（z=0.38） */
    const uint8_t  *cloud_alpha;
    const uint16_t *cloud_rgb565;
    const uint32_t *cloud_packed;
    int32_t         cloud_w;
    int32_t         cloud_h;
    int32_t         cloud_h_max;
    uint32_t        cloud_mask_x;
    bool            cloud_pow2_w;
    bool            cloud_enabled;
    bool            cloud_has_color;
    int32_t         cloud_u0_fp;
    int32_t         cloud_v0_fp;
    int32_t         cloud_du_fp;
    int32_t         cloud_dv_fp;
    uint32_t        cloud_opacity_q8;
    uint32_t        cloud_fallback_sp;

    /* Layer 4：极低矮球底暗蓝雪麓底座（z=0.25） */
    const uint16_t *fg_rgb565;
    const uint8_t  *fg_alpha;
    int32_t         fg_w;
    int32_t         fg_h;
    int32_t         fg_w_max;
    int32_t         fg_h_max;
    int32_t         fg_u0_fp;
    int32_t         fg_v0_fp;
    int32_t         fg_step_fp;
    uint32_t        fg_vis_q5;
    bool            fg_enabled;

    /* Layer 5A：玻璃外唇边可见度 (0..32，随推镜平滑隐退) */
    uint32_t lip_vis_q5;

    bool is_day;
} render_frame_ctx_t;

/* ============================================================================
 * 静态引擎运行状态
 * ============================================================================ */

static everest_assets_t s_assets;
static bool             s_initialized = false;

/* PSRAM 缓存加速资产（0 内部 SRAM 大缓存！） */
static uint16_t *s_peak_pan480       = NULL; /* 480x480 RGB565 大端全景孤峰（460.8KB PSRAM） */
static uint8_t  *s_peak_pan480_alpha = NULL; /* 480x480 A8 抗锯齿透明遮罩（230.4KB PSRAM） */
static uint16_t  s_pan_w             = 0;
static uint16_t  s_pan_h             = 0;
static uint32_t *s_cloud_packed      = NULL; /* 512x220 单流打包流云 (raw_a<<16)|rgb565_le (450.6KB PSRAM) */
static uint16_t  s_cloud_pk_w        = 0;
static uint16_t  s_cloud_pk_h        = 0;

/* 双核独占内部 DRAM 64B 对齐行缓冲（共 1.44KB），行末一次性 memcpy 突发写回 PSRAM */
static uint16_t s_line_buf[2][FB_W] __attribute__((aligned(64)));

/* 球腔内壁 512 极角环宽表脏标记缓存（eye/zoom 未变时跳过重算） */
static bool  s_wall_lut_valid = false;
static float s_wall_lut_ex    = 1e6f;
static float s_wall_lut_ey    = 1e6f;
static float s_wall_lut_zt    = -1.0f;

/* 动画、极速跟手 IMU 状态与云滚动相位 */
static atomic_bool s_zoom_target    = false;
static float       s_zoom_raw       = 0.0f;
static float       s_smooth_roll    = 0.0f;
static float       s_smooth_pitch   = 0.0f;
static float       s_idle_phase     = 0.0f;
static float       s_cloud_scroll_u = 0.0f;

/* 稀疏近景飘雪粒子池 */
static snow_flake_t s_flakes[MAX_SNOW_FLAKES];
static uint32_t     s_prng_state = 0x54535645U;

/* 记住已清黑过圆外死区的最多 2 块 framebuffer 地址 */
static uint16_t *s_cleared_fbs[2]   = {NULL, NULL};
static uint8_t   s_cleared_fb_count = 0;

/* 双核并行任务与静态同步原语 */
static render_frame_ctx_t s_frame_ctx;
#ifndef __wasm__
static TaskHandle_t      s_worker_task = NULL;
static StaticSemaphore_t s_done_sem_buf;
static SemaphoreHandle_t s_done_sem    = NULL;
static int               s_worker_core = 1;
#endif

/* 5 秒内部细分性能遥测累加器 */
static int64_t  s_prof_last_us    = 0;
static int64_t  s_prof_prep_us    = 0;
static int64_t  s_prof_stripes_us = 0;
static int64_t  s_prof_bg_us      = 0;
static int64_t  s_prof_wall_us    = 0;
static int64_t  s_prof_cloud_us   = 0;
static int64_t  s_prof_fg_us      = 0;
static int64_t  s_prof_snow_us    = 0;
static int64_t  s_prof_hud_us     = 0;
static uint32_t s_prof_frames     = 0;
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

static inline bool is_power_of_two(uint16_t v) { return (v != 0U) && ((v & (v - 1U)) == 0U); }

static inline uint16_t apply_night_be(uint16_t pix_be)
{
    uint16_t c = bswap16_fast(pix_be);
    c          = s_night_r_lut[c >> 11] | s_night_g_lut[(c >> 5) & 0x3FU] | s_night_b_lut[c & 0x1FU];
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
 */
static inline bool compute_circle_span(int y, int32_t cx, int32_t cy, int32_t r2, int clip_x0, int clip_x1, int *out_x0,
                                       int *out_x1)
{
    int32_t dy  = y - cy;
    int32_t rem = r2 - dy * dy;
    if (rem <= 0) {
        return false;
    }
    uint32_t sq_idx = (uint32_t)rem >> 5;
    if (sq_idx > 1023U) {
        sq_idx = 1023U;
    }
    int32_t half_w = (int32_t)(s_sqrt_q4_lut[sq_idx] >> 4);
    int     x0     = cx - half_w;
    int     x1     = cx + half_w;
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

static inline void blend_pixel_be(uint16_t *fb_be, int x, int y, uint32_t fg_spread, uint16_t fg_be, uint32_t alpha5)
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
    uint32_t res   = ((bg_sp * (32U - alpha5) + fg_spread * alpha5) >> 5) & 0x07E0F81FU;
    *dst           = bswap16_fast(RGB565_PACK(res));
}

static inline void blend_rgb565_inplace_be_d(uint16_t *dst_px, uint16_t fg_be, uint32_t a5, uint32_t d_sp)
{
    if (a5 == 0U) {
        return;
    }
    if (a5 >= 32U) {
        *dst_px = fg_be;
        return;
    }
    uint16_t fg  = bswap16_fast(fg_be);
    uint16_t bg  = bswap16_fast(*dst_px);
    uint32_t res = ((RGB565_SPREAD(bg) * (32U - a5) + RGB565_SPREAD(fg) * a5 + d_sp) >> 5) & 0x07E0F81FU;
    *dst_px      = bswap16_fast(RGB565_PACK(res));
}

static inline void blend_alpha_edge_px_d(uint16_t *dst_px, uint16_t fg_be, uint32_t a, uint32_t d_sp)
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
    blend_rgb565_inplace_be_d(dst_px, fg_be, a5, d_sp);
}

static inline void fill_line_be(uint16_t *line_buf, int x0, int x1, uint16_t pix_be)
{
    int x = x0;
    if ((x & 1) != 0 && x <= x1) {
        line_buf[x++] = pix_be;
    }
    uint32_t  pair  = (uint32_t)pix_be | ((uint32_t)pix_be << 16);
    uint32_t *dst32 = (uint32_t *)&line_buf[x];
    int       pairs = (x1 - x + 1) >> 1;
    for (int i = 0; i < pairs; i++) {
        dst32[i] = pair;
    }
    x += pairs << 1;
    if (x <= x1) {
        line_buf[x] = pix_be;
    }
}

static void ensure_deadzone_cleared(uint16_t *fb_be)
{
    for (uint8_t i = 0; i < s_cleared_fb_count; i++) {
        if (s_cleared_fbs[i] == fb_be) {
            return;
        }
    }
    for (int y = 0; y < FB_H; y++) {
        uint16_t *row  = &fb_be[y * FB_W];
        int       xmin = s_circle_xmin[y];
        int       xmax = s_circle_xmax[y];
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
 * V4 球内微缩珠峰核心光栅化微内核（全部 IRAM + noinline，零浮点/零除法/零溢栈）
 *   1) render_backplate_span       ：Layer 0 程序化午夜藏蓝背板 + 10px 内壁 AO + 倒角内半边
 *   2) shade_sphere_wall_span      ：Layer 1 连续光滑亚克力/玻璃腔壁 + 倒角外半边
 *   3) blend_v4_peak_row           ：Layer 2 独立抠像孤峰（4px 块极速核 / 缩放冷核 / v3 兼容）
 *   4) blend_v4_cloud_row          ：Layer 3 暖粉白无缝流云（单流打包 + 18px 柔径向羽化）
 *   5) blend_v4_fg_row             ：Layer 4 极低矮球底暗蓝雪麓底座（4px 块极速核）
 *   6) apply_glass_lip_and_rim_row ：Layer 5A 玻璃外唇边 [173.0, 177.5] + 沉黑 [177.5, 180.0]
 * ============================================================================ */

/**
 * @brief 微内核 1：Layer 0 程序化午夜钴蓝背板（16 相位 Bayer 预烘焙 + 线性半径 + 1.5px 细腻内底折角）
 */
static void IRAM_ATTR __attribute__((noinline))
render_backplate_span(const render_frame_ctx_t *ctx, int y, int x0, int x1, bool with_edge_ao, uint16_t *const line_buf)
{
    const uint16_t(*const pal)[128] = ctx->is_day ? s_back_day_bayer : s_back_night_bayer;
    const uint8_t *const  bayer_row = s_bayer16[y & 3];
    const uint32_t *const d5_row    = s_bayer5_spread[y & 3];
    const int32_t         lcx       = ctx->light_cx;
    const int32_t         dy_l      = y - ctx->light_cy;
    const uint32_t        dy_l2     = (uint32_t)(dy_l * dy_l);

    if (!with_edge_ao) {
        for (int x = x0; x <= x1; x++) {
            int32_t  dx_l   = x - lcx;
            uint32_t sq_idx = (dy_l2 + (uint32_t)(dx_l * dx_l)) >> 5;
            if (sq_idx > 1023U) {
                sq_idx = 1023U;
            }
            uint32_t r_int = s_sqrt_q4_lut[sq_idx] >> 4;
            if (r_int > 255U) {
                r_int = 255U;
            }
            line_buf[x] = pal[bayer_row[x & 3]][s_back_grad_lvl[r_int]];
        }
        return;
    }

    const int32_t  cbx       = ctx->c_back_x;
    const int32_t  r_back_q4 = ctx->r_back_q4;
    const int32_t  dy_b      = y - ctx->c_back_y;
    const uint32_t dy_b2     = (uint32_t)(dy_b * dy_b);
    const uint16_t bevel_be  = bswap16_fast(ctx->is_day ? RGB565_LE(76, 118, 172) : RGB565_LE(46, 74, 116));
    const uint32_t bevel_sp  = RGB565_SPREAD(bswap16_fast(bevel_be));

    for (int x = x0; x <= x1; x++) {
        int32_t  dx_l     = x - lcx;
        uint32_t l_sq_idx = (dy_l2 + (uint32_t)(dx_l * dx_l)) >> 5;
        if (l_sq_idx > 1023U) {
            l_sq_idx = 1023U;
        }
        uint32_t r_int = s_sqrt_q4_lut[l_sq_idx] >> 4;
        if (r_int > 255U) {
            r_int = 255U;
        }
        int32_t lvl = (int32_t)s_back_grad_lvl[r_int];

        int32_t  dx_b   = x - cbx;
        uint32_t sq_idx = (dy_b2 + (uint32_t)(dx_b * dx_b)) >> 5;
        if (sq_idx > 1023U) {
            sq_idx = 1023U;
        }
        int32_t rem_q4 = r_back_q4 - (int32_t)s_sqrt_q4_lut[sq_idx];
        if (rem_q4 < 160) {
            int32_t  clamped = (rem_q4 < 0) ? 0 : rem_q4;
            uint32_t k       = (uint32_t)(160 - clamped);
            uint32_t att     = 256U - ((k * 185U) >> 8);
            lvl              = (int32_t)(((uint32_t)lvl * att) >> 8);
        }
        if (lvl < 0) {
            lvl = 0;
        } else if (lvl > 127) {
            lvl = 127;
        }

        uint16_t pix = pal[bayer_row[x & 3]][lvl];

        /* 内底圆 R_BACK 内侧 1.5px 极克制微折角高光线（零粗糊边 + Bayer 混合） */
        if (rem_q4 < 24) {
            int32_t  r_cl     = (rem_q4 < 0) ? 0 : rem_q4;
            uint32_t ang      = fast_atan2_512(dy_b, dx_b);
            uint32_t edge_w   = (uint32_t)(24 - r_cl);         /* 0..24 */
            uint32_t curve_q8 = (edge_w * edge_w * 114U) >> 8; /* 0..256 */
            uint32_t a5       = (curve_q8 * (uint32_t)s_bevel_dir_q8[ang] * 8U) >> 16;
            if (a5 > 8U) {
                a5 = 8U;
            }
            if (a5 > 0U) {
                uint16_t bg_le = bswap16_fast(pix);
                uint32_t res = ((RGB565_SPREAD(bg_le) * (32U - a5) + bevel_sp * a5 + d5_row[x & 3]) >> 5) & 0x07E0F81FU;
                pix          = bswap16_fast(RGB565_PACK(res));
            }
        }
        line_buf[x] = pix;
    }
}

/**
 * @brief 微内核 2：Layer 1 钢琴黑/深海曜石光滑球腔内壁（16 相位 Bayer 预烘焙 + 1.5px 细腻折角）
 */
static void IRAM_ATTR __attribute__((noinline)) shade_sphere_wall_span(const render_frame_ctx_t *ctx, int y, int x0,
                                                                       int x1, uint16_t *const line_buf)
{
    const uint16_t(*const pal)[128] = ctx->is_day ? s_wall_day_bayer : s_wall_night_bayer;
    const uint8_t *const  bayer_row = s_bayer16[y & 3];
    const uint32_t *const d5_row    = s_bayer5_spread[y & 3];
    const int32_t         cbx       = ctx->c_back_x;
    const int32_t         r_back_q4 = ctx->r_back_q4;
    const int32_t         dy        = y - ctx->c_back_y;
    const uint32_t        dy2       = (uint32_t)(dy * dy);
    const uint16_t        bevel_be  = bswap16_fast(ctx->is_day ? RGB565_LE(86, 126, 178) : RGB565_LE(52, 82, 124));
    const uint32_t        bevel_sp  = RGB565_SPREAD(bswap16_fast(bevel_be));

    for (int x = x0; x <= x1; x++) {
        int32_t  dx     = x - cbx;
        uint32_t sq_idx = (dy2 + (uint32_t)(dx * dx)) >> 5;
        if (sq_idx > 1023U) {
            sq_idx = 1023U;
        }
        int32_t d_in = (int32_t)s_sqrt_q4_lut[sq_idx] - r_back_q4;
        if (d_in < 0) {
            d_in = 0;
        }
        uint32_t ang  = fast_atan2_512(dy, dx);
        uint32_t prog = ((uint32_t)d_in * (uint32_t)s_wall_inv_w[ang]) >> 12;
        if (prog > 255U) {
            prog = 255U;
        }
        uint32_t t255     = 255U - prog;
        uint32_t light_q8 = s_wall_light_q8[ang];
        uint32_t atten_q8 = s_wall_atten_q8[t255];

        uint32_t raw_lum = 12U + ((114U * light_q8) >> 8);
        uint32_t lum     = (raw_lum * atten_q8) >> 8;
        if (lum > 127U) {
            lum = 127U;
        }
        uint16_t p = pal[bayer_row[x & 3]][lum];

        /* 内底圆 R_BACK 外侧 1.5px 细腻折角微光（彻底消除粗糊灰边） */
        if (d_in < 24) {
            uint32_t edge_w   = (uint32_t)(24 - d_in);
            uint32_t curve_q8 = (edge_w * edge_w * 114U) >> 8;
            if (curve_q8 > 256U) {
                curve_q8 = 256U;
            }
            uint32_t a5 = (curve_q8 * (uint32_t)s_bevel_dir_q8[ang] * 9U) >> 16;
            if (a5 > 9U) {
                a5 = 9U;
            }
            if (a5 > 0U) {
                uint16_t bg_le = bswap16_fast(p);
                uint32_t res = ((RGB565_SPREAD(bg_le) * (32U - a5) + bevel_sp * a5 + d5_row[x & 3]) >> 5) & 0x07E0F81FU;
                p            = bswap16_fast(RGB565_PACK(res));
            }
        }
        line_buf[x] = p;
    }
}

/**
 * @brief 通用 4 像素块 32-bit Alpha 1:1 日间极速合成核（轮廓抗锯齿带 4x4 Bayer 偏置）
 */
static void IRAM_ATTR __attribute__((noinline)) blend_alpha_row_1to1_day(const uint8_t *pa, const uint16_t *pc,
                                                                         uint16_t *dst, int count, int y, int x_start)
{
    const uint32_t *const d5_row = s_bayer5_spread[y & 3];
    int                   x      = x_start;
    while (count > 0 && (((uintptr_t)pa) & 3U) != 0U) {
        blend_alpha_edge_px_d(dst, *pc++, *pa++, d5_row[x & 3]);
        dst++;
        x++;
        count--;
    }

    while (count >= 4) {
        uint32_t a4 = *(const uint32_t *)pa;
        if (a4 == 0U) {
            pa += 4;
            pc += 4;
            dst += 4;
            x += 4;
            count -= 4;
            continue;
        }
        if ((a4 & 0xFCFCFCFCU) == 0xFCFCFCFCU) {
            dst[0] = pc[0];
            dst[1] = pc[1];
            dst[2] = pc[2];
            dst[3] = pc[3];
            pa += 4;
            pc += 4;
            dst += 4;
            x += 4;
            count -= 4;
            continue;
        }
        blend_alpha_edge_px_d(&dst[0], pc[0], a4 & 0xFFU, d5_row[x & 3]);
        blend_alpha_edge_px_d(&dst[1], pc[1], (a4 >> 8) & 0xFFU, d5_row[(x + 1) & 3]);
        blend_alpha_edge_px_d(&dst[2], pc[2], (a4 >> 16) & 0xFFU, d5_row[(x + 2) & 3]);
        blend_alpha_edge_px_d(&dst[3], pc[3], a4 >> 24, d5_row[(x + 3) & 3]);
        pa += 4;
        pc += 4;
        dst += 4;
        x += 4;
        count -= 4;
    }

    while (count > 0) {
        blend_alpha_edge_px_d(dst, *pc++, *pa++, d5_row[x & 3]);
        dst++;
        x++;
        count--;
    }
}

/**
 * @brief 微内核 3A：Layer 2 孤峰 1:1 夜间核（保持 4px 块快速跳过 + Bayer 混合）
 */
static void IRAM_ATTR __attribute__((noinline)) blend_alpha_row_1to1_night(const uint8_t *pa, const uint16_t *pc,
                                                                           uint16_t *dst, int count, int y, int x_start)
{
    const uint32_t *const d5_row = s_bayer5_spread[y & 3];
    int                   x      = x_start;
    while (count >= 4) {
        uint32_t a4;
        memcpy(&a4, pa, sizeof(a4));
        if (a4 == 0U) {
            pa += 4;
            pc += 4;
            dst += 4;
            x += 4;
            count -= 4;
            continue;
        }
        for (int k = 0; k < 4; k++) {
            uint32_t a = pa[k];
            if (a != 0U) {
                uint16_t fg_be = apply_night_be(pc[k]);
                blend_alpha_edge_px_d(&dst[k], fg_be, a, d5_row[(x + k) & 3]);
            }
        }
        pa += 4;
        pc += 4;
        dst += 4;
        x += 4;
        count -= 4;
    }
    while (count > 0) {
        uint32_t a = *pa++;
        uint16_t c = *pc++;
        if (a != 0U) {
            blend_alpha_edge_px_d(dst, apply_night_be(c), a, d5_row[x & 3]);
        }
        dst++;
        x++;
        count--;
    }
}

/**
 * @brief 微内核 3B：Layer 2 孤峰缩放过渡冷核
 */
static void IRAM_ATTR __attribute__((noinline)) blend_peak_row_scaled(const render_frame_ctx_t *ctx, int y, int x0,
                                                                      int x1, const uint8_t *a_row,
                                                                      const uint16_t *c_row, uint16_t *const line_buf)
{
    const uint32_t *const d5_row  = s_bayer5_spread[y & 3];
    const int32_t         step_fp = ctx->peak_step_fp;
    const int32_t         w_max   = ctx->peak_w_max;
    const bool            is_day  = ctx->is_day;
    int32_t               u_fp    = ctx->peak_u0_fp + x0 * step_fp;

    for (int x = x0; x <= x1; x++) {
        int32_t sx = u_fp >> 16;
        u_fp += step_fp;
        if ((uint32_t)sx > (uint32_t)w_max) {
            continue;
        }
        uint32_t a = a_row[sx];
        if (a == 0U) {
            continue;
        }
        uint16_t fg_be = is_day ? c_row[sx] : apply_night_be(c_row[sx]);
        blend_alpha_edge_px_d(&line_buf[x], fg_be, a, d5_row[x & 3]);
    }
}

/**
 * @brief 微内核 3C：旧版 EVST v3 无 peak_alpha 兜底拷贝核
 */
static void IRAM_ATTR __attribute__((noinline)) render_peak_opaque_span(const render_frame_ctx_t *ctx, int y, int x0,
                                                                        int x1, uint16_t *const line_buf)
{
    const int32_t step_fp = ctx->peak_step_fp;
    int32_t       sy      = (ctx->peak_v0_fp + y * step_fp) >> 16;
    if (sy < 0) {
        sy = 0;
    } else if (sy > ctx->peak_h_max) {
        sy = ctx->peak_h_max;
    }
    const uint16_t *const row    = &ctx->peak_rgb565[sy * ctx->peak_w];
    const bool            is_day = ctx->is_day;

    if (is_day && step_fp == 65536) {
        int32_t sx0 = (ctx->peak_u0_fp >> 16) + x0;
        if (__builtin_expect(sx0 >= 0 && sx0 + (x1 - x0) <= ctx->peak_w_max, 1)) {
            memcpy(&line_buf[x0], &row[sx0], (size_t)(x1 - x0 + 1) * sizeof(uint16_t));
            return;
        }
    }

    int32_t       u_fp  = ctx->peak_u0_fp + x0 * step_fp;
    const int32_t w_max = ctx->peak_w_max;
    for (int x = x0; x <= x1; x++) {
        int32_t sx = u_fp >> 16;
        if (sx < 0) {
            sx = 0;
        } else if (sx > w_max) {
            sx = w_max;
        }
        uint16_t pix = row[sx];
        line_buf[x]  = is_day ? pix : apply_night_be(pix);
        u_fp += step_fp;
    }
}

/**
 * @brief 微内核 3 调度：Layer 2 独立抠像微缩珠峰孤峰（行剪枝 + 左右留白 O(1) 跳过）
 */
static void IRAM_ATTR __attribute__((noinline)) blend_v4_peak_row(const render_frame_ctx_t *ctx, int y, int x0, int x1,
                                                                  uint16_t *const line_buf)
{
    if (__builtin_expect(ctx->peak_alpha == NULL, 0)) {
        render_peak_opaque_span(ctx, y, x0, x1, line_buf);
        return;
    }

    const int32_t step_fp = ctx->peak_step_fp;
    const int32_t sy      = (ctx->peak_v0_fp + y * step_fp) >> 16;
    if (sy < 0 || sy > ctx->peak_h_max) {
        return;
    }
    if (ctx->peak_row_max_a != NULL && ctx->peak_row_max_a[sy] == 0U) {
        return;
    }

    const uint32_t        row_off = (uint32_t)sy * (uint32_t)ctx->peak_w;
    const uint8_t *const  a_row   = &ctx->peak_alpha[row_off];
    const uint16_t *const c_row   = &ctx->peak_rgb565[row_off];

    if (__builtin_expect(step_fp == 65536, 1)) {
        const int32_t u_off = ctx->peak_u0_fp >> 16;
        int           sx0   = x0;
        int           sx1   = x1;
        if (ctx->peak_row_span != NULL) {
            int sp_x0 = (int)ctx->peak_row_span[sy].begin - u_off;
            int sp_x1 = (int)ctx->peak_row_span[sy].end - 1 - u_off;
            if (sx0 < sp_x0) {
                sx0 = sp_x0;
            }
            if (sx1 > sp_x1) {
                sx1 = sp_x1;
            }
        }
        if (u_off + sx0 < 0) {
            sx0 = -u_off;
        }
        if (u_off + sx1 > ctx->peak_w_max) {
            sx1 = ctx->peak_w_max - u_off;
        }
        if (sx0 > sx1) {
            return;
        }
        if (__builtin_expect(ctx->is_day, 1)) {
            blend_alpha_row_1to1_day(&a_row[u_off + sx0], &c_row[u_off + sx0], &line_buf[sx0], sx1 - sx0 + 1, y, sx0);
        } else {
            blend_alpha_row_1to1_night(&a_row[u_off + sx0], &c_row[u_off + sx0], &line_buf[sx0], sx1 - sx0 + 1, y, sx0);
        }
        return;
    }

    blend_peak_row_scaled(ctx, y, x0, x1, a_row, c_row, line_buf);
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
 * @brief 微内核 4A：Layer 3 暖粉白流云中央无羽化 1:1 单流极速连续指针核
 */
static void IRAM_ATTR __attribute__((noinline)) blend_cloud_core_1to1_seg(const uint32_t *src, uint16_t *dst, int count,
                                                                          int y, int x_start)
{
    const uint8_t *const  a5_lut = s_cloud_a5_lut;
    const uint32_t *const d5_row = s_bayer5_spread[y & 3];
    for (int i = 0; i < count; i++) {
        uint32_t p  = src[i];
        uint32_t a5 = a5_lut[p >> 16];
        if (a5 == 0U) {
            continue;
        }
        uint16_t fg_le = (uint16_t)p;
        if (a5 >= 32U) {
            dst[i] = bswap16_fast(fg_le);
        } else {
            uint16_t bg_le = bswap16_fast(dst[i]);
            uint32_t d_sp  = d5_row[(x_start + i) & 3];
            uint32_t res = ((RGB565_SPREAD(bg_le) * (32U - a5) + RGB565_SPREAD(fg_le) * a5 + d_sp) >> 5) & 0x07E0F81FU;
            dst[i]       = bswap16_fast(RGB565_PACK(res));
        }
    }
}

/**
 * @brief 微内核 4B：Layer 3 亮白云靠偏心 R_CLOUD_Z 内缘 9px 纯 Alpha 羽化段（绝不乘黑变黑烟！）
 */
static void IRAM_ATTR __attribute__((noinline)) blend_cloud_feather_seg(const render_frame_ctx_t *ctx, int y, int sx0,
                                                                        int sx1, const uint32_t *packed_row,
                                                                        uint16_t *const line_buf)
{
    const uint8_t *const  a5_lut = s_cloud_a5_lut;
    const uint32_t *const d5_row = s_bayer5_spread[y & 3];
    const int32_t         cw     = ctx->cloud_w;
    const uint32_t        mask_x = ctx->cloud_mask_x;
    const bool            pow2_w = ctx->cloud_pow2_w;
    const int32_t         du     = ctx->cloud_du_fp;
    const int32_t         rc_q4  = ctx->r_cloud_clip_q4;
    const int32_t         ccx    = ctx->c_cloud_x;
    const int32_t         dy     = y - ctx->c_cloud_y;
    const uint32_t        dy2    = (uint32_t)(dy * dy);
    int32_t               u_fp   = ctx->cloud_u0_fp + sx0 * du;

    for (int x = sx0; x <= sx1; x++) {
        uint32_t ui = wrap_cloud_u(u_fp >> 16, cw, mask_x, pow2_w);
        u_fp += du;
        uint32_t p  = packed_row[ui];
        uint32_t a5 = a5_lut[p >> 16];
        if (a5 == 0U) {
            continue;
        }
        int32_t  dx     = x - ccx;
        uint32_t sq_idx = (dy2 + (uint32_t)(dx * dx)) >> 5;
        if (sq_idx > 1023U) {
            sq_idx = 1023U;
        }
        int32_t dist_in = (rc_q4 - (int32_t)s_sqrt_q4_lut[sq_idx]) >> 4;
        if (dist_in < 0) {
            dist_in = 0;
        } else if (dist_in > CLOUD_FEATHER_PX + 1) {
            dist_in = CLOUD_FEATHER_PX + 1;
        }
        a5 = (a5 * s_cloud_edge_alpha_q5[dist_in]) >> 5;
        if (a5 == 0U) {
            continue;
        }
        uint16_t fg_le = (uint16_t)p;
        uint32_t fg_sp = RGB565_SPREAD(fg_le);
        uint16_t bg_le = bswap16_fast(line_buf[x]);
        uint32_t res   = ((RGB565_SPREAD(bg_le) * (32U - a5) + fg_sp * a5 + d5_row[x & 3]) >> 5) & 0x07E0F81FU;
        line_buf[x]    = bswap16_fast(RGB565_PACK(res));
    }
}

/**
 * @brief 微内核 4C：Layer 3 流云缩放过渡/夜间/无 RGB 冷核
 */
static void IRAM_ATTR __attribute__((noinline)) blend_cloud_general_row(const render_frame_ctx_t *ctx, int y, int x0,
                                                                        int x1, int fx0, int fx1, bool need_feather,
                                                                        uint32_t row_off, uint16_t *const line_buf)
{
    const uint8_t *const  a5_lut    = s_cloud_a5_lut;
    const uint8_t *const  alpha_row = &ctx->cloud_alpha[row_off];
    const uint16_t *const be_row    = ctx->cloud_has_color ? &ctx->cloud_rgb565[row_off] : NULL;
    const uint32_t *const pk_row    = ctx->cloud_packed ? &ctx->cloud_packed[row_off] : NULL;
    const int32_t         cw        = ctx->cloud_w;
    const uint32_t        mask_x    = ctx->cloud_mask_x;
    const bool            pow2_w    = ctx->cloud_pow2_w;
    const int32_t         du        = ctx->cloud_du_fp;
    const uint32_t        fb_sp     = ctx->cloud_fallback_sp;
    const bool            is_day    = ctx->is_day;
    const int32_t         ccx       = ctx->c_cloud_x;
    const int32_t         dy        = y - ctx->c_cloud_y;
    const uint32_t        dy2       = (uint32_t)(dy * dy);
    int32_t               u_fp      = ctx->cloud_u0_fp + x0 * du;

    for (int x = x0; x <= x1; x++) {
        uint32_t ui = wrap_cloud_u(u_fp >> 16, cw, mask_x, pow2_w);
        u_fp += du;
        uint32_t a5 = (pk_row != NULL) ? a5_lut[pk_row[ui] >> 16] : a5_lut[alpha_row[ui]];
        if (a5 == 0U) {
            continue;
        }
        if (need_feather && (x < fx0 || x > fx1)) {
            int32_t  dx     = x - ccx;
            uint32_t sq_idx = (dy2 + (uint32_t)(dx * dx)) >> 5;
            if (sq_idx > 1023U) {
                sq_idx = 1023U;
            }
            int32_t dist_in = (ctx->r_cloud_clip_q4 - (int32_t)s_sqrt_q4_lut[sq_idx]) >> 4;
            if (dist_in < 0) {
                dist_in = 0;
            } else if (dist_in > CLOUD_FEATHER_PX + 1) {
                dist_in = CLOUD_FEATHER_PX + 1;
            }
            a5 = (a5 * s_cloud_edge_alpha_q5[dist_in]) >> 5;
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
        uint32_t d_sp  = s_bayer5_spread[y & 3][x & 3];
        uint32_t res   = ((RGB565_SPREAD(bg_le) * (32U - a5) + fg_sp * a5 + d_sp) >> 5) & 0x07E0F81FU;
        line_buf[x]    = bswap16_fast(RGB565_PACK(res));
    }
}

/**
 * @brief 微内核 4 调度：Layer 3 暖粉白无缝流云（左羽化 + 中央单流无取模 1:1 + 右羽化）
 */
static void IRAM_ATTR __attribute__((noinline)) blend_v4_cloud_row(const render_frame_ctx_t *ctx, int y, int x0, int x1,
                                                                   uint16_t *const line_buf)
{
    const int32_t cv = (ctx->cloud_v0_fp + y * ctx->cloud_dv_fp) >> 16;
    if (cv < 0 || cv > ctx->cloud_h_max) {
        return;
    }
    if (cv < MAX_CLOUD_H_LUT && s_cloud_row_max_a[cv] <= 4U) {
        return;
    }

    int  fx0          = x0;
    int  fx1          = x1;
    bool need_feather = ctx->wall_visible;
    if (need_feather) {
        if (!compute_circle_span(y, ctx->c_cloud_x, ctx->c_cloud_y, ctx->r_cloud_feather_sq, x0, x1, &fx0, &fx1)) {
            fx0 = x1 + 1;
            fx1 = x0 - 1;
        }
    }

    const int32_t  cw      = ctx->cloud_w;
    const uint32_t row_off = (uint32_t)cv * (uint32_t)cw;

    if (__builtin_expect(ctx->is_day && ctx->cloud_packed != NULL && ctx->cloud_du_fp == 65536 && ctx->cloud_pow2_w,
                         1)) {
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
        int rem = fx1 - fx0 + 1;
        if (rem > 0) {
            uint32_t u_start   = (uint32_t)((ctx->cloud_u0_fp >> 16) + fx0) & ctx->cloud_mask_x;
            int      first_len = cw - (int)u_start;
            if (first_len >= rem) {
                blend_cloud_core_1to1_seg(&pk_row[u_start], &line_buf[fx0], rem, y, fx0);
            } else {
                blend_cloud_core_1to1_seg(&pk_row[u_start], &line_buf[fx0], first_len, y, fx0);
                int left    = rem - first_len;
                int dst_off = fx0 + first_len;
                while (left > 0) {
                    int chunk = (left > cw) ? cw : left;
                    blend_cloud_core_1to1_seg(pk_row, &line_buf[dst_off], chunk, y, dst_off);
                    dst_off += chunk;
                    left -= chunk;
                }
            }
        }
        return;
    }

    blend_cloud_general_row(ctx, y, x0, x1, fx0, fx1, need_feather, row_off, line_buf);
}

/**
 * @brief 微内核 5B：Layer 4 雪麓底座推镜退场缩放/淡出或夜间冷核
 */
static void IRAM_ATTR __attribute__((noinline)) blend_fg_row_scaled(const render_frame_ctx_t *ctx, int y, int x0,
                                                                    int x1, const uint8_t *a_row, const uint16_t *c_row,
                                                                    uint16_t *const line_buf)
{
    const uint32_t *const d5_row  = s_bayer5_spread[y & 3];
    const int32_t         step_fp = ctx->fg_step_fp;
    const int32_t         fw_max  = ctx->fg_w_max;
    const uint32_t        vis_q5  = ctx->fg_vis_q5;
    const bool            is_day  = ctx->is_day;
    int32_t               u_fp    = ctx->fg_u0_fp + x0 * step_fp;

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
        uint16_t fg_be = is_day ? c_row[fx] : apply_night_be(c_row[fx]);
        blend_rgb565_inplace_be_d(&line_buf[x], fg_be, a5, d5_row[x & 3]);
    }
}

/**
 * @brief 微内核 5 调度：Layer 4 极低矮球底暗蓝雪麓底座（顶部 ~80% 整行跳过）
 */
static void IRAM_ATTR __attribute__((noinline)) blend_v4_fg_row(const render_frame_ctx_t *ctx, int y, int x0, int x1,
                                                                uint16_t *const line_buf)
{
    const int32_t step_fp = ctx->fg_step_fp;
    const int32_t fy      = (ctx->fg_v0_fp + y * step_fp) >> 16;
    if (fy < 0 || fy > ctx->fg_h_max) {
        return;
    }
    if (fy < MAX_FG_H_LUT && s_fg_row_max_a[fy] <= 2U) {
        return;
    }

    const uint32_t        row_off = (uint32_t)fy * (uint32_t)ctx->fg_w;
    const uint8_t *const  a_row   = &ctx->fg_alpha[row_off];
    const uint16_t *const c_row   = &ctx->fg_rgb565[row_off];

    if (__builtin_expect(ctx->is_day && step_fp == 65536 && ctx->fg_vis_q5 >= 32U, 1)) {
        const int32_t fx_off = ctx->fg_u0_fp >> 16;
        int           sx0    = x0;
        int           sx1    = x1;
        if (fx_off + sx0 < 0) {
            sx0 = -fx_off;
        }
        if (fx_off + sx1 > ctx->fg_w_max) {
            sx1 = ctx->fg_w_max - fx_off;
        }
        if (sx0 <= sx1) {
            blend_alpha_row_1to1_day(&a_row[fx_off + sx0], &c_row[fx_off + sx0], &line_buf[sx0], sx1 - sx0 + 1, y, sx0);
        }
        return;
    }

    blend_fg_row_scaled(ctx, y, x0, x1, a_row, c_row, line_buf);
}

/**
 * @brief 微内核 6：Layer 5A 最前景玻璃外唇边 [173.0, 177.5] 与抗锯齿沉黑 [177.5, 180.0]
 */
static void IRAM_ATTR __attribute__((noinline)) apply_glass_lip_and_rim_row(const render_frame_ctx_t *ctx, int y,
                                                                            int bx0, int bx1, uint16_t *const line_buf)
{
    const int in_x0 = s_lip_in_xmin[y];
    const int in_x1 = s_lip_in_xmax[y];

    int seg_s[2], seg_e[2], seg_n = 0;
    if (in_x0 > in_x1) {
        seg_s[0] = bx0;
        seg_e[0] = bx1;
        seg_n    = 1;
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

    const int32_t         dy2     = (y << 1) - 359;
    const uint32_t        dy2_sq  = (uint32_t)(dy2 * dy2);
    const int32_t         dy      = y - FB_HALF_H;
    const uint32_t        lip_vis = ctx->lip_vis_q5;
    const bool            is_day  = ctx->is_day;
    const uint16_t        dark_be = bswap16_fast(RGB565_LE(3, 5, 8));
    const uint32_t *const d5_row  = s_bayer5_spread[y & 3];

    for (int s = 0; s < seg_n; s++) {
        int x  = seg_s[s];
        int xe = seg_e[s];
        for (; x <= xe; x++) {
            int32_t dx2 = (x << 1) - 359;
            int32_t idx = (int32_t)((dy2_sq + (uint32_t)(dx2 * dx2)) >> 7) - (int32_t)LIP_LUT_BASE;
            if (idx < 0) {
                idx = 0;
            } else if (idx >= (int32_t)LIP_LUT_LEN) {
                idx = (int32_t)LIP_LUT_LEN - 1;
            }
            uint16_t pix  = line_buf[x];
            uint32_t d_sp = d5_row[x & 3];

            /* R ∈ [174.4, 177.8]：蓝宝石级 1.8px 极细清透玻璃折光唇边（推镜时隐退） */
            uint32_t lip_r = s_lip_alpha_q5[idx];
            if (lip_r > 0U && lip_vis > 0U) {
                uint32_t ang = fast_atan2_512(dy, x - FB_HALF_W);
                uint32_t a5  = (lip_r * (uint32_t)s_lip_dir_q5[ang] * lip_vis) >> 10;
                if (!is_day) {
                    a5 = (a5 * 22U) >> 5;
                }
                if (a5 > 0U) {
                    uint16_t bg_le  = bswap16_fast(pix);
                    uint16_t lip_le = s_lip_color_le[ang];
                    uint32_t res =
                        ((RGB565_SPREAD(bg_le) * (32U - a5) + RGB565_SPREAD(lip_le) * a5 + d_sp) >> 5) & 0x07E0F81FU;
                    pix = bswap16_fast(RGB565_PACK(res));
                }
            }

            /* R ∈ [177.8, 180.0]：柔边抗锯齿沉入 #030508 贴合物理黑框 */
            uint32_t keep5 = s_rim_keep_q5[idx];
            if (keep5 == 0U) {
                pix = dark_be;
            } else if (keep5 < 32U) {
                uint16_t bg_le = bswap16_fast(pix);
                uint32_t res =
                    ((RGB565_SPREAD(bg_le) * keep5 + RGB565_SPREAD(RGB565_LE(3, 5, 8)) * (32U - keep5) + d_sp) >> 5) &
                    0x07E0F81FU;
                pix = bswap16_fast(RGB565_PACK(res));
            }
            line_buf[x] = pix;
        }
    }
}

/**
 * @brief 单行 6 层球内微缩合成主管道（行末一次性 memcpy 突发写回 PSRAM）
 */
static void IRAM_ATTR __attribute__((noinline)) render_single_row(const render_frame_ctx_t *ctx, int y,
                                                                  uint16_t *const line_buf)
{
    const int xmin = s_circle_xmin[y];
    const int xmax = s_circle_xmax[y];
    if (xmin > xmax) {
        return;
    }

    const uint16_t dark_be = bswap16_fast(RGB565_LE(3, 5, 8));
    const int      bx0     = s_outer_black_xmin[y];
    const int      bx1     = s_outer_black_xmax[y];
    if (bx0 > bx1) {
        fill_line_be(line_buf, xmin, xmax, dark_be);
        memcpy(&ctx->fb_be[y * FB_W + xmin], &line_buf[xmin], (size_t)(xmax - xmin + 1) * sizeof(uint16_t));
        return;
    }
    if (xmin < bx0) {
        fill_line_be(line_buf, xmin, bx0 - 1, dark_be);
    }
    if (bx1 < xmax) {
        fill_line_be(line_buf, bx1 + 1, xmax, dark_be);
    }

    /* 1. Layer 0 (程序化午夜藏蓝背板) & Layer 1 (连续光滑亚克力/玻璃腔壁 + 倒角高光线) */
    if (!ctx->wall_visible) {
        render_backplate_span(ctx, y, bx0, bx1, false, line_buf);
    } else {
        int  b_x0 = 0, b_x1 = -1;
        bool has_back = compute_circle_span(y, ctx->c_back_x, ctx->c_back_y, ctx->r_back_sq, bx0, bx1, &b_x0, &b_x1);
        if (!has_back) {
            shade_sphere_wall_span(ctx, y, bx0, bx1, line_buf);
        } else {
            if (bx0 < b_x0) {
                shade_sphere_wall_span(ctx, y, bx0, b_x0 - 1, line_buf);
            }
            render_backplate_span(ctx, y, b_x0, b_x1, true, line_buf);
            if (b_x1 < bx1) {
                shade_sphere_wall_span(ctx, y, b_x1 + 1, bx1, line_buf);
            }
        }
    }

    /* 2. 计算球壳内口 R_INNER_CLIP=174.5 裁剪区间（孤峰实实在在遮挡在内壁前方！） */
    int  in_x0     = bx0;
    int  in_x1     = bx1;
    bool has_inner = true;
    if (ctx->wall_visible) {
        has_inner = compute_circle_span(y, FB_HALF_W, FB_HALF_H, ctx->r_inner_clip_sq, bx0, bx1, &in_x0, &in_x1);
    }

    /* 3. Layer 2：独立抠像微缩珠峰孤峰 (z=0.52) */
    if (has_inner) {
        blend_v4_peak_row(ctx, y, in_x0, in_x1, line_buf);
    }

    /* 4. Layer 3：z=0.38 偏心球腔截面亮白云（9px 极窄纯 Alpha 羽化，严格约束于球壳内口） */
    if (ctx->cloud_enabled && has_inner) {
        int  cl_x0          = in_x0;
        int  cl_x1          = in_x1;
        bool has_cloud_span = true;
        if (ctx->wall_visible) {
            has_cloud_span = compute_circle_span(y, ctx->c_cloud_x, ctx->c_cloud_y, ctx->r_cloud_clip_sq, in_x0, in_x1,
                                                 &cl_x0, &cl_x1);
        }
        if (has_cloud_span) {
            blend_v4_cloud_row(ctx, y, cl_x0, cl_x1, line_buf);
        }
    }

    /* 5. Layer 4：极低矮球底暗蓝雪麓底座 (z=0.25，顶部 80% 整行跳过) */
    if (ctx->fg_enabled && has_inner) {
        blend_v4_fg_row(ctx, y, in_x0, in_x1, line_buf);
    }

    /* 6. Layer 5A：玻璃外唇边 + 抗锯齿沉黑收边，整行一次性突发写回 PSRAM */
    apply_glass_lip_and_rim_row(ctx, y, bx0, bx1, line_buf);
    memcpy(&ctx->fb_be[y * FB_W + xmin], &line_buf[xmin], (size_t)(xmax - xmin + 1) * sizeof(uint16_t));
}

/* 仅每 16 帧主核调用的细分计时冷路径 */
static void __attribute__((noinline)) render_single_row_prof(const render_frame_ctx_t *ctx, int y,
                                                             uint16_t *const line_buf, int64_t *bg_acc,
                                                             int64_t *wall_acc, int64_t *cloud_acc, int64_t *fg_acc)
{
    const int xmin = s_circle_xmin[y];
    const int xmax = s_circle_xmax[y];
    if (xmin > xmax) {
        return;
    }

    const uint16_t dark_be = bswap16_fast(RGB565_LE(3, 5, 8));
    const int      bx0     = s_outer_black_xmin[y];
    const int      bx1     = s_outer_black_xmax[y];
    if (bx0 > bx1) {
        int64_t t0 = esp_timer_get_time();
        fill_line_be(line_buf, xmin, xmax, dark_be);
        memcpy(&ctx->fb_be[y * FB_W + xmin], &line_buf[xmin], (size_t)(xmax - xmin + 1) * sizeof(uint16_t));
        *wall_acc += (esp_timer_get_time() - t0);
        return;
    }
    if (xmin < bx0) {
        fill_line_be(line_buf, xmin, bx0 - 1, dark_be);
    }
    if (bx1 < xmax) {
        fill_line_be(line_buf, bx1 + 1, xmax, dark_be);
    }

    int64_t t0 = esp_timer_get_time();
    if (!ctx->wall_visible) {
        render_backplate_span(ctx, y, bx0, bx1, false, line_buf);
    } else {
        int  b_x0 = 0, b_x1 = -1;
        bool has_back = compute_circle_span(y, ctx->c_back_x, ctx->c_back_y, ctx->r_back_sq, bx0, bx1, &b_x0, &b_x1);
        if (!has_back) {
            shade_sphere_wall_span(ctx, y, bx0, bx1, line_buf);
        } else {
            if (bx0 < b_x0) {
                shade_sphere_wall_span(ctx, y, bx0, b_x0 - 1, line_buf);
            }
            render_backplate_span(ctx, y, b_x0, b_x1, true, line_buf);
            if (b_x1 < bx1) {
                shade_sphere_wall_span(ctx, y, b_x1 + 1, bx1, line_buf);
            }
        }
    }
    int64_t t1 = esp_timer_get_time();

    int  in_x0 = bx0, in_x1 = bx1;
    bool has_inner = true;
    if (ctx->wall_visible) {
        has_inner = compute_circle_span(y, FB_HALF_W, FB_HALF_H, ctx->r_inner_clip_sq, bx0, bx1, &in_x0, &in_x1);
    }
    if (has_inner) {
        blend_v4_peak_row(ctx, y, in_x0, in_x1, line_buf);
    }
    int64_t t2 = esp_timer_get_time();

    if (ctx->cloud_enabled && has_inner) {
        int  cl_x0 = in_x0, cl_x1 = in_x1;
        bool has_cloud_span = true;
        if (ctx->wall_visible) {
            has_cloud_span = compute_circle_span(y, ctx->c_cloud_x, ctx->c_cloud_y, ctx->r_cloud_clip_sq, in_x0, in_x1,
                                                 &cl_x0, &cl_x1);
        }
        if (has_cloud_span) {
            blend_v4_cloud_row(ctx, y, cl_x0, cl_x1, line_buf);
        }
    }
    int64_t t3 = esp_timer_get_time();

    if (ctx->fg_enabled && has_inner) {
        blend_v4_fg_row(ctx, y, in_x0, in_x1, line_buf);
    }
    int64_t t4 = esp_timer_get_time();

    apply_glass_lip_and_rim_row(ctx, y, bx0, bx1, line_buf);
    memcpy(&ctx->fb_be[y * FB_W + xmin], &line_buf[xmin], (size_t)(xmax - xmin + 1) * sizeof(uint16_t));
    int64_t t5 = esp_timer_get_time();

    *wall_acc += (t1 - t0) + (t5 - t4);
    *bg_acc += (t2 - t1);
    *cloud_acc += (t3 - t2);
    *fg_acc += (t4 - t3);
}

/**
 * @brief 按 4 行条带交错调度双核渲染（4×360×2B = 2,880B 严格 64B 对齐）
 */
static void IRAM_ATTR render_stripes(const render_frame_ctx_t *ctx, int stripe_phase, int slot, int64_t *out_bg,
                                     int64_t *out_wall, int64_t *out_cloud, int64_t *out_fg)
{
    uint16_t *const line_buf = s_line_buf[slot];
    const int       step     = (stripe_phase < 0) ? PARALLEL_STRIPE_H : (PARALLEL_STRIPE_H * 2);
    const int       y0       = (stripe_phase < 0) ? 0 : (stripe_phase * PARALLEL_STRIPE_H);

    if (out_bg == NULL) {
        for (int ys = y0; ys < FB_H; ys += step) {
            render_single_row(ctx, ys, line_buf);
            render_single_row(ctx, ys + 1, line_buf);
            render_single_row(ctx, ys + 2, line_buf);
            render_single_row(ctx, ys + 3, line_buf);
        }
    } else {
        int64_t bg_acc = 0, wall_acc = 0, cl_acc = 0, fg_acc = 0;
        for (int ys = y0; ys < FB_H; ys += step) {
            render_single_row_prof(ctx, ys, line_buf, &bg_acc, &wall_acc, &cl_acc, &fg_acc);
            render_single_row_prof(ctx, ys + 1, line_buf, &bg_acc, &wall_acc, &cl_acc, &fg_acc);
            render_single_row_prof(ctx, ys + 2, line_buf, &bg_acc, &wall_acc, &cl_acc, &fg_acc);
            render_single_row_prof(ctx, ys + 3, line_buf, &bg_acc, &wall_acc, &cl_acc, &fg_acc);
        }
        *out_bg    = bg_acc;
        *out_wall  = wall_acc;
        *out_cloud = cl_acc;
        *out_fg    = fg_acc;
    }
}

#ifndef __wasm__
static void render_worker_task(void *arg)
{
    (void)arg;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        render_stripes(&s_frame_ctx, 1, 1, NULL, NULL, NULL, NULL);
        xSemaphoreGive(s_done_sem);
    }
}
#endif

/* 已移除 draw_glass_dome_glint()：彻底告别顶部糊成一团的灰雾脏玻璃横条 */

/* ============================================================================
 * 稀疏近景微雪晶（晴天净空清场，仅实时明显降雪/暴雪天气开启）
 * ============================================================================ */

static void snow_init_particles(void)
{
    const int32_t r_int  = (int32_t)SNOW_BOX_R;
    const int32_t r2_max = r_int * r_int;
    for (int i = 0; i < MAX_SNOW_FLAKES; i++) {
        int32_t rx = 0, ry = 0;
        for (int tries = 0; tries < 12; tries++) {
            uint32_t u = xorshift32();
            rx         = (int32_t)(u % (uint32_t)(r_int * 2 + 1)) - r_int;
            ry         = (int32_t)((u >> 16) % (uint32_t)(r_int * 2 + 1)) - r_int;
            if (rx * rx + ry * ry <= r2_max) {
                break;
            }
            rx = 0;
            ry = 0;
        }
        uint32_t r            = xorshift32();
        s_flakes[i].x_fp      = rx << 16;
        s_flakes[i].y_fp      = ry << 16;
        s_flakes[i].z_255     = (uint8_t)(42U + (r % 118U));
        s_flakes[i].phase     = (uint8_t)((r >> 8) & 0xFFU);
        s_flakes[i].speed_var = (uint8_t)(180U + ((r >> 16) % 76U));
        s_flakes[i].alpha5    = (uint8_t)(11U + ((r >> 24) % 12U));
    }
}

static int compute_active_snow_count(const everest_weather_t *w)
{
    if (w == NULL) {
        return 0;
    }
    uint8_t code = w->weather_code;
    if (code == 75 || code == 86 || code >= 95 || w->snowfall_cm >= 1.0f) {
        return MAX_SNOW_FLAKES;
    }
    if (code == 73 || w->snowfall_cm >= 0.5f) {
        return 28;
    }
    return 0; /* 日常晴天/离线 DEMO 保持纯净午夜钴蓝背板，彻底消除零散白点噪点 */
}

static void snow_update_and_draw(uint16_t *fb_be, const everest_weather_t *w, float dt_sec, float eye_x, float eye_y)
{
    const int   count = compute_active_snow_count(w);
    const float wind_kmh =
        (w != NULL && isfinite(w->wind_speed_kmh)) ? clamp_f32(w->wind_speed_kmh, 0.0f, 140.0f) : 36.0f;
    const float wind_dir = (w != NULL && isfinite(w->wind_dir_deg)) ? w->wind_dir_deg : 270.0f;
    const bool  is_day   = (w != NULL) ? w->is_day : true;

    int   dir_idx   = ((int)lrintf(wind_dir * (256.0f / 360.0f))) & 255;
    float sin_dir   = (float)s_sin_lut[dir_idx] * (1.0f / 16384.0f);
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
    const float   r2_limit   = SNOW_BOX_R * SNOW_BOX_R;
    const float   clip_r2    = SNOW_CLIP_R * SNOW_CLIP_R;

    for (int i = 0; i < count; i++) {
        snow_flake_t *f = &s_flakes[i];
        f->phase        = (uint8_t)(f->phase + phase_step + (uint8_t)(i & 3));

        float fx       = (float)f->x_fp * (1.0f / 65536.0f);
        float fy       = (float)f->y_fp * (1.0f / 65536.0f);
        float z_f      = (float)f->z_255 * (1.0f / 255.0f);
        float nearness = 1.15f - z_f;
        float var      = (float)f->speed_var * (1.0f / 255.0f);
        float sway     = (float)s_sin_lut[f->phase] * (8.5f / 16384.0f);

        fx += (wind_vx_base * nearness * var + sway) * dt_sec;
        fy += (fall_vy_base * nearness * var) * dt_sec;

        if (fx * fx + fy * fy > r2_limit) {
            fx = -fx * 0.92f;
            fy = -fy * 0.92f;
        }
        f->x_fp = (int32_t)lrintf(fx * 65536.0f);
        f->y_fp = (int32_t)lrintf(fy * 65536.0f);

        int   px  = (int)lrintf((float)FB_HALF_W + fx - z_f * eye_x);
        int   py  = (int)lrintf((float)FB_HALF_H + fy - z_f * eye_y);
        float dcx = (float)px - 179.5f;
        float dcy = (float)py - 179.5f;
        float d2  = dcx * dcx + dcy * dcy;
        if (d2 >= clip_r2) {
            continue;
        }

        float    edge_fade = clamp_f32((1.0f - d2 / clip_r2) * 3.5f, 0.0f, 1.0f);
        uint32_t a5        = (uint32_t)lrintf((float)f->alpha5 * edge_fade);
        if (a5 == 0U) {
            continue;
        }

        if (f->z_255 > 110U) {
            blend_pixel_be(fb_be, px, py, snow_sp, snow_be, a5);
        } else if (f->z_255 > 68U) {
            uint32_t a_soft = (a5 * 18U) >> 5;
            blend_pixel_be(fb_be, px, py, snow_sp, snow_be, a5);
            blend_pixel_be(fb_be, px + 1, py, snow_sp, snow_be, a_soft);
            blend_pixel_be(fb_be, px, py + 1, snow_sp, snow_be, a_soft);
        } else {
            uint32_t a_halo = a5 >> 1;
            blend_pixel_be(fb_be, px, py, snow_sp, snow_be, a5);
            blend_pixel_be(fb_be, px - 1, py, snow_sp, snow_be, a_halo);
            blend_pixel_be(fb_be, px + 1, py, snow_sp, snow_be, a_halo);
            blend_pixel_be(fb_be, px, py - 1, snow_sp, snow_be, a_halo);
            blend_pixel_be(fb_be, px, py + 1, snow_sp, snow_be, a_halo);
        }
    }
}

/* ============================================================================
 * 山顶极简高级毛玻璃气象 HUD（微调适配纯净午夜藏蓝高空）
 * ============================================================================ */

static void hud_draw_hline(uint16_t *fb_be, int x0, int x1, int y, uint32_t fg_sp, uint16_t fg_be, uint32_t alpha5)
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

static void hud_draw_vline(uint16_t *fb_be, int x, int y0, int y1, uint32_t fg_sp, uint16_t fg_be, uint32_t alpha5)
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

static void hud_draw_line(uint16_t *fb_be, int x0, int y0, int x1, int y1, uint32_t fg_sp, uint16_t fg_be,
                          uint32_t alpha5)
{
    int dx  = (x1 >= x0) ? (x1 - x0) : (x0 - x1);
    int sx  = (x0 < x1) ? 1 : -1;
    int dy  = -((y1 >= y0) ? (y1 - y0) : (y0 - y1));
    int sy  = (y0 < y1) ? 1 : -1;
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

static void hud_draw_filled_circle(uint16_t *fb_be, int cx, int cy, int r, uint32_t fg_sp, uint16_t fg_be,
                                   uint32_t alpha5)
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

static void hud_draw_circle_ring(uint16_t *fb_be, int cx, int cy, int r, uint32_t fg_sp, uint16_t fg_be,
                                 uint32_t alpha5)
{
    int x   = r;
    int y   = 0;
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

static void hud_draw_text_5x7(uint16_t *fb_be, int x, int y, const char *str, int scale, uint16_t color_le,
                              uint32_t alpha5)
{
    if (str == NULL || alpha5 == 0U) {
        return;
    }
    uint32_t fg_sp = RGB565_SPREAD(color_le);
    uint16_t fg_be = bswap16_fast(color_le);
    int      cur_x = x;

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

static void hud_draw_text_big_2x(uint16_t *fb_be, int x, int y, const char *str, uint16_t color_le, uint32_t alpha5)
{
    if (str == NULL || alpha5 == 0U) {
        return;
    }
    uint32_t fg_sp = RGB565_SPREAD(color_le);
    uint16_t fg_be = bswap16_fast(color_le);
    uint16_t sh_le = RGB565_LE(3, 8, 20);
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
                        blend_pixel_be(fb_be, px0, py0, sh_sp, sh_be, sh_a5);
                        blend_pixel_be(fb_be, px0 + 1, py0, sh_sp, sh_be, sh_a5);
                        blend_pixel_be(fb_be, px0, py0 + 1, sh_sp, sh_be, sh_a5);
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
                    blend_pixel_be(fb_be, px0, py0, fg_sp, fg_be, alpha5);
                    blend_pixel_be(fb_be, px0 + 1, py0, fg_sp, fg_be, alpha5);
                    blend_pixel_be(fb_be, px0, py0 + 1, fg_sp, fg_be, alpha5);
                    blend_pixel_be(fb_be, px0 + 1, py0 + 1, fg_sp, fg_be, alpha5);
                }
            }
        }
        cur_x += (int)g->advance * 2 + 2;
    }
}

static void hud_draw_glass_card(uint16_t *fb_be, uint32_t hud_a5)
{
    /* 微调适配午夜藏蓝高空：更深邃通透的冷蓝毛玻璃衬底与冰蓝描边 */
    uint32_t bg_a5 = (hud_a5 * 19U) >> 5;
    uint16_t bg_le = RGB565_LE(6, 16, 38);
    uint32_t bg_sp = RGB565_SPREAD(bg_le);

    for (int i = 0; i < HUD_CARD_H; i++) {
        int y  = HUD_CARD_Y0 + i;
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

        uint16_t *row    = &fb_be[y * FB_W];
        uint32_t  inv_bg = 32U - bg_a5;
        for (int x = x0; x <= x1; x++) {
            uint16_t dst_le = bswap16_fast(row[x]);
            uint32_t dst_sp = RGB565_SPREAD(dst_le);
            uint32_t res    = ((dst_sp * inv_bg + bg_sp * bg_a5) >> 5) & 0x07E0F81FU;
            row[x]          = bswap16_fast(RGB565_PACK(res));
        }

        uint32_t top_b     = (uint32_t)((HUD_CARD_H - 1 - i) * 255 / HUD_CARD_H);
        uint32_t br        = 42U + ((48U * top_b) >> 8);
        uint32_t bg_c      = 74U + ((64U * top_b) >> 8);
        uint32_t bb        = 118U + ((72U * top_b) >> 8);
        uint16_t bd_le     = RGB565_LE(br, bg_c, bb);
        uint32_t bd_sp     = RGB565_SPREAD(bd_le);
        uint16_t bd_be     = bswap16_fast(bd_le);
        uint32_t border_a5 = (hud_a5 * (12U + ((6U * top_b) >> 8))) >> 5;

        if (i == 0 || i == HUD_CARD_H - 1) {
            hud_draw_hline(fb_be, x0, x1, y, bd_sp, bd_be, border_a5);
        } else {
            int adj_x0      = (i < HUD_CARD_H / 2) ? s_hud_xmin[i - 1] : s_hud_xmin[i + 1];
            int adj_x1      = (i < HUD_CARD_H / 2) ? s_hud_xmax[i - 1] : s_hud_xmax[i + 1];
            int left_end    = (adj_x0 > x0 + 1) ? (adj_x0 - 1) : x0;
            int right_start = (adj_x1 < x1 - 1) ? (adj_x1 + 1) : x1;
            hud_draw_hline(fb_be, x0, left_end, y, bd_sp, bd_be, border_a5);
            hud_draw_hline(fb_be, right_start, x1, y, bd_sp, bd_be, border_a5);
        }
    }
}

static void hud_draw_wind_compass(uint16_t *fb_be, int cx, int cy, int radius, float wind_dir_deg, uint32_t hud_a5)
{
    uint16_t ring_le = RGB565_LE(112, 156, 206);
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

    int     blow_idx = ((int)lrintf((wind_dir_deg + 180.0f) * (256.0f / 360.0f))) & 255;
    int32_t vx       = s_sin_lut[blow_idx];
    int32_t vy       = -s_sin_lut[(blow_idx + 64) & 255];

    int len    = radius - 4;
    int tip_x  = cx + ((vx * len) >> 14);
    int tip_y  = cy + ((vy * len) >> 14);
    int tail_x = cx - ((vx * (len - 2)) >> 14);
    int tail_y = cy - ((vy * (len - 2)) >> 14);

    int w1_idx   = (blow_idx + 104) & 255;
    int w2_idx   = (blow_idx - 104) & 255;
    int wing_len = 5;
    int w1_x     = tip_x + ((s_sin_lut[w1_idx] * wing_len) >> 14);
    int w1_y     = tip_y - ((s_sin_lut[(w1_idx + 64) & 255] * wing_len) >> 14);
    int w2_x     = tip_x + ((s_sin_lut[w2_idx] * wing_len) >> 14);
    int w2_y     = tip_y - ((s_sin_lut[(w2_idx + 64) & 255] * wing_len) >> 14);

    uint16_t arr_le = RGB565_LE(104, 232, 218);
    uint32_t arr_sp = RGB565_SPREAD(arr_le);
    uint16_t arr_be = bswap16_fast(arr_le);

    hud_draw_line(fb_be, tail_x, tail_y, tip_x, tip_y, arr_sp, arr_be, hud_a5);
    hud_draw_line(fb_be, tip_x, tip_y, w1_x, w1_y, arr_sp, arr_be, hud_a5);
    hud_draw_line(fb_be, tip_x, tip_y, w2_x, w2_y, arr_sp, arr_be, hud_a5);
    hud_draw_filled_circle(fb_be, cx, cy, 1, arr_sp, arr_be, hud_a5);
}

static void hud_draw_weather_icon(uint16_t *fb_be, int cx, int cy, uint8_t wmo_code, bool is_day, uint32_t hud_a5)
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
    } else if (wmo_code == 71 || wmo_code == 73 || wmo_code == 75 || wmo_code == 77 || wmo_code == 85 ||
               wmo_code == 86) {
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
    float        v       = isfinite(val) ? clamp_f32(val, min_v, max_v) : fallback_v;
    int          t10     = (int)lrintf(v * 10.0f);
    bool         neg     = (t10 < 0);
    unsigned int abs_t10 = (unsigned int)(neg ? -t10 : t10);
    unsigned int ip      = (abs_t10 / 10U) % 1000U;
    unsigned int fp      = abs_t10 % 10U;
    snprintf(out, out_sz, "%s%u.%u", neg ? "-" : "", ip, fp);
}

static void hud_draw_summit_card(uint16_t *fb_be, const everest_weather_t *w, float zoom_t)
{
    if (zoom_t <= 0.55f) {
        return;
    }
    float    t      = clamp_f32((zoom_t - 0.55f) / 0.45f, 0.0f, 1.0f);
    float    smooth = t * t * (3.0f - 2.0f * t);
    uint32_t hud_a5 = (uint32_t)lrintf(smooth * 32.0f);
    if (hud_a5 == 0U) {
        return;
    }

    everest_weather_t fallback = {
        .temp_c          = -24.5f,
        .apparent_temp_c = -36.8f,
        .wind_speed_kmh  = 42.0f,
        .wind_gusts_kmh  = 58.0f,
        .wind_dir_deg    = 270.0f,
        .snowfall_cm     = 0.2f,
        .humidity_pct    = 58,
        .cloud_cover_pct = 35,
        .weather_code    = 71,
        .is_day          = true,
        .is_live         = false,
        .updated_str     = "DEMO",
    };
    const everest_weather_t *cw = (w != NULL) ? w : &fallback;

    hud_draw_glass_card(fb_be, hud_a5);

    hud_draw_text_5x7(fb_be, 83, 56, "MT. EVEREST 8848M", 1, RGB565_LE(172, 218, 255), hud_a5);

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
    hud_draw_text_big_2x(fb_be, FB_HALF_W - temp_w / 2, 70, buf, RGB565_LE(255, 252, 244), hud_a5);

    format_fixed1(num_buf, sizeof(num_buf), cw->apparent_temp_c, -99.9f, 99.9f, -36.8f);
    unsigned int rh = (cw->humidity_pct <= 100U) ? (unsigned int)cw->humidity_pct : 100U;
    snprintf(buf, sizeof(buf), "FEELS %s%cC  RH %u%%", num_buf, CHAR_DEGREE_CODE, rh);
    int sub_w = measure_text_5x7(buf, 1);
    hud_draw_text_5x7(fb_be, FB_HALF_W - sub_w / 2, 100, buf, 1, RGB565_LE(188, 216, 244), (hud_a5 * 28U) >> 5);

    uint16_t div_le = RGB565_LE(104, 146, 196);
    uint32_t div_sp = RGB565_SPREAD(div_le);
    uint16_t div_be = bswap16_fast(div_le);
    hud_draw_hline(fb_be, 80, 279, 113, div_sp, div_be, (hud_a5 * 11U) >> 5);
    hud_draw_vline(fb_be, 200, 122, 166, div_sp, div_be, (hud_a5 * 11U) >> 5);

    float wind_dir_safe = isfinite(cw->wind_dir_deg) ? cw->wind_dir_deg : 270.0f;
    hud_draw_wind_compass(fb_be, 94, 144, 14, wind_dir_safe, hud_a5);

    float        wind_safe = isfinite(cw->wind_speed_kmh) ? clamp_f32(cw->wind_speed_kmh, 0.0f, 999.0f) : 42.0f;
    unsigned int wind_u    = (unsigned int)lrintf(wind_safe);
    snprintf(buf, sizeof(buf), "%u", wind_u);
    hud_draw_text_5x7(fb_be, 116, 124, buf, 2, RGB565_LE(244, 250, 255), hud_a5);
    int wind_num_w = measure_text_5x7(buf, 2);
    hud_draw_text_5x7(fb_be, 116 + wind_num_w + 4, 131, "KM/H", 1, RGB565_LE(146, 194, 232), (hud_a5 * 26U) >> 5);

    float        gust_safe = isfinite(cw->wind_gusts_kmh) ? clamp_f32(cw->wind_gusts_kmh, 0.0f, 999.0f) : 58.0f;
    unsigned int gust_u    = (unsigned int)lrintf(gust_safe);
    snprintf(buf, sizeof(buf), "GUST %u KM/H", gust_u);
    hud_draw_text_5x7(fb_be, 116, 144, buf, 1, RGB565_LE(166, 202, 234), (hud_a5 * 26U) >> 5);

    float snow_safe = isfinite(cw->snowfall_cm) ? cw->snowfall_cm : 0.0f;
    if (snow_safe >= 0.05f) {
        format_fixed1(num_buf, sizeof(num_buf), snow_safe, 0.0f, 99.9f, 0.0f);
        snprintf(buf, sizeof(buf), "SNOW %s CM", num_buf);
    } else {
        unsigned int cld = (cw->cloud_cover_pct <= 100U) ? (unsigned int)cw->cloud_cover_pct : 100U;
        snprintf(buf, sizeof(buf), "CLOUD %u%%", cld);
    }
    hud_draw_text_5x7(fb_be, 116, 156, buf, 1, RGB565_LE(138, 178, 214), (hud_a5 * 24U) >> 5);

    const int right_cx = 246;
    hud_draw_weather_icon(fb_be, right_cx, 130, cw->weather_code, cw->is_day, hud_a5);

    const char *wmo_lbl = wmo_code_to_label(cw->weather_code);
    int         wmo_w   = measure_text_5x7(wmo_lbl, 1);
    hud_draw_text_5x7(fb_be, right_cx - wmo_w / 2, 144, wmo_lbl, 1, RGB565_LE(238, 248, 255), hud_a5);

    char upd_buf[14];
    if (cw->is_live && cw->updated_str[0] != '\0') {
        const char *t_pos = strchr(cw->updated_str, 'T');
        const char *src   = (t_pos != NULL && t_pos[1] != '\0') ? (t_pos + 1) : cw->updated_str;
        snprintf(upd_buf, sizeof(upd_buf), "%.10s", src);
    } else {
        snprintf(upd_buf, sizeof(upd_buf), "PEAK 8848M");
    }
    int upd_w = measure_text_5x7(upd_buf, 1);
    hud_draw_text_5x7(fb_be, right_cx - upd_w / 2, 156, upd_buf, 1, RGB565_LE(138, 178, 214), (hud_a5 * 22U) >> 5);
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
    uint32_t a5 = (uint32_t)lrintf(7.0f - zoom_t * 4.0f);
    hud_draw_text_5x7(fb_be, 108, 326, buf, 1, RGB565_LE(158, 186, 214), a5);
}

/* ============================================================================
 * 离线预计算查找表、Premultiplied-Alpha 3:2 滤波下采样、行剪枝与云色单流打包
 * ============================================================================ */

static void build_lookup_tables(void)
{
    const float cx        = 179.5f;
    const float cy        = 179.5f;
    const float r2_max    = LENS_R_OUTER * LENS_R_OUTER;
    const float r2_lip_in = LENS_R_GLASS_LIP_IN * LENS_R_GLASS_LIP_IN;
    const float r2_black  = LENS_R_BLACK_SOLID * LENS_R_BLACK_SOLID;

    /* 1. 圆屏有效弦表 (R=180)、玻璃唇边内界弦表 (R=173)、最外 1px 纯黑弦表 (R=179) */
    for (int y = 0; y < FB_H; y++) {
        float dy  = (float)y - cy;
        float rem = r2_max - dy * dy;
        if (rem < 0.0f) {
            s_circle_xmin[y] = FB_W;
            s_circle_xmax[y] = -1;
        } else {
            float half       = sqrtf(rem);
            s_circle_xmin[y] = (int16_t)clamp_i32((int)ceilf(cx - half), 0, FB_W - 1);
            s_circle_xmax[y] = (int16_t)clamp_i32((int)floorf(cx + half), 0, FB_W - 1);
        }

        float rem_l = r2_lip_in - dy * dy;
        if (rem_l < 0.0f) {
            s_lip_in_xmin[y] = FB_W;
            s_lip_in_xmax[y] = -1;
        } else {
            float half_l     = sqrtf(rem_l);
            s_lip_in_xmin[y] = (int16_t)clamp_i32((int)ceilf(cx - half_l), 0, FB_W - 1);
            s_lip_in_xmax[y] = (int16_t)clamp_i32((int)floorf(cx + half_l), 0, FB_W - 1);
        }

        float rem_b = r2_black - dy * dy;
        if (rem_b < 0.0f) {
            s_outer_black_xmin[y] = FB_W;
            s_outer_black_xmax[y] = -1;
        } else {
            float half_b          = sqrtf(rem_b);
            s_outer_black_xmin[y] = (int16_t)clamp_i32((int)ceilf(cx - half_b), 0, FB_W - 1);
            s_outer_black_xmax[y] = (int16_t)clamp_i32((int)floorf(cx + half_b), 0, FB_W - 1);
        }
    }

    /* 2. 1024 项高精度平方根表（r²>>5 -> Q4 半径，精度 1/16px） */
    for (int i = 0; i < 1024; i++) {
        float r          = sqrtf((float)(i << 5));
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
        float a       = atanf((float)k / 64.0f) * rad_to_512;
        s_atan_oct[k] = (uint8_t)clamp_i32((int)lrintf(a), 0, 64);
    }

    /* 4. 512 项单位圆表 + 腔壁漫反射/切向导光/内底倒角/玻璃唇边极角表 */
    const float two_pi_512 = 6.28318530718f / 512.0f;
    for (int i = 0; i < 512; i++) {
        float th        = (float)i * two_pi_512;
        float ca        = cosf(th);
        float sa        = sinf(th);
        s_cos512_q14[i] = (int16_t)lrintf(ca * 16384.0f);
        s_sin512_q14[i] = (int16_t)lrintf(sa * 16384.0f);
        s_wall_inv_w[i] = 1U;

        /* 钢琴黑暗腔漫反射：沉静深邃，仅顶部/左上极柔和暗蓝微光与两侧微妙导光 */
        float top_raw      = clamp_f32(0.50f - 0.50f * (sa * 0.94f + ca * 0.24f), 0.0f, 1.0f);
        float top_diff     = powf(top_raw, 1.55f);
        float side_d       = (fabsf(ca) - 0.90f) * (1.0f / 0.22f);
        float side_guide   = expf(-(side_d * side_d)) * 0.22f;
        float wall_l       = clamp_f32(top_diff * 0.85f + side_guide, 0.0f, 1.0f);
        s_wall_light_q8[i] = (uint8_t)clamp_i32((int)lrintf(wall_l * 255.0f), 0, 255);

        /* 内底圆 R_BACK ±1.5px 极克制微折角高光：顶/侧微亮，底部沉静微光 */
        float b_top       = clamp_f32(0.56f - 0.44f * sa, 0.0f, 1.0f);
        float b_side      = expf(-(((fabsf(ca) - 0.94f) / 0.34f) * ((fabsf(ca) - 0.94f) / 0.34f))) * 0.36f;
        float bev         = clamp_f32(0.20f + 0.68f * powf(b_top, 1.30f) + b_side, 0.18f, 1.0f);
        s_bevel_dir_q8[i] = (uint8_t)clamp_i32((int)lrintf(bev * 255.0f), 0, 255);

        /* 蓝宝石级 1.8px 锐利清透玻璃折光唇边：顶部/左上冰银白清亮，两侧柔和渐隐，底部低调 */
        float lip_nw    = clamp_f32(0.54f - 0.46f * (sa * 0.88f + ca * 0.44f), 0.0f, 1.0f);
        float lip_side  = expf(-(((fabsf(ca) - 0.92f) / 0.24f) * ((fabsf(ca) - 0.92f) / 0.24f))) * 0.22f;
        float lip_dir   = clamp_f32(0.18f + 0.82f * powf(lip_nw, 1.65f) + lip_side, 0.16f, 1.0f);
        s_lip_dir_q5[i] = (uint8_t)clamp_i32((int)lrintf(lip_dir * 32.0f), 5, 32);

        float    hl       = powf(lip_nw, 1.60f);
        uint32_t lr       = (uint32_t)clamp_i32((int)lrintf(68.0f + 130.0f * hl), 60, 198);
        uint32_t lg       = (uint32_t)clamp_i32((int)lrintf(96.0f + 126.0f * hl), 82, 222);
        uint32_t lb       = (uint32_t)clamp_i32((int)lrintf(132.0f + 116.0f * hl), 112, 248);
        s_lip_color_le[i] = RGB565_LE(lr, lg, lb);
    }

    /* 4B. 预计算 5-bit Alpha 展开格式 Bayer 舍入偏置表（64B L1，绝不跨通道溢出） */
    for (int by = 0; by < 4; by++) {
        for (int bx = 0; bx < 4; bx++) {
            uint32_t d5             = (uint32_t)s_bayer16[by][bx] * 2U + 1U; /* 1..31 */
            s_bayer5_spread[by][bx] = (d5 << 21) | (d5 << 11) | d5;
        }
    }

    /* 5. Layer 0 午夜钴蓝背板 16 相位标准 4x4 Bayer 预烘焙直出表（量化前抖动，等效 9-10-9 bit！） */
    for (int i = 0; i < 128; i++) {
        float t = (float)i / 127.0f;
        /* 日间：#030A22 (3,10,34) -> #0D2558 (13,37,88) */
        float dr = 3.0f + 10.0f * t;
        float dg = 10.0f + 27.0f * t;
        float db = 34.0f + 54.0f * t;

        /* 夜间：#020716 (2,7,22) -> #071638 (7,22,56) */
        float nr = 2.0f + 5.0f * t;
        float ng = 7.0f + 15.0f * t;
        float nb = 22.0f + 34.0f * t;

        for (int p = 0; p < 16; p++) {
            float tb               = ((float)p + 0.5f) * (1.0f / 16.0f);
            int   r5               = clamp_i32((int)floorf(dr * (31.0f / 255.0f) + tb), 0, 31);
            int   g6               = clamp_i32((int)floorf(dg * (63.0f / 255.0f) + tb), 0, 63);
            int   b5               = clamp_i32((int)floorf(db * (31.0f / 255.0f) + tb), 0, 31);
            s_back_day_bayer[p][i] = bswap16_fast((uint16_t)((r5 << 11) | (g6 << 5) | b5));

            r5                       = clamp_i32((int)floorf(nr * (31.0f / 255.0f) + tb), 0, 31);
            g6                       = clamp_i32((int)floorf(ng * (63.0f / 255.0f) + tb), 0, 63);
            b5                       = clamp_i32((int)floorf(nb * (31.0f / 255.0f) + tb), 0, 31);
            s_back_night_bayer[p][i] = bswap16_fast((uint16_t)((r5 << 11) | (g6 << 5) | b5));
        }
    }

    /* 背板线性半径亮度等级表（索引 r ∈ [0..255px]，告别中心 d2>>7 非线性阶跃） */
    for (int r = 0; r < 256; r++) {
        float u            = clamp_f32((float)r / 168.0f, 0.0f, 1.0f);
        float g            = 1.0f - smoothstep_f32(0.0f, 1.0f, u);
        s_back_grad_lvl[r] = (uint8_t)clamp_i32((int)lrintf(127.0f * g), 0, 127);
    }

    /* 6. Layer 1 钢琴黑/深海曜石内腔壁衰减曲线 & 16 相位 Bayer 预烘焙直出表 */
    for (int i = 0; i < 256; i++) {
        float t            = (float)i / 255.0f;
        float atten        = (1.0f - 0.30f * powf(t, 1.25f)) * (1.0f - 0.40f * smoothstep_f32(0.72f, 1.0f, t));
        s_wall_atten_q8[i] = (uint8_t)clamp_i32((int)lrintf(atten * 255.0f), 0, 255);
    }
    for (int i = 0; i < 128; i++) {
        float t = (float)i / 127.0f;
        /* 日间钢琴黑/深海曜石：#03050B (3,5,11) -> #131D2F (19,29,47) */
        float wr = 3.0f + 16.0f * t;
        float wg = 5.0f + 24.0f * t;
        float wb = 11.0f + 36.0f * t;

        /* 夜间：#020408 (2,4,8) -> #0C1322 (12,19,34) */
        float nr = 2.0f + 10.0f * t;
        float ng = 4.0f + 15.0f * t;
        float nb = 8.0f + 26.0f * t;

        for (int p = 0; p < 16; p++) {
            float tb               = ((float)p + 0.5f) * (1.0f / 16.0f);
            int   r5               = clamp_i32((int)floorf(wr * (31.0f / 255.0f) + tb), 0, 31);
            int   g6               = clamp_i32((int)floorf(wg * (63.0f / 255.0f) + tb), 0, 63);
            int   b5               = clamp_i32((int)floorf(wb * (31.0f / 255.0f) + tb), 0, 31);
            s_wall_day_bayer[p][i] = bswap16_fast((uint16_t)((r5 << 11) | (g6 << 5) | b5));

            r5                       = clamp_i32((int)floorf(nr * (31.0f / 255.0f) + tb), 0, 31);
            g6                       = clamp_i32((int)floorf(ng * (63.0f / 255.0f) + tb), 0, 63);
            b5                       = clamp_i32((int)floorf(nb * (31.0f / 255.0f) + tb), 0, 31);
            s_wall_night_bayer[p][i] = bswap16_fast((uint16_t)((r5 << 11) | (g6 << 5) | b5));
        }
    }

    /* 7. Layer 3 流云靠偏心 R_CLOUD_Z 内缘 9px 极窄洁净亮白纯 Alpha 径向羽化表 */
    for (int d = 0; d < CLOUD_FEATHER_PX + 2; d++) {
        float cw                 = clamp_f32(((float)d - 1.0f) / (float)(CLOUD_FEATHER_PX - 1), 0.0f, 1.0f);
        float a_mul              = cw * cw * (3.0f - 2.0f * cw);
        s_cloud_edge_alpha_q5[d] = (uint8_t)clamp_i32((int)lrintf(a_mul * 32.0f), 0, 32);
    }

    /* 8. Layer 5A 蓝宝石级 1.8px 锐利清透玻璃折光外唇边 [174.4, 177.8] + 沉黑 [177.8, 180.0] */
    for (uint32_t i = 0; i < LIP_LUT_LEN; i++) {
        uint32_t sq4 = (i + LIP_LUT_BASE) << 7;
        float    r   = sqrtf((float)sq4) * 0.5f;

        /* 极细锐利玻璃折光高光线：峰值在 r ≈ 176.2，半高宽约 1.8px */
        float d_lip = (r - 176.2f) * (1.0f / 1.05f);
        float lip_env =
            expf(-(d_lip * d_lip)) * smoothstep_f32(174.4f, 175.3f, r) * (1.0f - smoothstep_f32(177.1f, 177.8f, r));
        float lip_a       = lip_env * 20.0f;
        s_lip_alpha_q5[i] = (uint8_t)clamp_i32((int)lrintf(lip_a), 0, 22);

        /* 最外 R∈[177.8, 180.0] 柔和抗锯齿沉入 #030508 贴合物理黑框 */
        float k          = 1.0f - smoothstep_f32(177.8f, LENS_R_BLACK_SOLID + 0.6f, r);
        s_rim_keep_q5[i] = (uint8_t)clamp_i32((int)lrintf(k * 32.0f), 0, 32);
    }

    /* 10. 夜间高寒月夜色温表（R>=G 严格保持冷银/琥珀月光峰顶，彻底杜绝发绿） */
    for (int r = 0; r < 32; r++) {
        int ro           = (r * 66 + 50) / 100;
        s_night_r_lut[r] = (uint16_t)((uint32_t)clamp_i32(ro, 0, 31) << 11);
    }
    for (int g = 0; g < 64; g++) {
        int go           = (g * 65 + 50) / 100;
        s_night_g_lut[g] = (uint16_t)((uint32_t)clamp_i32(go, 0, 63) << 5);
    }
    for (int b = 0; b < 32; b++) {
        int bo           = (b * 92 + 50) / 100 + 2;
        s_night_b_lut[b] = (uint16_t)clamp_i32(bo, 0, 31);
    }

    /* 11. 256 项定点正弦表 (Q1.14) */
    const float two_pi_256 = 6.28318530718f / 256.0f;
    for (int i = 0; i < 256; i++) {
        s_sin_lut[i] = (int16_t)lrintf(sinf((float)i * two_pi_256) * 16384.0f);
    }

    /* 12. HUD 毛玻璃圆角卡片水平边界 */
    for (int i = 0; i < HUD_CARD_H; i++) {
        int inset = 0;
        if (i < HUD_CARD_R) {
            float dy = (float)(HUD_CARD_R - i) - 0.5f;
            float dx = sqrtf(fmaxf(0.0f, (float)(HUD_CARD_R * HUD_CARD_R) - dy * dy));
            inset    = HUD_CARD_R - (int)floorf(dx + 0.5f);
        } else if (i >= HUD_CARD_H - HUD_CARD_R) {
            float dy = (float)(i - (HUD_CARD_H - 1 - HUD_CARD_R)) - 0.5f;
            float dx = sqrtf(fmaxf(0.0f, (float)(HUD_CARD_R * HUD_CARD_R) - dy * dy));
            inset    = HUD_CARD_R - (int)floorf(dx + 0.5f);
        }
        if (inset < 0) {
            inset = 0;
        }
        s_hud_xmin[i] = (int16_t)(HUD_CARD_X0 + inset);
        s_hud_xmax[i] = (int16_t)(HUD_CARD_X1 - inset);
    }
}

/**
 * @brief 720x720 -> 480x480 Premultiplied-Alpha 精确 3:2 区域加权滤波（杜绝山脊黑边/灰边！）
 */
static void downsample_premul_720_to_480(const uint16_t *src_rgb, const uint8_t *src_a, uint16_t *dst_rgb,
                                         uint8_t *dst_a)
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
        const uint16_t *r0    = &src_rgb[sy0 * 720U];
        const uint16_t *r1    = &src_rgb[sy1 * 720U];
        const uint8_t  *a0    = &src_a[sy0 * 720U];
        const uint8_t  *a1    = &src_a[sy1 * 720U];
        uint16_t       *out_c = &dst_rgb[dy * PAN_COLOR_SIZE];
        uint8_t        *out_a = &dst_a[dy * PAN_COLOR_SIZE];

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
            uint32_t wa00   = (wy0 * wx0) * (uint32_t)a0[sx0];
            uint32_t wa01   = (wy0 * wx1) * (uint32_t)a0[sx1];
            uint32_t wa10   = (wy1 * wx0) * (uint32_t)a1[sx0];
            uint32_t wa11   = (wy1 * wx1) * (uint32_t)a1[sx1];
            uint32_t wa_sum = wa00 + wa01 + wa10 + wa11;

            if (wa_sum == 0U) {
                out_a[dx] = 0U;
                out_c[dx] = 0U;
                continue;
            }

            uint32_t ao = (wa_sum + 4U) / 9U;
            if (ao > 255U) {
                ao = 255U;
            }
            out_a[dx] = (uint8_t)ao;

            uint16_t p00    = bswap16_fast(r0[sx0]);
            uint16_t p01    = bswap16_fast(r0[sx1]);
            uint16_t p10    = bswap16_fast(r1[sx0]);
            uint16_t p11    = bswap16_fast(r1[sx1]);
            float    inv_wa = 1.0f / (float)wa_sum;
            float    rf =
                (float)((p00 >> 11) * wa00 + (p01 >> 11) * wa01 + (p10 >> 11) * wa10 + (p11 >> 11) * wa11) * inv_wa;
            float gf = (float)(((p00 >> 5) & 0x3FU) * wa00 + ((p01 >> 5) & 0x3FU) * wa01 + ((p10 >> 5) & 0x3FU) * wa10 +
                               ((p11 >> 5) & 0x3FU) * wa11) *
                       inv_wa;
            float bf =
                (float)((p00 & 0x1FU) * wa00 + (p01 & 0x1FU) * wa01 + (p10 & 0x1FU) * wa10 + (p11 & 0x1FU) * wa11) *
                inv_wa;
            float tb       = ((float)s_bayer16[dy & 3][dx & 3] + 0.5f) * (1.0f / 16.0f);
            int   r        = clamp_i32((int)floorf(rf + tb), 0, 31);
            int   g        = clamp_i32((int)floorf(gf + tb), 0, 63);
            int   b        = clamp_i32((int)floorf(bf + tb), 0, 31);
            int   rb_max_5 = (r >= b) ? r : b;
            int   g_lim_6  = (rb_max_5 << 1) | (rb_max_5 >> 4);
            if (g > g_lim_6) {
                g = g_lim_6;
            }
            out_c[dx] = bswap16_fast((uint16_t)((r << 11) | (g << 5) | b));
        }
    }
}

/**
 * @brief 通用 Premultiplied-Alpha 双线性下采样兜底（兼容非 720x720 孤峰资源）
 */
static void downsample_premul_bilinear(const uint16_t *src_rgb, const uint8_t *src_a, uint16_t sw, uint16_t sh,
                                       uint16_t *dst_rgb, uint8_t *dst_a, uint16_t dw, uint16_t dh)
{
    for (uint32_t y = 0; y < dh; y++) {
        uint32_t        sy_fp = ((y * (uint32_t)(sh - 1U)) << 8) / (uint32_t)(dh - 1U);
        uint32_t        sy0   = sy_fp >> 8;
        uint32_t        sy1   = (sy0 + 1U < sh) ? (sy0 + 1U) : sy0;
        uint32_t        fy    = sy_fp & 0xFFU;
        uint32_t        iy    = 256U - fy;
        const uint16_t *r0    = &src_rgb[sy0 * sw];
        const uint16_t *r1    = &src_rgb[sy1 * sw];
        const uint8_t  *a0    = &src_a[sy0 * sw];
        const uint8_t  *a1    = &src_a[sy1 * sw];
        uint16_t       *out_c = &dst_rgb[y * dw];
        uint8_t        *out_a = &dst_a[y * dw];

        for (uint32_t x = 0; x < dw; x++) {
            uint32_t sx_fp = ((x * (uint32_t)(sw - 1U)) << 8) / (uint32_t)(dw - 1U);
            uint32_t sx0   = sx_fp >> 8;
            uint32_t sx1   = (sx0 + 1U < sw) ? (sx0 + 1U) : sx0;
            uint32_t fx    = sx_fp & 0xFFU;
            uint32_t ix    = 256U - fx;

            uint32_t w00 = (iy * ix) >> 8;
            uint32_t w01 = (iy * fx) >> 8;
            uint32_t w10 = (fy * ix) >> 8;
            uint32_t w11 = (fy * fx) >> 8;

            uint32_t wa00   = w00 * (uint32_t)a0[sx0];
            uint32_t wa01   = w01 * (uint32_t)a0[sx1];
            uint32_t wa10   = w10 * (uint32_t)a1[sx0];
            uint32_t wa11   = w11 * (uint32_t)a1[sx1];
            uint32_t wa_sum = wa00 + wa01 + wa10 + wa11;

            if (wa_sum == 0U) {
                out_a[x] = 0U;
                out_c[x] = 0U;
                continue;
            }
            uint32_t ao = (wa_sum + 128U) >> 8;
            if (ao > 255U) {
                ao = 255U;
            }
            out_a[x] = (uint8_t)ao;

            uint16_t p00    = bswap16_fast(r0[sx0]);
            uint16_t p01    = bswap16_fast(r0[sx1]);
            uint16_t p10    = bswap16_fast(r1[sx0]);
            uint16_t p11    = bswap16_fast(r1[sx1]);
            float    inv_wa = 1.0f / (float)wa_sum;
            float    rf =
                (float)((p00 >> 11) * wa00 + (p01 >> 11) * wa01 + (p10 >> 11) * wa10 + (p11 >> 11) * wa11) * inv_wa;
            float gf = (float)(((p00 >> 5) & 0x3FU) * wa00 + ((p01 >> 5) & 0x3FU) * wa01 + ((p10 >> 5) & 0x3FU) * wa10 +
                               ((p11 >> 5) & 0x3FU) * wa11) *
                       inv_wa;
            float bf =
                (float)((p00 & 0x1FU) * wa00 + (p01 & 0x1FU) * wa01 + (p10 & 0x1FU) * wa10 + (p11 & 0x1FU) * wa11) *
                inv_wa;
            float tb       = ((float)s_bayer16[y & 3][x & 3] + 0.5f) * (1.0f / 16.0f);
            int   r        = clamp_i32((int)floorf(rf + tb), 0, 31);
            int   g        = clamp_i32((int)floorf(gf + tb), 0, 63);
            int   b        = clamp_i32((int)floorf(bf + tb), 0, 31);
            int   rb_max_5 = (r >= b) ? r : b;
            int   g_lim_6  = (rb_max_5 << 1) | (rb_max_5 >> 4);
            if (g > g_lim_6) {
                g = g_lim_6;
            }
            out_c[x] = bswap16_fast((uint16_t)((r << 11) | (g << 5) | b));
        }
    }
}

/**
 * @brief 旧版 EVST v3 无 Alpha 下采样兼容路径（720 -> 480）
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
        const uint16_t *r0  = &src[sy0 * 720U];
        const uint16_t *r1  = &src[sy1 * 720U];
        uint16_t       *out = &dst[dy * PAN_COLOR_SIZE];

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

            uint32_t r = ((p00 >> 11) * w00 + (p01 >> 11) * w01 + (p10 >> 11) * w10 + (p11 >> 11) * w11 + 4U) / 9U;
            uint32_t g = (((p00 >> 5) & 0x3FU) * w00 + ((p01 >> 5) & 0x3FU) * w01 + ((p10 >> 5) & 0x3FU) * w10 +
                          ((p11 >> 5) & 0x3FU) * w11 + 4U) /
                         9U;
            uint32_t b =
                ((p00 & 0x1FU) * w00 + (p01 & 0x1FU) * w01 + (p10 & 0x1FU) * w10 + (p11 & 0x1FU) * w11 + 4U) / 9U;

            out[dx] = bswap16_fast((uint16_t)((r << 11) | (g << 5) | b));
        }
    }
}

static void downsample_rgb565_be_bilinear(const uint16_t *src, uint16_t sw, uint16_t sh, uint16_t *dst, uint16_t dw,
                                          uint16_t dh)
{
    for (uint32_t y = 0; y < dh; y++) {
        uint32_t        sy_fp = ((y * (uint32_t)(sh - 1U)) << 8) / (uint32_t)(dh - 1U);
        uint32_t        sy0   = sy_fp >> 8;
        uint32_t        sy1   = (sy0 + 1U < sh) ? (sy0 + 1U) : sy0;
        uint32_t        fy    = sy_fp & 0xFFU;
        uint32_t        iy    = 256U - fy;
        const uint16_t *r0    = &src[sy0 * sw];
        const uint16_t *r1    = &src[sy1 * sw];
        uint16_t       *out   = &dst[y * dw];

        for (uint32_t x = 0; x < dw; x++) {
            uint32_t sx_fp = ((x * (uint32_t)(sw - 1U)) << 8) / (uint32_t)(dw - 1U);
            uint32_t sx0   = sx_fp >> 8;
            uint32_t sx1   = (sx0 + 1U < sw) ? (sx0 + 1U) : sx0;
            uint32_t fx    = sx_fp & 0xFFU;
            uint32_t ix    = 256U - fx;

            uint16_t p00 = bswap16_fast(r0[sx0]);
            uint16_t p01 = bswap16_fast(r0[sx1]);
            uint16_t p10 = bswap16_fast(r1[sx0]);
            uint16_t p11 = bswap16_fast(r1[sx1]);

            uint32_t w00 = (iy * ix) >> 8;
            uint32_t w01 = (iy * fx) >> 8;
            uint32_t w10 = (fy * ix) >> 8;
            uint32_t w11 = (fy * fx) >> 8;

            uint32_t r = ((p00 >> 11) * w00 + (p01 >> 11) * w01 + (p10 >> 11) * w10 + (p11 >> 11) * w11 + 128U) >> 8;
            uint32_t g = (((p00 >> 5) & 0x3FU) * w00 + ((p01 >> 5) & 0x3FU) * w01 + ((p10 >> 5) & 0x3FU) * w10 +
                          ((p11 >> 5) & 0x3FU) * w11 + 128U) >>
                         8;
            uint32_t b =
                ((p00 & 0x1FU) * w00 + (p01 & 0x1FU) * w01 + (p10 & 0x1FU) * w10 + (p11 & 0x1FU) * w11 + 128U) >> 8;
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
 * @brief 扫描孤峰 Alpha 每行非透明半开区间 [begin, end) 与最大 Alpha
 * @return 首个非透明像素所在行 Y（无则 -1）
 */
static int32_t scan_alpha_spans(const uint8_t *alpha, uint16_t w, uint16_t h, uint8_t *out_max_a,
                                alpha_span_u16_t *out_span, uint16_t max_h)
{
    int32_t  first_y = -1;
    uint16_t lim_h   = (h < max_h) ? h : max_h;
    for (uint16_t y = 0; y < lim_h; y++) {
        const uint8_t *row = &alpha[(uint32_t)y * (uint32_t)w];
        uint16_t       b   = w;
        uint16_t       e   = 0;
        uint8_t        mx  = 0;
        for (uint16_t x = 0; x < w; x++) {
            uint8_t a = row[x];
            if (a > mx) {
                mx = a;
            }
            if (a > 0U) {
                if (x < b) {
                    b = x;
                }
                e = (uint16_t)(x + 1U);
            }
        }
        out_max_a[y] = mx;
        if (b < e) {
            out_span[y].begin = b;
            out_span[y].end   = e;
            if (first_y < 0 && mx >= 16U) {
                first_y = (int32_t)y;
            }
        } else {
            out_span[y].begin = w;
            out_span[y].end   = 0;
        }
    }
    for (uint16_t y = lim_h; y < max_h; y++) {
        out_max_a[y]      = 0;
        out_span[y].begin = w;
        out_span[y].end   = 0;
    }
    return first_y;
}

/**
 * @brief 准备 V4 PSRAM 缓存资产（0 内部 SRAM 大缓存！）
 */
static void prepare_v4_caches(void)
{
    s_peak_src_top_y = -1;
    memset(s_peak480_row_max_a, 0, sizeof(s_peak480_row_max_a));
    memset(s_peak720_row_max_a, 0, sizeof(s_peak720_row_max_a));

    /* 1. PSRAM 480x480 孤峰双缓冲（Premultiplied-Alpha 3:2 精确滤波，兼容 v3 无 Alpha） */
    if (s_assets.color_w > PAN_COLOR_SIZE && s_assets.color_h > PAN_COLOR_SIZE) {
        size_t pan_px = (size_t)PAN_COLOR_SIZE * PAN_COLOR_SIZE;
        if (s_peak_pan480 == NULL) {
            s_peak_pan480 =
                (uint16_t *)heap_caps_aligned_alloc(64, pan_px * sizeof(uint16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
            if (s_peak_pan480 == NULL) {
                s_peak_pan480 =
                    (uint16_t *)heap_caps_malloc(pan_px * sizeof(uint16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
            }
        }

        if (s_assets.peak_alpha != NULL) {
            if (s_peak_pan480_alpha == NULL) {
                s_peak_pan480_alpha = (uint8_t *)heap_caps_aligned_alloc(64, pan_px * sizeof(uint8_t),
                                                                         MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
                if (s_peak_pan480_alpha == NULL) {
                    s_peak_pan480_alpha =
                        (uint8_t *)heap_caps_malloc(pan_px * sizeof(uint8_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
                }
            }
        } else if (s_peak_pan480_alpha != NULL) {
            heap_caps_free(s_peak_pan480_alpha);
            s_peak_pan480_alpha = NULL;
        }

        if (s_peak_pan480 != NULL) {
            s_pan_w = PAN_COLOR_SIZE;
            s_pan_h = PAN_COLOR_SIZE;
            if (s_assets.peak_alpha != NULL && s_peak_pan480_alpha != NULL) {
                if (s_assets.color_w == 720 && s_assets.color_h == 720) {
                    downsample_premul_720_to_480(s_assets.color_rgb565, s_assets.peak_alpha, s_peak_pan480,
                                                 s_peak_pan480_alpha);
                } else {
                    downsample_premul_bilinear(s_assets.color_rgb565, s_assets.peak_alpha, s_assets.color_w,
                                               s_assets.color_h, s_peak_pan480, s_peak_pan480_alpha, PAN_COLOR_SIZE,
                                               PAN_COLOR_SIZE);
                }
                scan_alpha_spans(s_peak_pan480_alpha, PAN_COLOR_SIZE, PAN_COLOR_SIZE, s_peak480_row_max_a,
                                 s_peak480_row_span, PAN_COLOR_SIZE);
            } else {
                if (s_assets.color_w == 720 && s_assets.color_h == 720) {
                    downsample_rgb565_be_720_to_480(s_assets.color_rgb565, s_peak_pan480);
                } else {
                    downsample_rgb565_be_bilinear(s_assets.color_rgb565, s_assets.color_w, s_assets.color_h,
                                                  s_peak_pan480, PAN_COLOR_SIZE, PAN_COLOR_SIZE);
                }
            }
        }
    }

    if (s_assets.peak_alpha != NULL) {
        s_peak_src_top_y = scan_alpha_spans(s_assets.peak_alpha, s_assets.color_w, s_assets.color_h,
                                            s_peak720_row_max_a, s_peak720_row_span, MAX_PEAK_FULL_H);
    }

    /* 2. PSRAM 512x220 单流打包暖粉白流云 */
    memset(s_cloud_row_max_a, 255, sizeof(s_cloud_row_max_a));
    if (s_assets.cloud_alpha != NULL && s_assets.cloud_w >= 32 && s_assets.cloud_h >= 16) {
        int lim_h = (s_assets.cloud_h < MAX_CLOUD_H_LUT) ? (int)s_assets.cloud_h : MAX_CLOUD_H_LUT;
        for (int y = 0; y < lim_h; y++) {
            const uint8_t *row = &s_assets.cloud_alpha[(uint32_t)y * (uint32_t)s_assets.cloud_w];
            uint8_t        mx  = 0;
            for (int x = 0; x < (int)s_assets.cloud_w; x++) {
                if (row[x] > mx) {
                    mx = row[x];
                }
            }
            s_cloud_row_max_a[y] = mx;
        }
    }

    if (s_assets.cloud_rgb565 != NULL && s_assets.cloud_alpha != NULL && s_assets.cloud_w >= 32 &&
        s_assets.cloud_h >= 16) {
        if (s_cloud_packed != NULL && (s_cloud_pk_w != s_assets.cloud_w || s_cloud_pk_h != s_assets.cloud_h)) {
            heap_caps_free(s_cloud_packed);
            s_cloud_packed = NULL;
        }
        size_t total_px = (size_t)s_assets.cloud_w * (size_t)s_assets.cloud_h;
        if (s_cloud_packed == NULL) {
            s_cloud_packed = (uint32_t *)heap_caps_aligned_alloc(64, total_px * sizeof(uint32_t),
                                                                 MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
            if (s_cloud_packed == NULL) {
                s_cloud_packed =
                    (uint32_t *)heap_caps_malloc(total_px * sizeof(uint32_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
            }
        }
        if (s_cloud_packed != NULL) {
            s_cloud_pk_w = s_assets.cloud_w;
            s_cloud_pk_h = s_assets.cloud_h;
            for (size_t i = 0; i < total_px; i++) {
                uint16_t le       = bswap16_fast(s_assets.cloud_rgb565[i]);
                s_cloud_packed[i] = ((uint32_t)s_assets.cloud_alpha[i] << 16) | (uint32_t)le;
            }
        }
    }

    /* 3. 低矮雪麓底座行最大 Alpha 剪枝表（顶部 80% 整行跳过） */
    memset(s_fg_row_max_a, 255, sizeof(s_fg_row_max_a));
    if (s_assets.fg_alpha != NULL && s_assets.fg_w >= 32 && s_assets.fg_h >= 16) {
        int lim_h = (s_assets.fg_h < MAX_FG_H_LUT) ? (int)s_assets.fg_h : MAX_FG_H_LUT;
        for (int y = 0; y < lim_h; y++) {
            const uint8_t *row = &s_assets.fg_alpha[(uint32_t)y * (uint32_t)s_assets.fg_w];
            uint8_t        mx  = 0;
            for (int x = 0; x < (int)s_assets.fg_w; x++) {
                if (row[x] > mx) {
                    mx = row[x];
                }
            }
            s_fg_row_max_a[y] = mx;
        }
    }

    ESP_LOGI(TAG,
             "V4 caches ready: pan480=%s(%ux%u, a8=%s, top_y=%ld), cloud_pk=%s(%ux%u), fg=%s(%ux%u yoff=%d), "
             "cl_yoff=%d, int_free=%u B",
             (s_peak_pan480 != NULL) ? "ON" : "OFF", s_pan_w, s_pan_h, (s_peak_pan480_alpha != NULL) ? "ON" : "OFF",
             (long)s_peak_src_top_y, (s_cloud_packed != NULL) ? "PACKED-1STRM" : "RAW", s_cloud_pk_w, s_cloud_pk_h,
             (s_assets.fg_rgb565 != NULL && s_assets.fg_alpha != NULL) ? "ON" : "NONE", s_assets.fg_w, s_assets.fg_h,
             (int)s_assets.fg_y_offset, (int)s_assets.cloud_y_offset,
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
}

/**
 * @brief 计算光滑圆球内腔壁（R_BACK -> R_WALL_OUT）沿 512 极角方向的环宽倒数 Q12 表
 */
static void update_wall_polar_lut(float eye_x, float eye_y, float zoom_t, float r_back, float r_wall_out)
{
    if (s_wall_lut_valid && fabsf(eye_x - s_wall_lut_ex) < 0.08f && fabsf(eye_y - s_wall_lut_ey) < 0.08f &&
        fabsf(zoom_t - s_wall_lut_zt) < 0.004f) {
        return;
    }

    /* 内圆心相对外圆心偏移 (-eye_x, -eye_y)，向量 v = c_out - c_in = (+eye_x, +eye_y) */
    const float vx  = eye_x;
    const float vy  = eye_y;
    const float v2  = vx * vx + vy * vy;
    const float ro2 = r_wall_out * r_wall_out;

    for (int i = 0; i < 512; i++) {
        float ca    = (float)s_cos512_q14[i] * (1.0f / 16384.0f);
        float sa    = (float)s_sin512_q14[i] * (1.0f / 16384.0f);
        float udotv = ca * vx + sa * vy;
        float disc  = ro2 - (v2 - udotv * udotv);
        float s     = udotv + sqrtf((disc > 1.0f) ? disc : 1.0f);
        float w     = s - r_back;
        if (w < 1.5f) {
            w = 1.5f;
        }
        float inv_q12   = (255.0f / (w * 16.0f)) * 4096.0f;
        s_wall_inv_w[i] = (uint16_t)clamp_i32((int)lrintf(inv_q12), 1, 65535);
    }

    s_wall_lut_valid = true;
    s_wall_lut_ex    = eye_x;
    s_wall_lut_ey    = eye_y;
    s_wall_lut_zt    = zoom_t;
}

/* ============================================================================
 * 对外公共 API 实现（签名 100% 保持不变）
 * ============================================================================ */

esp_err_t everest_renderer_init(const everest_assets_t *assets)
{
    if (assets == NULL || assets->color_rgb565 == NULL || assets->color_w < 64 || assets->color_h < 64) {
        ESP_LOGE(TAG, "Invalid everest_assets_t parameters");
        return ESP_ERR_INVALID_ARG;
    }

    s_assets           = *assets;
    s_cleared_fb_count = 0;
    s_cleared_fbs[0]   = NULL;
    s_cleared_fbs[1]   = NULL;
    s_wall_lut_valid   = false;
    s_cloud_a5_lut_key = 0xFFFFFFFFU;

    if (!s_initialized) {
        build_lookup_tables();
        snow_init_particles();

#ifndef __wasm__
        s_done_sem = xSemaphoreCreateBinaryStatic(&s_done_sem_buf);
        if (s_done_sem == NULL) {
            ESP_LOGE(TAG, "Failed to create render sync semaphore");
            return ESP_ERR_NO_MEM;
        }

        int caller_core = xPortGetCoreID();
        s_worker_core   = (caller_core == 0) ? 1 : 0;

        BaseType_t ok = xTaskCreatePinnedToCore(render_worker_task, "everest_ren_w", WORKER_STACK_BYTES, NULL,
                                                WORKER_TASK_PRIO, &s_worker_task, s_worker_core);
        if (ok != pdPASS) {
            s_worker_task = NULL;
            ESP_LOGW(TAG, "Dual-core worker task creation failed, falling back to single-core");
        } else {
            ESP_LOGI(TAG, "V4 Sphere-Diorama dual-core renderer ready (caller core=%d, worker core=%d)", caller_core,
                     s_worker_core);
        }
#endif
        s_initialized = true;
    }

    prepare_v4_caches();

    ESP_LOGI(TAG,
             "Assets bound (EVST v%u): peak_img=%ux%u(a8=%d), cloud=%ux%u(rgb=%d), fg=%ux%u, peak=(%u,%u), sky_row=%u, "
             "flash=%d",
             (unsigned)s_assets.format_version, s_assets.color_w, s_assets.color_h,
             (s_assets.peak_alpha != NULL) ? 1 : 0, s_assets.cloud_w, s_assets.cloud_h,
             (s_assets.cloud_rgb565 != NULL) ? 1 : 0, s_assets.fg_w, s_assets.fg_h, s_assets.peak_x, s_assets.peak_y,
             s_assets.peak_sky_row, (int)s_assets.from_flash);

    return ESP_OK;
}

void everest_renderer_toggle_zoom(void)
{
    bool cur = atomic_load(&s_zoom_target);
    atomic_store(&s_zoom_target, !cur);
}

bool everest_renderer_is_zoomed(void) { return atomic_load(&s_zoom_target); }

void everest_renderer_render_frame(uint16_t *fb_rgb565_be, const imu_pose_t *pose, const everest_weather_t *weather,
                                   float dt_sec, float fps)
{
    if (!s_initialized || fb_rgb565_be == NULL || s_assets.color_rgb565 == NULL) {
        return;
    }

    const int64_t t0_us = esp_timer_get_time();

    /* 1. 限幅帧间隔防止异常跳变 */
    float dt = clamp_f32(dt_sec, 0.001f, 0.100f);

    /* 2. 1.25s Cubic Ease-In-Out 推镜动画 */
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
        zoom_t    = 1.0f - 4.0f * inv * inv * inv;
    }

    /* 3. ±15° 极速跟手 IMU 映射 */
    float target_roll;
    float target_pitch;
    if (pose != NULL && pose->valid && isfinite(pose->roll_deg) && isfinite(pose->pitch_deg)) {
        target_roll  = clamp_f32(pose->roll_deg, -IMU_MAX_ANGLE_DEG, IMU_MAX_ANGLE_DEG) / IMU_MAX_ANGLE_DEG;
        target_pitch = clamp_f32(pose->pitch_deg, -IMU_MAX_ANGLE_DEG, IMU_MAX_ANGLE_DEG) / IMU_MAX_ANGLE_DEG;
    } else {
        s_idle_phase += dt * 30.0f;
        if (s_idle_phase >= 256.0f) {
            s_idle_phase -= 256.0f;
        }
        int p1       = ((int)s_idle_phase) & 255;
        int p2       = ((int)(s_idle_phase * 0.7f + 64.0f)) & 255;
        target_roll  = (float)s_sin_lut[p1] * (0.24f / 16384.0f);
        target_pitch = (float)s_sin_lut[p2] * (0.16f / 16384.0f);
    }

    float imu_alpha = clamp_f32(dt * 45.0f, 0.65f, 0.92f);
    s_smooth_roll += (target_roll - s_smooth_roll) * imu_alpha;
    s_smooth_pitch += (target_pitch - s_smooth_pitch) * imu_alpha;

    /* 4. 球腔内底圆与光滑内壁几何（±15° 满行程 eye = ±30px，175.5 - 142.0 = 33.5 > 30 永不穿帮） */
    float max_eye  = LENS_MAX_EYE_PAN + (LENS_MAX_EYE_ZOOM - LENS_MAX_EYE_PAN) * zoom_t;
    float eye_x    = s_smooth_roll * max_eye;
    float eye_y    = s_smooth_pitch * max_eye * 0.88f;
    float eye_mag2 = eye_x * eye_x + eye_y * eye_y;
    if (eye_mag2 > max_eye * max_eye) {
        float scale_e = max_eye / sqrtf(eye_mag2);
        eye_x *= scale_e;
        eye_y *= scale_e;
    }
    float eye_mag = sqrtf(eye_mag2 > max_eye * max_eye ? max_eye * max_eye : eye_mag2);

    float r_back       = LENS_R_BACK_PAN + 65.0f * zoom_t; /* 142 -> 207 推镜平滑扩张出屏 */
    float r_wall_out   = LENS_R_WALL_OUT + 12.0f * zoom_t;
    bool  wall_visible = ((r_back - eye_mag) < (LENS_R_OUTER - 0.5f));
    if (wall_visible) {
        update_wall_polar_lut(eye_x, eye_y, zoom_t, r_back, r_wall_out);
    }

    /* 5. Layer 2：独立抠像微缩珠峰孤峰（z=0.52，全景 480x480 1:1 / 推镜 720x720 1:1） */
    const float cw_f       = (float)s_assets.color_w;
    const float ch_f       = (float)s_assets.color_h;
    const float base_ratio = ((cw_f < ch_f) ? cw_f : ch_f) / (float)FB_W;

    const float scale_pan  = base_ratio * 0.75f; /* 720 -> 1.50 (480 空间严格 1.000) */
    const float scale_zoom = base_ratio * 0.50f; /* 720 -> 1.00 (720 原画严格 1:1) */
    const float cur_scale  = scale_pan + (scale_zoom - scale_pan) * zoom_t;

    float peak_x =
        (s_assets.peak_x > 0 && s_assets.peak_x < s_assets.color_w) ? (float)s_assets.peak_x : (cw_f * 0.500f);
    float peak_y =
        (s_assets.peak_y > 0 && s_assets.peak_y < s_assets.color_h) ? (float)s_assets.peak_y : (ch_f * 0.28f);

    /* 全景零倾角构图：峰尖稳稳落在 y ≈ 94（[86..102]），底部严丝合缝扎根球底无悬空黑缝 */
    float pan_cx_max_off = cw_f * 0.50f - (float)FB_HALF_W * scale_pan - 20.0f * scale_pan;
    if (pan_cx_max_off < 0.0f) {
        pan_cx_max_off = 0.0f;
    }
    float pan_cx     = clamp_f32(cw_f * 0.500f + (peak_x - cw_f * 0.500f) * 0.35f, cw_f * 0.500f - pan_cx_max_off,
                                 cw_f * 0.500f + pan_cx_max_off);
    float pan_cy_max = ch_f - 1.0f - (float)FB_HALF_H * scale_pan;
    float pan_cy_tip = peak_y + ((float)FB_HALF_H - 102.0f) * scale_pan;
    float pan_cy     = clamp_f32(pan_cy_tip, (float)FB_HALF_H * scale_pan * 0.50f, pan_cy_max);

    /* 推镜焦点：(peak_x, peak_y - 36)，上方纯净午夜蓝高空完美承托毛玻璃 HUD */
    const bool has_peak_a     = (s_assets.peak_alpha != NULL);
    float      half_span_zoom = (float)FB_HALF_W * scale_zoom + 10.0f * scale_zoom;
    float      min_cx         = (half_span_zoom < cw_f * 0.48f) ? half_span_zoom : (cw_f * 0.48f);
    float      goal_cx        = clamp_f32(peak_x, min_cx, cw_f - 1.0f - min_cx);
    float      goal_cy_raw    = peak_y - 36.0f * scale_zoom;
    float      min_cy         = has_peak_a ? 0.0f : ((half_span_zoom < ch_f * 0.48f) ? half_span_zoom : (ch_f * 0.48f));
    float      max_cy         = ch_f - 1.0f - ((half_span_zoom < ch_f * 0.48f) ? half_span_zoom : (ch_f * 0.48f));
    float      goal_cy        = clamp_f32(goal_cy_raw, min_cy, max_cy);

    float cur_cx = pan_cx + (goal_cx - pan_cx) * zoom_t;
    float cur_cy = pan_cy + (goal_cy - pan_cy) * zoom_t;

    const bool use_pan480 =
        (s_peak_pan480 != NULL) && (cur_scale >= 1.26f) && (!has_peak_a || s_peak_pan480_alpha != NULL);
    const uint16_t *active_peak   = use_pan480 ? s_peak_pan480 : s_assets.color_rgb565;
    const uint8_t  *active_peak_a = has_peak_a ? (use_pan480 ? s_peak_pan480_alpha : s_assets.peak_alpha) : NULL;
    const uint16_t  active_peak_w = use_pan480 ? s_pan_w : s_assets.color_w;
    const uint16_t  active_peak_h = use_pan480 ? s_pan_h : s_assets.color_h;
    const float     pk_ratio_x    = (float)active_peak_w / cw_f;
    const float     pk_ratio_y    = (float)active_peak_h / ch_f;
    const float     pk_step       = cur_scale * pk_ratio_x;
    const float     pk_z_mul      = 0.52f + (0.28f - 0.52f) * zoom_t;

    /* 6. Layer 3：实时天气动态云量（透明度 + 软阈值收缩双维度映射，热循环 0 额外开销） */
    const float   wind_kmh  = (weather != NULL && isfinite(weather->wind_speed_kmh))
                                  ? clamp_f32(weather->wind_speed_kmh, 0.0f, 140.0f)
                                  : 36.0f;
    const float   wind_dir  = (weather != NULL && isfinite(weather->wind_dir_deg)) ? weather->wind_dir_deg : 270.0f;
    const uint8_t cloud_pct = (weather != NULL) ? weather->cloud_cover_pct : 45;
    const uint8_t wmo_code  = (weather != NULL) ? weather->weather_code : 0;
    const bool    is_day    = (weather != NULL) ? weather->is_day : true;

    const bool  has_cloud = (s_assets.cloud_alpha != NULL) && (s_assets.cloud_w >= 32) && (s_assets.cloud_h >= 16);
    const float cl_w_f    = has_cloud ? (float)s_assets.cloud_w : 512.0f;

    int   wind_idx  = ((int)lrintf(wind_dir * (256.0f / 360.0f))) & 255;
    float sin_dir   = (float)s_sin_lut[wind_idx] * (1.0f / 16384.0f);
    float horz_sign = -sin_dir;
    if (horz_sign > -0.35f && horz_sign < 0.35f) {
        horz_sign = (horz_sign >= 0.0f) ? 0.35f : -0.35f;
    }
    float cloud_speed_px = 18.0f + wind_kmh * 0.24f;
    float cloud_vx       = horz_sign * cloud_speed_px;
    if (cloud_vx > -16.0f && cloud_vx < 16.0f) {
        cloud_vx = (cloud_vx >= 0.0f) ? 16.0f : -16.0f;
    }
    s_cloud_scroll_u -= cloud_vx * dt;
    while (s_cloud_scroll_u < 0.0f) {
        s_cloud_scroll_u += cl_w_f;
    }
    while (s_cloud_scroll_u >= cl_w_f) {
        s_cloud_scroll_u -= cl_w_f;
    }

    float eff_pct = clamp_f32((float)cloud_pct, 0.0f, 100.0f);
    if (wmo_code == 3 || wmo_code == 45 || wmo_code == 48 || wmo_code == 75 || wmo_code >= 95) {
        eff_pct = fmaxf(eff_pct, 75.0f);
    }
    float   cl_op_pan;
    uint8_t cloud_cut_u8;
    if (eff_pct <= 3.0f) {
        cl_op_pan    = 0.0f;
        cloud_cut_u8 = 255U;
    } else {
        float c      = eff_pct * 0.01f;
        cl_op_pan    = powf(c, 0.68f);
        cloud_cut_u8 = (uint8_t)clamp_i32((int)lrintf((1.0f - c) * 96.0f), 0, 120);
    }
    float    cl_op            = cl_op_pan * (1.0f - 0.70f * zoom_t);
    uint32_t cloud_opacity_q8 = (uint32_t)clamp_i32((int)lrintf(cl_op * 256.0f), 0, 256);

    /* 7. 确保新帧缓冲圆外 21.5% 死区已清黑 */
    ensure_deadzone_cleared(fb_rgb565_be);

    /* 8. 填充双核共享只读帧上下文 */
    render_frame_ctx_t *ctx = &s_frame_ctx;
    ctx->fb_be              = fb_rgb565_be;

    ctx->c_back_x = FB_HALF_W - (int32_t)lrintf(eye_x);
    ctx->c_back_y = FB_HALF_H - (int32_t)lrintf(eye_y);
    /* 背板高光中心偏上，推镜态平滑回归屏幕中央偏上承托 HUD */
    ctx->light_cx = wall_visible ? ctx->c_back_x : FB_HALF_W;
    ctx->light_cy =
        (wall_visible ? ctx->c_back_y : FB_HALF_H) - (int32_t)lrintf(0.24f * (wall_visible ? r_back : 148.0f));
    ctx->r_back_sq    = (int32_t)lrintf(r_back * r_back);
    ctx->r_back_q4    = (int32_t)lrintf(r_back * 16.0f);
    ctx->wall_visible = wall_visible;

    const float cl_z_mul    = 0.38f + (0.14f - 0.38f) * zoom_t;
    float       r_cloud     = LENS_R_CLOUD_Z + 28.0f * zoom_t;
    ctx->r_inner_clip_sq    = (int32_t)lrintf(LENS_R_INNER_CLIP * LENS_R_INNER_CLIP);
    ctx->c_cloud_x          = FB_HALF_W - (int32_t)lrintf(cl_z_mul * eye_x);
    ctx->c_cloud_y          = FB_HALF_H - (int32_t)lrintf(cl_z_mul * eye_y);
    ctx->r_cloud_clip_sq    = (int32_t)lrintf(r_cloud * r_cloud);
    ctx->r_cloud_clip_q4    = (int32_t)lrintf(r_cloud * 16.0f);
    float r_cf              = r_cloud - (float)CLOUD_FEATHER_PX;
    ctx->r_cloud_feather_sq = (int32_t)lrintf(r_cf * r_cf);

    ctx->peak_rgb565    = active_peak;
    ctx->peak_alpha     = active_peak_a;
    ctx->peak_row_max_a = (active_peak_a != NULL) ? (use_pan480 ? s_peak480_row_max_a : s_peak720_row_max_a) : NULL;
    ctx->peak_row_span  = (active_peak_a != NULL) ? (use_pan480 ? s_peak480_row_span : s_peak720_row_span) : NULL;
    ctx->peak_w         = active_peak_w;
    ctx->peak_h         = active_peak_h;
    ctx->peak_w_max     = (int32_t)active_peak_w - 1;
    ctx->peak_h_max     = (int32_t)active_peak_h - 1;
    ctx->peak_step_fp   = (fabsf(pk_step - 1.0f) < 0.002f) ? 65536 : (int32_t)lrintf(pk_step * 65536.0f);
    ctx->peak_u0_fp =
        (int32_t)lrintf(((cur_cx * pk_ratio_x) + (pk_z_mul * eye_x - (float)FB_HALF_W) * pk_step) * 65536.0f);
    ctx->peak_v0_fp =
        (int32_t)lrintf(((cur_cy * pk_ratio_y) + (pk_z_mul * eye_y - (float)FB_HALF_H) * pk_step) * 65536.0f);
    ctx->peak_is_pan480 = use_pan480;

    /* Layer 3：流云参数 */
    ctx->cloud_enabled = has_cloud && (cloud_opacity_q8 > 4U) && (cloud_cut_u8 < 255U);
    if (ctx->cloud_enabled) {
        const float base_yoff =
            (s_assets.format_version >= 3 && s_assets.cloud_y_offset > 0) ? (float)s_assets.cloud_y_offset : 144.0f;
        const float cl_y0 = base_yoff + (242.0f - base_yoff) * zoom_t - cl_z_mul * eye_y;
        float       du_cl, dv_cl;
        if (s_assets.format_version >= 3) {
            du_cl = 1.0f - 0.16f * zoom_t;
            dv_cl = 1.0f - 0.12f * zoom_t;
        } else {
            du_cl = (cl_w_f / 460.0f) * (1.0f - 0.20f * zoom_t);
            dv_cl = ((float)(s_assets.cloud_h - 1)) / 200.0f;
        }

        uint32_t lut_key = (cloud_opacity_q8 << 8) | (uint32_t)cloud_cut_u8;
        if (s_cloud_a5_lut_key != lut_key) {
            uint32_t span = 255U - (uint32_t)cloud_cut_u8;
            for (uint32_t a = 0; a < 256U; a++) {
                if (a <= (uint32_t)cloud_cut_u8 || a <= 4U) {
                    s_cloud_a5_lut[a] = 0U;
                } else {
                    uint32_t a_eff    = ((a - (uint32_t)cloud_cut_u8) * 255U) / span;
                    uint32_t a5       = (a_eff * cloud_opacity_q8 + 1024U) >> 11;
                    s_cloud_a5_lut[a] = (uint8_t)((a5 > 32U) ? 32U : a5);
                }
            }
            s_cloud_a5_lut_key = lut_key;
        }

        ctx->cloud_alpha      = s_assets.cloud_alpha;
        ctx->cloud_rgb565     = s_assets.cloud_rgb565;
        ctx->cloud_packed     = s_cloud_packed;
        ctx->cloud_w          = s_assets.cloud_w;
        ctx->cloud_h          = s_assets.cloud_h;
        ctx->cloud_h_max      = (int32_t)s_assets.cloud_h - 1;
        ctx->cloud_pow2_w     = is_power_of_two(s_assets.cloud_w);
        ctx->cloud_mask_x     = (uint32_t)s_assets.cloud_w - 1U;
        ctx->cloud_has_color  = (s_assets.cloud_rgb565 != NULL);
        ctx->cloud_du_fp      = (fabsf(du_cl - 1.0f) < 0.002f) ? 65536 : (int32_t)lrintf(du_cl * 65536.0f);
        ctx->cloud_dv_fp      = (fabsf(dv_cl - 1.0f) < 0.002f) ? 65536 : (int32_t)lrintf(dv_cl * 65536.0f);
        ctx->cloud_u0_fp      = (int32_t)lrintf((s_cloud_scroll_u + (cl_z_mul * eye_x) * du_cl) * 65536.0f);
        ctx->cloud_v0_fp      = (int32_t)lrintf((-cl_y0 * dv_cl) * 65536.0f);
        ctx->cloud_opacity_q8 = cloud_opacity_q8;

        uint16_t fb_cl_le      = is_day ? RGB565_LE(246, 224, 228) : RGB565_LE(116, 142, 188);
        ctx->cloud_fallback_sp = RGB565_SPREAD(fb_cl_le);
    }

    /* Layer 4：极低矮球底暗蓝雪麓底座（z=0.25，兼容 v4 460x160 yoff=300 与 v3 460x280） */
    const bool has_fg =
        (s_assets.fg_rgb565 != NULL && s_assets.fg_alpha != NULL && s_assets.fg_w >= 64 && s_assets.fg_h >= 32);
    float    fg_vis    = has_fg ? (1.0f - smoothstep_f32(0.0f, 0.72f, zoom_t)) : 0.0f;
    uint32_t fg_vis_q5 = (uint32_t)clamp_i32((int)lrintf(fg_vis * 32.0f), 0, 32);
    ctx->fg_enabled    = has_fg && (fg_vis_q5 > 0U);
    if (ctx->fg_enabled) {
        float fg_scale    = 1.0f - 0.22f * zoom_t;
        float fg_drop_y   = 60.0f * zoom_t;
        float fg_full_cx  = (float)s_assets.fg_w * 0.500f;
        float fg_full_cy  = (float)s_assets.fg_w * 0.500f;
        float fg_local_cy = fg_full_cy - (float)s_assets.fg_y_offset;

        ctx->fg_rgb565  = s_assets.fg_rgb565;
        ctx->fg_alpha   = s_assets.fg_alpha;
        ctx->fg_w       = s_assets.fg_w;
        ctx->fg_h       = s_assets.fg_h;
        ctx->fg_w_max   = (int32_t)s_assets.fg_w - 1;
        ctx->fg_h_max   = (int32_t)s_assets.fg_h - 1;
        ctx->fg_step_fp = (zoom_t < 0.001f) ? 65536 : (int32_t)lrintf(fg_scale * 65536.0f);
        ctx->fg_u0_fp   = (int32_t)lrintf((fg_full_cx + (0.25f * eye_x) - (float)FB_HALF_W * fg_scale) * 65536.0f);
        ctx->fg_v0_fp =
            (int32_t)lrintf((fg_local_cy + (0.25f * eye_y) - ((float)FB_HALF_H + fg_drop_y) * fg_scale) * 65536.0f);
        ctx->fg_vis_q5 = fg_vis_q5;
    }

    /* Layer 5A：玻璃外唇边随球腔平滑隐退 */
    float lip_vis   = 1.0f - smoothstep_f32(0.0f, 0.80f, zoom_t);
    ctx->lip_vis_q5 = (uint32_t)clamp_i32((int)lrintf(lip_vis * 32.0f), 0, 32);
    ctx->is_day     = is_day;

    /* 9. 内存屏障 + 双核 4 行交错协同渲染 */
    __sync_synchronize();
    const int64_t t1_us = esp_timer_get_time();

    int64_t    bg_us = 0, wall_us = 0, cloud_us = 0, fg_us = 0;
    const bool sample_sub = ((s_prof_frames & 15U) == 0U);
#ifndef __wasm__
    if (s_worker_task != NULL && s_done_sem != NULL) {
        xTaskNotifyGive(s_worker_task);
        if (sample_sub) {
            render_stripes(ctx, 0, 0, &bg_us, &wall_us, &cloud_us, &fg_us);
        } else {
            render_stripes(ctx, 0, 0, NULL, NULL, NULL, NULL);
        }
        xSemaphoreTake(s_done_sem, portMAX_DELAY);
    } else
#endif
    {
        if (sample_sub) {
            render_stripes(ctx, -1, 0, &bg_us, &wall_us, &cloud_us, &fg_us);
        } else {
            render_stripes(ctx, -1, 0, NULL, NULL, NULL, NULL);
        }
    }
    const int64_t t2_us = esp_timer_get_time();

    /* 10. 稀疏微雪晶（仅明显降雪时绘制，晴天/DEMO 保持午夜钴蓝背板纯净） */
    snow_update_and_draw(fb_rgb565_be, weather, dt, eye_x, eye_y);
    const int64_t t3_us = esp_timer_get_time();

    /* 11. 山顶毛玻璃 Open-Meteo 气象 HUD 与左下微弱 FPS */
    hud_draw_summit_card(fb_rgb565_be, weather, zoom_t);
    hud_draw_fps_indicator(fb_rgb565_be, fps, zoom_t);
    const int64_t t4_us = esp_timer_get_time();

    /* 12. 5 秒细分性能遥测 */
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
        ESP_LOGI(TAG,
                 "First frame V4 fb_be probe: wall(180,22)=0x%04X back(180,60)=0x%04X peak(180,140)=0x%04X "
                 "fg(180,320)=0x%04X",
                 (unsigned)fb_rgb565_be[22 * FB_W + 180], (unsigned)fb_rgb565_be[60 * FB_W + 180],
                 (unsigned)fb_rgb565_be[140 * FB_W + 180], (unsigned)fb_rgb565_be[320 * FB_W + 180]);
    } else if ((t4_us - s_prof_last_us) >= 5000000LL && s_prof_frames > 0U) {
#ifndef __wasm__
        float inv_f      = 1.0f / (1000.0f * (float)s_prof_frames);
        float inv_sub    = (s_prof_sub_frames > 0U) ? (1.0f / (1000.0f * (float)s_prof_sub_frames)) : 0.0f;
        float prep_ms    = (float)s_prof_prep_us * inv_f;
        float stripes_ms = (float)s_prof_stripes_us * inv_f;
        float bg_ms      = (float)s_prof_bg_us * inv_sub;
        float cloud_ms   = (float)s_prof_cloud_us * inv_sub;
        float fg_ms      = (float)s_prof_fg_us * inv_sub;
        float wall_ms    = (float)s_prof_wall_us * inv_sub;
        float snow_ms    = (float)s_prof_snow_us * inv_f;
        float hud_ms     = (float)s_prof_hud_us * inv_f;
        ESP_LOGI(TAG,
                 "[ren_prof_v4] total=%.1fms (prep=%.2f stripes=%.1f [peak=%.1f cloud=%.1f fg=%.1f wall=%.1f] "
                 "snow=%.2f hud=%.2f) pan480=%d wall_vis=%d cl_u=%.0f eye=(%.1f,%.1f) px=(%04X,%04X,%04X,%04X)",
                 prep_ms + stripes_ms + snow_ms + hud_ms, prep_ms, stripes_ms, bg_ms, cloud_ms, fg_ms, wall_ms, snow_ms,
                 hud_ms, (int)ctx->peak_is_pan480, (int)ctx->wall_visible, s_cloud_scroll_u, eye_x, eye_y,
                 (unsigned)fb_rgb565_be[22 * FB_W + 180], (unsigned)fb_rgb565_be[60 * FB_W + 180],
                 (unsigned)fb_rgb565_be[140 * FB_W + 180], (unsigned)fb_rgb565_be[320 * FB_W + 180]);
#endif
        s_prof_last_us    = t4_us;
        s_prof_prep_us    = 0;
        s_prof_stripes_us = 0;
        s_prof_bg_us      = 0;
        s_prof_wall_us    = 0;
        s_prof_cloud_us   = 0;
        s_prof_fg_us      = 0;
        s_prof_snow_us    = 0;
        s_prof_hud_us     = 0;
        s_prof_frames     = 0;
        s_prof_sub_frames = 0;
    }
}
