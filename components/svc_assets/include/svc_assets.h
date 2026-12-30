/**
 * @file svc_assets.h
 * @brief 珠峰视觉资产加载与兜底生成服务接口（支持 EVST v4 球内孤峰 + 兼容 v1 / v2 / v3）
 *
 * 【所属分层】Service（领域服务层 — components/svc_assets）
 * 【依赖方向】仅单向依赖 everest_common（everest_types），与具体显示硬件解耦
 * 【核心职责】
 *   1. 从 Flash 自定义数据分区 "assets"（subtype 0x40）读取并校验 64 字节 EVST v4（及兼容 v1/v2/v3）
 *      二进制资产，将其整块搬运至 16MB Octal PSRAM 以满足 30 FPS 多层合成带宽需求；
 *   2. EVST v4 协议与 v3 共用 64B 文件头（version=4），采用 6 段连续排布（独立孤峰 RGB565 + Alpha8、
 *      低矮球底雪麓 RGB565 + Alpha8、无缝流云 RGB565 + Alpha8），执行全数据区 IEEE 802.3 CRC32 校验；
 *   3. 当 Flash 尚未烧录有效资产或 CRC32 校验失败时，自动在 PSRAM 中程序化生成一套同规格
 *      V4 球内孤峰兜底资产（format_version=4），确保板子任何状态下均能亮屏展示完整 3D 效果。
 * 【线程模型】
 *   svc_assets_load() 与 svc_assets_free() 仅在初始化/清理阶段调用；加载完成后返回的
 *   资产缓冲区为只读数据，可由双核渲染任务无锁并发读取。
 */

#pragma once

#include <stdint.h>
#include "esp_err.h"
#include "everest_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define EVST_ASSET_MAGIC        0x54535645UL   /**< 文件头魔数 "EVST"（小端字节序） */
#define EVST_ASSET_VERSION_V1   1U             /**< v1：3 段（color + depth + cloud_alpha） */
#define EVST_ASSET_VERSION_V2   2U             /**< v2：4 段（v1 + cloud_rgb565） */
#define EVST_ASSET_VERSION_V3   3U             /**< v3：5 段多平面（peak + fg RGB565/A8 + cloud RGB565/A8） */
#define EVST_ASSET_VERSION_V4   4U             /**< v4：6 段球内孤峰（peak RGB565/A8 + fg RGB565/A8 + cloud RGB565/A8） */
#define EVST_ASSET_VERSION      EVST_ASSET_VERSION_V4

/**
 * @brief 64 字节小端 EVST v3 多平面二进制资产头（与 tools/gen_everest_assets.py 严格对齐）
 *
 * offset 64 起 5 段数据紧邻连续排布（总字节数 = data_size）：
 *   1. 远景主峰 RGB565 大端 : peak_w * peak_h * 2
 *   2. 近景峡谷 RGB565 大端 : fg_w * fg_h * 2
 *   3. 近景峡谷 Alpha8      : fg_w * fg_h
 *   4. 无缝云海 RGB565 大端 : cloud_w * cloud_h * 2
 *   5. 无缝云海 Alpha8      : cloud_w * cloud_h
 */
typedef struct __attribute__((packed)) {
    uint32_t magic;               /**< offset 0 : 固定为 EVST_ASSET_MAGIC (0x54535645) */
    uint32_t version;             /**< offset 4 : v3 为 EVST_ASSET_VERSION_V3(3)；v4 为 EVST_ASSET_VERSION_V4(4) */
    uint16_t peak_w;              /**< offset 8 : 远景主峰图宽度（默认 720） */
    uint16_t peak_h;              /**< offset 10: 远景主峰图高度（默认 720） */
    uint16_t fg_w;                /**< offset 12: 近景层宽度（默认 460） */
    uint16_t fg_h;                /**< offset 14: 近景层高度（v4 默认 160，v3 默认 280） */
    uint16_t cloud_w;             /**< offset 16: 横向无缝云海宽度（默认 512） */
    uint16_t cloud_h;             /**< offset 18: 横向无缝云海高度（默认 220） */
    uint16_t peak_x;              /**< offset 20: 主峰尖在远景原画中的精确 X 锚点 */
    uint16_t peak_y;              /**< offset 22: 主峰尖在远景原画中的精确 Y 锚点 */
    int16_t  fg_y_offset;         /**< offset 24: 近景图在 460x460 全景坐标系中的起始 Y（v4 默认 300，v3 默认 180） */
    int16_t  cloud_y_offset;      /**< offset 26: 中景云海在 360 屏零倾角下的基准起始 Y（v4 默认 144，v3 默认 136） */
    uint16_t peak_sky_row;        /**< offset 28: 远景 720 原画纯天空/透明顶界安全行 */
    uint16_t flags;               /**< offset 30: 扩展标志位（当前恒为 0） */
    uint32_t data_size;           /**< offset 32: 数据区字节数之和（v3 默认 1,761,120 B；v4 默认 2,113,920 B） */
    uint32_t crc32;               /**< offset 36: offset 64 起 data_size 字节的 IEEE 802.3 CRC32（0=跳过） */
    uint8_t  reserved[24];        /**< offset 40: 预留对齐字节，恒为 0 */
} evst_asset_v3_header_t;

_Static_assert(sizeof(evst_asset_v3_header_t) == 64, "EVST v3 asset header must be exactly 64 bytes");

/**
 * @brief 64 字节小端 EVST v4 球内孤峰二进制资产头（与 v3 头部布局完全同构，仅 version = 4）
 *
 * offset 64 起 6 段数据紧邻连续排布（总字节数 = data_size = 3*p + 3*f + 3*c，默认 2,113,920 B）：
 *   1. peak_rgb565  : peak_w * peak_h * 2   (默认 720*720*2 = 1,036,800 B，大端 RGB565)
 *   2. peak_alpha   : peak_w * peak_h * 1   (默认 720*720   =   518,400 B，8-bit Alpha 遮罩)
 *   3. fg_rgb565    : fg_w * fg_h * 2       (默认 460*160*2 =   147,200 B，大端 RGB565)
 *   4. fg_alpha     : fg_w * fg_h * 1       (默认 460*160   =    73,600 B，8-bit Alpha 遮罩)
 *   5. cloud_rgb565 : cloud_w * cloud_h * 2 (默认 512*220*2 =   225,280 B，大端 RGB565)
 *   6. cloud_alpha  : cloud_w * cloud_h * 1 (默认 512*220   =   112,640 B，8-bit Alpha 遮罩)
 */
typedef evst_asset_v3_header_t evst_asset_v4_header_t;

_Static_assert(sizeof(evst_asset_v4_header_t) == 64, "EVST v4 asset header must be exactly 64 bytes");

/**
 * @brief 64 字节小端 EVST v1/v2 历史兼容资产头（保留供旧分区优雅向后兼容）
 */
typedef struct __attribute__((packed)) {
    uint32_t magic;               /**< offset 0 : 固定为 EVST_ASSET_MAGIC (0x54535645) */
    uint32_t version;             /**< offset 4 : 支持 EVST_ASSET_VERSION_V1(1) 与 EVST_ASSET_VERSION_V2(2) */
    uint16_t color_w;             /**< offset 8 : 主图宽度（默认 720） */
    uint16_t color_h;             /**< offset 10: 主图高度（默认 720） */
    uint16_t depth_w;             /**< offset 12: 深度图宽度（默认 360） */
    uint16_t depth_h;             /**< offset 14: 深度图高度（默认 360） */
    uint16_t cloud_w;             /**< offset 16: 云雾图宽度（默认 256） */
    uint16_t cloud_h;             /**< offset 18: 云雾图高度（默认 256） */
    uint16_t peak_x;              /**< offset 20: 主峰顶在主图坐标系中的 X 锚点 */
    uint16_t peak_y;              /**< offset 22: 主峰顶在主图坐标系中的 Y 锚点 */
    uint32_t color_offset;        /**< offset 24: 主图数据字节偏移（默认 64） */
    uint32_t color_size;          /**< offset 28: 主图字节数（color_w * color_h * 2） */
    uint32_t depth_offset;        /**< offset 32: 深度图字节偏移 */
    uint32_t depth_size;          /**< offset 36: 深度图字节数（depth_w * depth_h） */
    uint32_t cloud_offset;        /**< offset 40: 云雾 Alpha 遮罩字节偏移 */
    uint32_t cloud_size;          /**< offset 44: 云雾 Alpha 字节数（cloud_w * cloud_h） */
    uint32_t crc32;               /**< offset 48: 全数据区 IEEE 802.3 CRC32（0 表示跳过校验） */
    uint32_t cloud_color_offset;  /**< offset 52: v2 新增云海 RGB565 大端色图偏移（v1 为 0） */
    uint32_t cloud_color_size;    /**< offset 56: v2 新增云海色图字节数（cloud_w * cloud_h * 2；v1 为 0） */
    uint8_t  reserved[4];         /**< offset 60: 预留对齐字节，恒为 0 */
} evst_asset_header_t;

_Static_assert(sizeof(evst_asset_header_t) == 64, "EVST v1/v2 asset header must be exactly 64 bytes");

/**
 * @brief 加载珠峰视觉资产至 PSRAM（优先 Flash 分区，支持 v4 及兼容 v1/v2/v3，异常自动降级 V4 程序化兜底）
 *
 * @param[out] out 接收资产指针与元数据的结构体，不可为 NULL。
 * @return ESP_OK 成功（通过 out->from_flash 与 out->format_version 识别来源与协议版本）；
 *         ESP_ERR_INVALID_ARG / ESP_ERR_NO_MEM 参数错误或内存不足。
 */
esp_err_t svc_assets_load(everest_assets_t *out);

/**
 * @brief 释放 svc_assets_load() 分配的全部 PSRAM 缓冲区并清零结构体
 *
 * @param[in,out] assets 资产结构体指针（传 NULL 时安全忽略）。
 */
void svc_assets_free(everest_assets_t *assets);

#ifdef __cplusplus
}
#endif
