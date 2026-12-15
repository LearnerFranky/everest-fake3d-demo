/**
 * @file svc_assets.c
 * @brief 珠峰多平面/2.5D 视觉资产加载与程序化兜底生成服务实现（支持 EVST v3 + 兼容 v1/v2）
 *
 * 【所属分层】Service（领域服务层 — components/svc_assets）
 * 【核心职责】
 *   1. 从 Flash "assets" 数据分区（subtype 0x40 @ 0x410000）解析 64B EVST 头，自动分发至
 *      EVST v3（5 段多平面连续数据：远景主峰 + 近景峡谷 RGB565/Alpha8 + 无缝流云 RGB565/Alpha8）
 *      或向后兼容的 EVST v1/v2，执行防溢出边界检验与全数据区 IEEE 802.3 CRC32 校验并整块驻留 PSRAM；
 *   2. 若 Flash 尚未烧录有效资产或 CRC32 校验失败，自动在 PSRAM 中合成一套同规格的 V3 多平面
 *      程序化珠峰场景（720x720 远景主峰 + 460x280 V 型近景峡谷 + 512x220 横向无缝流云），
 *      确保设备任何状态下均能亮屏展示完整 3D 暗黑镜头深筒效果。
 * 【工程细节】
 *   - 64B 头部先读入原始字节缓冲再 memcpy 至对应版本结构体，杜绝 strict-aliasing 未定义行为；
 *   - Flash 读取采用 64KB 分块循环，避免单次长时间占用 SPI Flash 总线；
 *   - 链式调用 esp_rom_crc32_le 按打包顺序逐段覆盖全数据区，与 Python zlib.crc32 比特级一致；
 *   - 程序化兜底生成的 1D 山脊轮廓缓存放在堆上而非栈上，避免大栈帧冲击主任务栈。
 * 【线程模型】
 *   svc_assets_load() 在开机初始化阶段单线程调用；产出的只读缓冲随后由双核渲染无锁共享。
 */

#include "svc_assets.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_partition.h"
#include "esp_rom_crc.h"

static const char *TAG = "svc_assets";

/* ============================================================================
 * 分区与 V3 多平面程序化兜底规格常量
 * ============================================================================ */
#define ASSETS_PARTITION_LABEL      "assets"
#define ASSETS_PARTITION_SUBTYPE    ((esp_partition_subtype_t)0x40)
#define ASSETS_FLASH_READ_CHUNK     (64 * 1024)

/* V3 程序化兜底尺寸与 EVST v3 协议 100% 同构，渲染器无需任何降级分支 */
#define FALLBACK_V3_PEAK_W          720
#define FALLBACK_V3_PEAK_H          720
#define FALLBACK_V3_FG_W            460
#define FALLBACK_V3_FG_H            280
#define FALLBACK_V3_CLOUD_W         512
#define FALLBACK_V3_CLOUD_H         220
#define FALLBACK_V3_PEAK_X          358
#define FALLBACK_V3_PEAK_Y          243
#define FALLBACK_V3_FG_Y_OFFSET     180
#define FALLBACK_V3_CLOUD_Y_OFFSET  136
#define FALLBACK_V3_PEAK_SKY_ROW    236

#define TWO_PI_F                    6.2831853f

/* ============================================================================
 * 基础工具函数
 * ============================================================================ */
static inline uint8_t clamp_u8(int v)
{
    if (v < 0) {
        return 0;
    }
    if (v > 255) {
        return 255;
    }
    return (uint8_t)v;
}

/* 生成大端 RGB565（高字节在前），与 ST77916 QSPI DMA 字节序一致实现渲染零交换透传 */
static inline uint16_t rgb888_to_rgb565_be(uint8_t r, uint8_t g, uint8_t b)
{
    const uint16_t rgb565 = (uint16_t)((((uint16_t)r & 0xF8U) << 8) |
                                       (((uint16_t)g & 0xFCU) << 3) |
                                       ((uint16_t)b >> 3));
    return __builtin_bswap16(rgb565);
}

static void *alloc_psram_preferred(size_t size)
{
    void *ptr = heap_caps_malloc(size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (ptr == NULL) {
        ptr = heap_caps_malloc(size, MALLOC_CAP_8BIT);
    }
    return ptr;
}

static esp_err_t read_partition_chunked(const esp_partition_t *part,
                                        uint32_t offset,
                                        void *dst,
                                        uint32_t size)
{
    uint8_t *out = (uint8_t *)dst;
    uint32_t remaining = size;
    uint32_t cur_off = offset;

    while (remaining > 0) {
        uint32_t chunk = (remaining > ASSETS_FLASH_READ_CHUNK) ? ASSETS_FLASH_READ_CHUNK : remaining;
        esp_err_t err = esp_partition_read(part, cur_off, out, chunk);
        if (err != ESP_OK) {
            return err;
        }
        out += chunk;
        cur_off += chunk;
        remaining -= chunk;
    }
    return ESP_OK;
}

/* ============================================================================
 * Flash 分区 EVST v3（5 段多平面）加载与完整性校验
 * ============================================================================ */
static bool header_v3_is_valid(const evst_asset_v3_header_t *hdr, uint32_t part_size)
{
    if (hdr->magic != EVST_ASSET_MAGIC || hdr->version != EVST_ASSET_VERSION_V3) {
        return false;
    }
    if (hdr->peak_w == 0 || hdr->peak_w > 1024 || hdr->peak_h == 0 || hdr->peak_h > 1024) {
        return false;
    }
    if (hdr->fg_w == 0 || hdr->fg_w > 720 || hdr->fg_h == 0 || hdr->fg_h > 720) {
        return false;
    }
    if (hdr->cloud_w == 0 || hdr->cloud_w > 1024 || hdr->cloud_h == 0 || hdr->cloud_h > 512) {
        return false;
    }
    if (hdr->peak_x >= hdr->peak_w || hdr->peak_y >= hdr->peak_h || hdr->peak_sky_row > hdr->peak_h) {
        return false;
    }

    const uint32_t peak_bytes        = (uint32_t)hdr->peak_w  * (uint32_t)hdr->peak_h  * 2U;
    const uint32_t fg_color_bytes    = (uint32_t)hdr->fg_w    * (uint32_t)hdr->fg_h    * 2U;
    const uint32_t fg_alpha_bytes    = (uint32_t)hdr->fg_w    * (uint32_t)hdr->fg_h;
    const uint32_t cloud_color_bytes = (uint32_t)hdr->cloud_w * (uint32_t)hdr->cloud_h * 2U;
    const uint32_t cloud_alpha_bytes = (uint32_t)hdr->cloud_w * (uint32_t)hdr->cloud_h;
    const uint32_t exp_data_size     = peak_bytes + fg_color_bytes + fg_alpha_bytes
                                     + cloud_color_bytes + cloud_alpha_bytes;

    if (hdr->data_size != exp_data_size) {
        return false;
    }
    /* 减法判界防止损坏头部回绕越过分区大小 */
    if (sizeof(evst_asset_v3_header_t) > part_size ||
        hdr->data_size > part_size - (uint32_t)sizeof(evst_asset_v3_header_t)) {
        return false;
    }
    return true;
}

static esp_err_t load_v3_from_flash(const esp_partition_t *part,
                                    const evst_asset_v3_header_t *hdr,
                                    everest_assets_t *out)
{
    if (!header_v3_is_valid(hdr, part->size)) {
        ESP_LOGW(TAG, "Invalid EVST v3 header in '%s' partition (peak=%ux%u, fg=%ux%u, cloud=%ux%u, data_size=%lu)",
                 ASSETS_PARTITION_LABEL, hdr->peak_w, hdr->peak_h,
                 hdr->fg_w, hdr->fg_h, hdr->cloud_w, hdr->cloud_h, (unsigned long)hdr->data_size);
        return ESP_ERR_INVALID_STATE;
    }

    const uint32_t peak_bytes        = (uint32_t)hdr->peak_w  * (uint32_t)hdr->peak_h  * 2U;
    const uint32_t fg_color_bytes    = (uint32_t)hdr->fg_w    * (uint32_t)hdr->fg_h    * 2U;
    const uint32_t fg_alpha_bytes    = (uint32_t)hdr->fg_w    * (uint32_t)hdr->fg_h;
    const uint32_t cloud_color_bytes = (uint32_t)hdr->cloud_w * (uint32_t)hdr->cloud_h * 2U;
    const uint32_t cloud_alpha_bytes = (uint32_t)hdr->cloud_w * (uint32_t)hdr->cloud_h;

    uint16_t *peak_buf        = (uint16_t *)alloc_psram_preferred(peak_bytes);
    uint16_t *fg_color_buf    = (uint16_t *)alloc_psram_preferred(fg_color_bytes);
    uint8_t  *fg_alpha_buf    = (uint8_t *)alloc_psram_preferred(fg_alpha_bytes);
    uint16_t *cloud_color_buf = (uint16_t *)alloc_psram_preferred(cloud_color_bytes);
    uint8_t  *cloud_alpha_buf = (uint8_t *)alloc_psram_preferred(cloud_alpha_bytes);

    if (!peak_buf || !fg_color_buf || !fg_alpha_buf || !cloud_color_buf || !cloud_alpha_buf) {
        ESP_LOGE(TAG, "PSRAM alloc failed for EVST v3 assets (total %lu bytes)", (unsigned long)hdr->data_size);
        free(peak_buf);
        free(fg_color_buf);
        free(fg_alpha_buf);
        free(cloud_color_buf);
        free(cloud_alpha_buf);
        return ESP_ERR_NO_MEM;
    }

    /* 严格按协议规定的 5 段连续偏移分块读入：peak -> fg_rgb565 -> fg_alpha -> cloud_rgb565 -> cloud_alpha */
    uint32_t off = (uint32_t)sizeof(evst_asset_v3_header_t);
    esp_err_t err = read_partition_chunked(part, off, peak_buf, peak_bytes);
    if (err == ESP_OK) {
        off += peak_bytes;
        err = read_partition_chunked(part, off, fg_color_buf, fg_color_bytes);
    }
    if (err == ESP_OK) {
        off += fg_color_bytes;
        err = read_partition_chunked(part, off, fg_alpha_buf, fg_alpha_bytes);
    }
    if (err == ESP_OK) {
        off += fg_alpha_bytes;
        err = read_partition_chunked(part, off, cloud_color_buf, cloud_color_bytes);
    }
    if (err == ESP_OK) {
        off += cloud_color_bytes;
        err = read_partition_chunked(part, off, cloud_alpha_buf, cloud_alpha_bytes);
    }

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed reading EVST v3 payload from Flash: %s", esp_err_to_name(err));
        free(peak_buf);
        free(fg_color_buf);
        free(fg_alpha_buf);
        free(cloud_color_buf);
        free(cloud_alpha_buf);
        return ESP_FAIL;
    }

    /* esp_rom_crc32_le 内部自带首尾取反，按 5 段打包顺序链式计算与 Python zlib.crc32 比特级一致 */
    if (hdr->crc32 != 0) {
        uint32_t calc = esp_rom_crc32_le(0, (const uint8_t *)peak_buf, peak_bytes);
        calc = esp_rom_crc32_le(calc, (const uint8_t *)fg_color_buf, fg_color_bytes);
        calc = esp_rom_crc32_le(calc, fg_alpha_buf, fg_alpha_bytes);
        calc = esp_rom_crc32_le(calc, (const uint8_t *)cloud_color_buf, cloud_color_bytes);
        calc = esp_rom_crc32_le(calc, cloud_alpha_buf, cloud_alpha_bytes);
        if (calc != hdr->crc32) {
            ESP_LOGW(TAG, "EVST v3 CRC32 mismatch (header=0x%08lX, calc=0x%08lX); falling back to procedural assets",
                     (unsigned long)hdr->crc32, (unsigned long)calc);
            free(peak_buf);
            free(fg_color_buf);
            free(fg_alpha_buf);
            free(cloud_color_buf);
            free(cloud_alpha_buf);
            return ESP_ERR_INVALID_CRC;
        }
    }

    out->color_rgb565   = peak_buf;
    out->color_w        = hdr->peak_w;
    out->color_h        = hdr->peak_h;
    out->depth_map      = NULL;
    out->depth_w        = 0;
    out->depth_h        = 0;
    out->cloud_alpha    = cloud_alpha_buf;
    out->cloud_rgb565   = cloud_color_buf;
    out->cloud_w        = hdr->cloud_w;
    out->cloud_h        = hdr->cloud_h;
    out->peak_x         = hdr->peak_x;
    out->peak_y         = hdr->peak_y;
    out->from_flash     = true;
    out->fg_rgb565      = fg_color_buf;
    out->fg_alpha       = fg_alpha_buf;
    out->fg_w           = hdr->fg_w;
    out->fg_h           = hdr->fg_h;
    out->fg_y_offset    = hdr->fg_y_offset;
    out->cloud_y_offset = hdr->cloud_y_offset;
    out->peak_sky_row   = hdr->peak_sky_row;
    out->format_version = EVST_ASSET_VERSION_V3;

    ESP_LOGI(TAG, "Loaded EVST v3 multi-plane assets from Flash -> PSRAM: "
                  "peak=%ux%u@(x=%u,y=%u,sky=%u), fg=%ux%u(y_off=%d), "
                  "cloud=%ux%u(y_off=%d), size=%luB, crc32=0x%08lX",
             out->color_w, out->color_h, out->peak_x, out->peak_y, out->peak_sky_row,
             out->fg_w, out->fg_h, (int)out->fg_y_offset,
             out->cloud_w, out->cloud_h, (int)out->cloud_y_offset,
             (unsigned long)hdr->data_size, (unsigned long)hdr->crc32);
    return ESP_OK;
}

/* ============================================================================
 * Flash 分区 EVST v1 / v2 向后兼容加载与完整性校验
 * ============================================================================ */
static bool header_v1v2_is_valid(const evst_asset_header_t *hdr, uint32_t part_size)
{
    if (hdr->magic != EVST_ASSET_MAGIC) {
        return false;
    }
    if (hdr->version != EVST_ASSET_VERSION_V1 && hdr->version != EVST_ASSET_VERSION_V2) {
        return false;
    }
    if (hdr->color_w == 0 || hdr->color_w > 1024 || hdr->color_h == 0 || hdr->color_h > 1024) {
        return false;
    }
    if (hdr->depth_w == 0 || hdr->depth_w > 1024 || hdr->depth_h == 0 || hdr->depth_h > 1024) {
        return false;
    }
    if (hdr->cloud_w == 0 || hdr->cloud_w > 512 || hdr->cloud_h == 0 || hdr->cloud_h > 512) {
        return false;
    }
    if (hdr->peak_x >= hdr->color_w || hdr->peak_y >= hdr->color_h) {
        return false;
    }

    const uint32_t exp_color = (uint32_t)hdr->color_w * (uint32_t)hdr->color_h * 2U;
    const uint32_t exp_depth = (uint32_t)hdr->depth_w * (uint32_t)hdr->depth_h;
    const uint32_t exp_cloud = (uint32_t)hdr->cloud_w * (uint32_t)hdr->cloud_h;

    if (hdr->color_size != exp_color || hdr->depth_size != exp_depth || hdr->cloud_size != exp_cloud) {
        return false;
    }
    if (hdr->color_offset < sizeof(evst_asset_header_t) ||
        hdr->depth_offset < sizeof(evst_asset_header_t) ||
        hdr->cloud_offset < sizeof(evst_asset_header_t)) {
        return false;
    }
    if (hdr->color_offset > part_size || hdr->color_size > part_size - hdr->color_offset ||
        hdr->depth_offset > part_size || hdr->depth_size > part_size - hdr->depth_offset ||
        hdr->cloud_offset > part_size || hdr->cloud_size > part_size - hdr->cloud_offset) {
        return false;
    }

    if (hdr->version == EVST_ASSET_VERSION_V2) {
        const uint32_t exp_cloud_color = (uint32_t)hdr->cloud_w * (uint32_t)hdr->cloud_h * 2U;
        if (hdr->cloud_color_size != exp_cloud_color ||
            hdr->cloud_color_offset < sizeof(evst_asset_header_t) ||
            hdr->cloud_color_offset > part_size ||
            hdr->cloud_color_size > part_size - hdr->cloud_color_offset) {
            return false;
        }
    }
    return true;
}

static esp_err_t load_v1v2_from_flash(const esp_partition_t *part,
                                      const evst_asset_header_t *hdr,
                                      everest_assets_t *out)
{
    if (!header_v1v2_is_valid(hdr, part->size)) {
        ESP_LOGW(TAG, "Invalid EVST v%lu header in '%s' partition",
                 (unsigned long)hdr->version, ASSETS_PARTITION_LABEL);
        return ESP_ERR_INVALID_STATE;
    }

    const bool is_v2 = (hdr->version == EVST_ASSET_VERSION_V2);

    uint16_t *color_buf       = (uint16_t *)alloc_psram_preferred(hdr->color_size);
    uint8_t  *depth_buf       = (uint8_t *)alloc_psram_preferred(hdr->depth_size);
    uint8_t  *cloud_buf       = (uint8_t *)alloc_psram_preferred(hdr->cloud_size);
    uint16_t *cloud_color_buf = is_v2 ? (uint16_t *)alloc_psram_preferred(hdr->cloud_color_size) : NULL;

    if (!color_buf || !depth_buf || !cloud_buf || (is_v2 && !cloud_color_buf)) {
        ESP_LOGE(TAG, "PSRAM alloc failed for EVST v%lu assets", (unsigned long)hdr->version);
        free(color_buf);
        free(depth_buf);
        free(cloud_buf);
        free(cloud_color_buf);
        return ESP_ERR_NO_MEM;
    }

    if (read_partition_chunked(part, hdr->color_offset, color_buf, hdr->color_size) != ESP_OK ||
        read_partition_chunked(part, hdr->depth_offset, depth_buf, hdr->depth_size) != ESP_OK ||
        read_partition_chunked(part, hdr->cloud_offset, cloud_buf, hdr->cloud_size) != ESP_OK ||
        (is_v2 && read_partition_chunked(part, hdr->cloud_color_offset, cloud_color_buf, hdr->cloud_color_size) != ESP_OK)) {
        ESP_LOGE(TAG, "Failed reading EVST v%lu payload from Flash", (unsigned long)hdr->version);
        free(color_buf);
        free(depth_buf);
        free(cloud_buf);
        free(cloud_color_buf);
        return ESP_FAIL;
    }

    if (hdr->crc32 != 0) {
        uint32_t calc = esp_rom_crc32_le(0, (const uint8_t *)color_buf, hdr->color_size);
        calc = esp_rom_crc32_le(calc, depth_buf, hdr->depth_size);
        calc = esp_rom_crc32_le(calc, cloud_buf, hdr->cloud_size);
        if (is_v2) {
            calc = esp_rom_crc32_le(calc, (const uint8_t *)cloud_color_buf, hdr->cloud_color_size);
        }
        if (calc != hdr->crc32) {
            ESP_LOGW(TAG, "EVST v%lu CRC32 mismatch (header=0x%08lX, calc=0x%08lX); falling back to procedural assets",
                     (unsigned long)hdr->version, (unsigned long)hdr->crc32, (unsigned long)calc);
            free(color_buf);
            free(depth_buf);
            free(cloud_buf);
            free(cloud_color_buf);
            return ESP_ERR_INVALID_CRC;
        }
    }

    out->color_rgb565   = color_buf;
    out->color_w        = hdr->color_w;
    out->color_h        = hdr->color_h;
    out->depth_map      = depth_buf;
    out->depth_w        = hdr->depth_w;
    out->depth_h        = hdr->depth_h;
    out->cloud_alpha    = cloud_buf;
    out->cloud_rgb565   = cloud_color_buf;
    out->cloud_w        = hdr->cloud_w;
    out->cloud_h        = hdr->cloud_h;
    out->peak_x         = hdr->peak_x;
    out->peak_y         = hdr->peak_y;
    out->from_flash     = true;
    out->format_version = (uint8_t)hdr->version;

    ESP_LOGI(TAG, "Loaded legacy EVST v%lu assets from Flash -> PSRAM: color=%ux%u, depth=%ux%u, "
                  "cloud=%ux%u (rgb565=%s), peak=(%u,%u), crc32=0x%08lX",
             (unsigned long)hdr->version,
             out->color_w, out->color_h, out->depth_w, out->depth_h,
             out->cloud_w, out->cloud_h, (out->cloud_rgb565 != NULL) ? "ON" : "NONE",
             out->peak_x, out->peak_y, (unsigned long)hdr->crc32);
    return ESP_OK;
}

static esp_err_t load_from_flash_partition(everest_assets_t *out)
{
    const esp_partition_t *part = esp_partition_find_first(
        ESP_PARTITION_TYPE_DATA, ASSETS_PARTITION_SUBTYPE, ASSETS_PARTITION_LABEL);
    if (part == NULL) {
        part = esp_partition_find_first(
            ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, ASSETS_PARTITION_LABEL);
    }
    if (part == NULL) {
        ESP_LOGW(TAG, "Flash partition '%s' not found", ASSETS_PARTITION_LABEL);
        return ESP_ERR_NOT_FOUND;
    }

    uint8_t raw_hdr[64];
    esp_err_t err = esp_partition_read(part, 0, raw_hdr, sizeof(raw_hdr));
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Failed reading EVST header from Flash: %s", esp_err_to_name(err));
        return err;
    }

    uint32_t magic = 0;
    uint32_t version = 0;
    memcpy(&magic, raw_hdr + 0, sizeof(magic));
    memcpy(&version, raw_hdr + 4, sizeof(version));

    if (magic != EVST_ASSET_MAGIC) {
        ESP_LOGW(TAG, "No valid EVST asset in '%s' partition (magic=0x%08lX, ver=%lu)",
                 ASSETS_PARTITION_LABEL, (unsigned long)magic, (unsigned long)version);
        return ESP_ERR_INVALID_STATE;
    }

    if (version == EVST_ASSET_VERSION_V3) {
        evst_asset_v3_header_t hdr_v3;
        memcpy(&hdr_v3, raw_hdr, sizeof(hdr_v3));
        return load_v3_from_flash(part, &hdr_v3, out);
    }

    if (version == EVST_ASSET_VERSION_V1 || version == EVST_ASSET_VERSION_V2) {
        evst_asset_header_t hdr_legacy;
        memcpy(&hdr_legacy, raw_hdr, sizeof(hdr_legacy));
        return load_v1v2_from_flash(part, &hdr_legacy, out);
    }

    ESP_LOGW(TAG, "Unsupported EVST version=%lu in '%s' partition",
             (unsigned long)version, ASSETS_PARTITION_LABEL);
    return ESP_ERR_NOT_SUPPORTED;
}

/* ============================================================================
 * V3 多平面程序化兜底资产生成器
 * 当 Flash 分区尚未烧录或 CRC 损坏时在 PSRAM 合成 5 段同构多平面资产，保证零崩溃亮屏
 * ============================================================================ */
static float fallback_everest_y(float nx)
{
    const float dx = nx - 0.50f;
    const float adx = fabsf(dx);
    const float slope = (dx < 0.0f) ? (0.88f * adx) : (0.96f * adx);
    const float shoulder = -0.045f * expf(-((nx - 0.34f) * (nx - 0.34f)) / 0.008f)
                           - 0.035f * expf(-((nx - 0.67f) * (nx - 0.67f)) / 0.009f);
    const float crag = 0.012f * sinf(nx * 37.0f + 0.4f) + 0.006f * cosf(nx * 79.0f);
    return ((float)FALLBACK_V3_PEAK_Y / (float)FALLBACK_V3_PEAK_H) + slope + shoulder
         + crag * (0.25f + adx * 1.4f);
}

static float fallback_canyon_y(float nx)
{
    /* 近景 V 型冰川峡谷：左右高耸、中央低凹形成透视画框露出远景主峰与山腰流云 */
    const float dx = nx - 0.50f;
    const float v_notch = 0.86f - 0.72f * (dx * dx * 4.0f);
    const float crag = 0.045f * sinf(nx * 27.0f + 0.7f) + 0.022f * cosf(nx * 61.0f);
    return v_notch + crag;
}

static esp_err_t generate_procedural_fallback_v3(everest_assets_t *out)
{
    const size_t peak_bytes        = (size_t)FALLBACK_V3_PEAK_W  * FALLBACK_V3_PEAK_H  * sizeof(uint16_t);
    const size_t fg_color_bytes    = (size_t)FALLBACK_V3_FG_W    * FALLBACK_V3_FG_H    * sizeof(uint16_t);
    const size_t fg_alpha_bytes    = (size_t)FALLBACK_V3_FG_W    * FALLBACK_V3_FG_H;
    const size_t cloud_color_bytes = (size_t)FALLBACK_V3_CLOUD_W * FALLBACK_V3_CLOUD_H * sizeof(uint16_t);
    const size_t cloud_alpha_bytes = (size_t)FALLBACK_V3_CLOUD_W * FALLBACK_V3_CLOUD_H;

    uint16_t *peak_buf        = (uint16_t *)alloc_psram_preferred(peak_bytes);
    uint16_t *fg_color_buf    = (uint16_t *)alloc_psram_preferred(fg_color_bytes);
    uint8_t  *fg_alpha_buf    = (uint8_t *)alloc_psram_preferred(fg_alpha_bytes);
    uint16_t *cloud_color_buf = (uint16_t *)alloc_psram_preferred(cloud_color_bytes);
    uint8_t  *cloud_alpha_buf = (uint8_t *)alloc_psram_preferred(cloud_alpha_bytes);
    float    *ridge_buf       = (float *)alloc_psram_preferred(
        ((size_t)FALLBACK_V3_PEAK_W + (size_t)FALLBACK_V3_FG_W) * sizeof(float));

    if (!peak_buf || !fg_color_buf || !fg_alpha_buf || !cloud_color_buf || !cloud_alpha_buf || !ridge_buf) {
        free(peak_buf);
        free(fg_color_buf);
        free(fg_alpha_buf);
        free(cloud_color_buf);
        free(cloud_alpha_buf);
        free(ridge_buf);
        return ESP_ERR_NO_MEM;
    }

    float *peak_profile = ridge_buf;
    float *fg_profile   = ridge_buf + FALLBACK_V3_PEAK_W;
    for (int x = 0; x < FALLBACK_V3_PEAK_W; x++) {
        const float nx = (float)x / (float)(FALLBACK_V3_PEAK_W - 1);
        peak_profile[x] = fallback_everest_y(nx) * (float)FALLBACK_V3_PEAK_H;
    }
    for (int x = 0; x < FALLBACK_V3_FG_W; x++) {
        const float nx = (float)x / (float)(FALLBACK_V3_FG_W - 1);
        fg_profile[x] = fallback_canyon_y(nx) * (float)FALLBACK_V3_FG_H;
    }

    /* 1. 远景 720x720 纯净深海蓝天 + 雕塑感日照金山主峰 */
    for (int y = 0; y < FALLBACK_V3_PEAK_H; y++) {
        const float ny = (float)y / (float)(FALLBACK_V3_PEAK_H - 1);
        const float sky_t = (ny < 0.65f) ? (ny / 0.65f) : 1.0f;
        const int sky_r = (int)(8.0f  + 22.0f * sky_t * sky_t);
        const int sky_g = (int)(18.0f + 42.0f * sky_t);
        const int sky_b = (int)(48.0f + 64.0f * sky_t);
        uint16_t *row = peak_buf + (size_t)y * FALLBACK_V3_PEAK_W;

        for (int x = 0; x < FALLBACK_V3_PEAK_W; x++) {
            int r = sky_r;
            int g = sky_g;
            int b = sky_b;
            if ((float)y >= peak_profile[x]) {
                const float spine = (float)FALLBACK_V3_PEAK_X
                                  + 16.0f * sinf(((float)y - (float)FALLBACK_V3_PEAK_Y) * 0.032f);
                float lit = 0.52f - ((float)x - spine) / 96.0f;
                if (lit < 0.0f) {
                    lit = 0.0f;
                } else if (lit > 1.0f) {
                    lit = 1.0f;
                }
                const float alt = 1.0f - (((float)y - (float)FALLBACK_V3_PEAK_Y) / 380.0f);
                const float snow = (alt > 0.30f) ? ((alt - 0.30f) / 0.70f) : 0.0f;
                const int striation = (int)(12.0f * sinf((float)x * 0.09f + (float)y * 0.07f));
                const float sr = 38.0f  + 78.0f * snow;
                const float sg = 58.0f  + 92.0f * snow;
                const float sb = 96.0f  + 104.0f * snow;
                const float lr = 224.0f + 31.0f * snow;
                const float lg = 148.0f + 72.0f * snow;
                const float lb = 84.0f  + 76.0f * snow;
                r = (int)(sr + (lr - sr) * lit) + striation;
                g = (int)(sg + (lg - sg) * lit) + striation / 2;
                b = (int)(sb + (lb - sb) * lit) + striation / 2;
            }
            row[x] = rgb888_to_rgb565_be(clamp_u8(r), clamp_u8(g), clamp_u8(b));
        }
    }

    /* 2. 近景 460x280 V 型昆布冰川峡谷（带暖金脊线反光与 3px 抗锯齿 Alpha8） */
    for (int y = 0; y < FALLBACK_V3_FG_H; y++) {
        uint16_t *crow = fg_color_buf + (size_t)y * FALLBACK_V3_FG_W;
        uint8_t  *arow = fg_alpha_buf + (size_t)y * FALLBACK_V3_FG_W;
        for (int x = 0; x < FALLBACK_V3_FG_W; x++) {
            const float dy = (float)y - fg_profile[x];
            if (dy < -1.5f) {
                crow[x] = 0;
                arow[x] = 0;
            } else {
                const uint8_t alpha = (dy >= 1.5f) ? 255U : clamp_u8((int)((dy + 1.5f) * (255.0f / 3.0f)));
                const float depth_fade = 1.0f - ((float)y / (float)FALLBACK_V3_FG_H) * 0.55f;
                const float rim = (dy < 16.0f) ? (1.0f - (dy > 0.0f ? dy : 0.0f) / 16.0f) : 0.0f;
                const int tex = ((x * 7 ^ y * 13) & 15) - 8;
                const int r = (int)((42.0f * depth_fade + 72.0f * rim)) + tex / 2;
                const int g = (int)((48.0f * depth_fade + 52.0f * rim)) + tex / 2;
                const int b = (int)((64.0f * depth_fade + 32.0f * rim)) + tex / 2;
                crow[x] = rgb888_to_rgb565_be(clamp_u8(r), clamp_u8(g), clamp_u8(b));
                arow[x] = alpha;
            }
        }
    }

    /* 3. 中景 512x220 横向严格周期无缝循环的暖白/淡粉立体流云 */
    for (int y = 0; y < FALLBACK_V3_CLOUD_H; y++) {
        const float ny = (float)y / (float)(FALLBACK_V3_CLOUD_H - 1);
        const float v = ny * TWO_PI_F;
        /* 上下边界自然平滑羽化，杜绝水平带状硬切线 */
        const float env_top = (ny < 0.25f) ? (ny / 0.25f) : 1.0f;
        const float env_bot = (ny > 0.80f) ? ((1.0f - ny) / 0.20f) : 1.0f;
        const float v_env = env_top * env_bot;

        uint16_t *ccrow = cloud_color_buf + (size_t)y * FALLBACK_V3_CLOUD_W;
        uint8_t  *carow = cloud_alpha_buf + (size_t)y * FALLBACK_V3_CLOUD_W;
        for (int x = 0; x < FALLBACK_V3_CLOUD_W; x++) {
            const float u = ((float)x / (float)FALLBACK_V3_CLOUD_W) * TWO_PI_F;
            const float n = 0.48f * sinf(u * 2.0f + 0.5f * sinf(v))
                          + 0.30f * cosf(u * 3.0f - v * 1.5f)
                          + 0.18f * sinf(u * 5.0f + v * 2.5f)
                          + 0.12f * cosf(u * 8.0f - v * 3.0f);
            const uint8_t alpha = clamp_u8((int)((n + 0.20f) * 185.0f * v_env));
            carow[x] = alpha;

            float lit = (1.0f - ny) * 0.65f + ((float)alpha / 255.0f) * 0.35f;
            if (lit < 0.0f) {
                lit = 0.0f;
            } else if (lit > 1.0f) {
                lit = 1.0f;
            }
            const uint8_t cr = clamp_u8((int)(140.0f + 112.0f * lit));
            const uint8_t cg = clamp_u8((int)(152.0f + 86.0f  * lit));
            const uint8_t cb = clamp_u8((int)(184.0f + 56.0f  * lit));
            ccrow[x] = rgb888_to_rgb565_be(cr, cg, cb);
        }
    }

    free(ridge_buf);

    out->color_rgb565   = peak_buf;
    out->color_w        = FALLBACK_V3_PEAK_W;
    out->color_h        = FALLBACK_V3_PEAK_H;
    out->depth_map      = NULL;
    out->depth_w        = 0;
    out->depth_h        = 0;
    out->cloud_alpha    = cloud_alpha_buf;
    out->cloud_rgb565   = cloud_color_buf;
    out->cloud_w        = FALLBACK_V3_CLOUD_W;
    out->cloud_h        = FALLBACK_V3_CLOUD_H;
    out->peak_x         = FALLBACK_V3_PEAK_X;
    out->peak_y         = FALLBACK_V3_PEAK_Y;
    out->from_flash     = false;
    out->fg_rgb565      = fg_color_buf;
    out->fg_alpha       = fg_alpha_buf;
    out->fg_w           = FALLBACK_V3_FG_W;
    out->fg_h           = FALLBACK_V3_FG_H;
    out->fg_y_offset    = FALLBACK_V3_FG_Y_OFFSET;
    out->cloud_y_offset = FALLBACK_V3_CLOUD_Y_OFFSET;
    out->peak_sky_row   = FALLBACK_V3_PEAK_SKY_ROW;
    out->format_version = EVST_ASSET_VERSION_V3;

    ESP_LOGW(TAG, "Using procedural V3 multi-plane fallback assets in PSRAM "
                  "(peak=%ux%u, fg=%ux%u, cloud=%ux%u). Flash EVST v3 assets/everest_assets.bin to 0x410000.",
             out->color_w, out->color_h, out->fg_w, out->fg_h, out->cloud_w, out->cloud_h);
    return ESP_OK;
}

/* ============================================================================
 * 对外 API 实现
 * ============================================================================ */
esp_err_t svc_assets_load(everest_assets_t *out)
{
    if (out == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    memset(out, 0, sizeof(*out));

    if (load_from_flash_partition(out) == ESP_OK) {
        return ESP_OK;
    }
    return generate_procedural_fallback_v3(out);
}

void svc_assets_free(everest_assets_t *assets)
{
    if (assets == NULL) {
        return;
    }
    free((void *)assets->color_rgb565);
    free((void *)assets->depth_map);
    free((void *)assets->cloud_alpha);
    free((void *)assets->cloud_rgb565);
    free((void *)assets->fg_rgb565);
    free((void *)assets->fg_alpha);
    memset(assets, 0, sizeof(*assets));
}
