#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "esp_err.h"
#include "esp_log.h"
#include "esp_partition.h"
#include "esp_rom_crc.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"

#include "everest_types.h"
#include "svc_assets.h"
#include "svc_weather.h"

static const char *TAG = "qemu_smoke";

#define EXPECTED_ASSETS_OFFSET 0x410000U
#define EXPECTED_ASSETS_SIZE   0x400000U
#define CRC_CHUNK_BYTES        16384U

static uint8_t s_crc_buf[CRC_CHUNK_BYTES];

static void fail_and_halt(const char *step, const char *detail)
{
    printf("[QEMU_SMOKE] FAIL: %s (%s)\n", step, detail);
    fflush(stdout);
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

static esp_err_t init_nvs_safe(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(TAG, "NVS requires erase/reinit");
        err = nvs_flash_erase();
        if (err == ESP_OK) {
            err = nvs_flash_init();
        }
    }
    return err;
}

static void check_nvs(void)
{
    esp_err_t err = init_nvs_safe();
    if (err != ESP_OK) {
        fail_and_halt("nvs_init", esp_err_to_name(err));
    }
    printf("[QEMU_SMOKE] PASS: nvs_init\n");
    fflush(stdout);
}

static const esp_partition_t *check_assets_partition(void)
{
    const esp_partition_t *part = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, 0x40, "assets");
    if (part == NULL) {
        fail_and_halt("partition_assets", "assets partition not found");
    }
    if (part->address != EXPECTED_ASSETS_OFFSET || part->size != EXPECTED_ASSETS_SIZE) {
        char msg[96];
        snprintf(msg, sizeof(msg), "unexpected addr=0x%lx size=0x%lx", (unsigned long)part->address,
                 (unsigned long)part->size);
        fail_and_halt("partition_assets", msg);
    }
    printf("[QEMU_SMOKE] PASS: partition_assets (addr=0x%lx, size=0x%lx)\n", (unsigned long)part->address,
           (unsigned long)part->size);
    fflush(stdout);
    return part;
}

static void check_assets_evst_crc32(const esp_partition_t *part)
{
    uint8_t   raw_hdr[64];
    esp_err_t err = esp_partition_read(part, 0, raw_hdr, sizeof(raw_hdr));
    if (err != ESP_OK) {
        fail_and_halt("assets_evst_crc32", esp_err_to_name(err));
    }

    evst_asset_v4_header_t hdr;
    memcpy(&hdr, raw_hdr, sizeof(hdr));

    if (hdr.magic != EVST_ASSET_MAGIC || hdr.version != EVST_ASSET_VERSION) {
        char msg[96];
        snprintf(msg, sizeof(msg), "bad magic=0x%08lx or version=%lu (expected %lu)", (unsigned long)hdr.magic,
                 (unsigned long)hdr.version, (unsigned long)EVST_ASSET_VERSION);
        fail_and_halt("assets_evst_crc32", msg);
    }
    if (hdr.peak_w == 0 || hdr.peak_w > 1024 || hdr.peak_h == 0 || hdr.peak_h > 1024) {
        fail_and_halt("assets_evst_crc32", "invalid peak image dimension");
    }
    if (hdr.fg_w == 0 || hdr.fg_w > 720 || hdr.fg_h == 0 || hdr.fg_h > 720) {
        fail_and_halt("assets_evst_crc32", "invalid fg image dimension");
    }
    if (hdr.cloud_w == 0 || hdr.cloud_w > 1024 || hdr.cloud_h == 0 || hdr.cloud_h > 512) {
        fail_and_halt("assets_evst_crc32", "invalid cloud image dimension");
    }
    if (hdr.peak_x >= hdr.peak_w || hdr.peak_y >= hdr.peak_h || hdr.peak_sky_row > hdr.peak_h) {
        fail_and_halt("assets_evst_crc32", "peak anchor out of bounds");
    }

    const uint32_t peak_bpp      = (hdr.version == EVST_ASSET_VERSION_V4) ? 3U : 2U;
    const uint32_t expected_size = (uint32_t)hdr.peak_w * (uint32_t)hdr.peak_h * peak_bpp +
                                   (uint32_t)hdr.fg_w * (uint32_t)hdr.fg_h * 3U +
                                   (uint32_t)hdr.cloud_w * (uint32_t)hdr.cloud_h * 3U;
    if (hdr.data_size != expected_size) {
        fail_and_halt("assets_evst_crc32", "data_size mismatch");
    }
    if (hdr.data_size > part->size - sizeof(evst_asset_v4_header_t)) {
        fail_and_halt("assets_evst_crc32", "payload exceeds partition size");
    }

    uint32_t crc       = 0;
    uint32_t off       = (uint32_t)sizeof(evst_asset_v4_header_t);
    uint32_t remaining = hdr.data_size;

    while (remaining > 0) {
        uint32_t chunk = (remaining > CRC_CHUNK_BYTES) ? CRC_CHUNK_BYTES : remaining;
        err            = esp_partition_read(part, off, s_crc_buf, chunk);
        if (err != ESP_OK) {
            fail_and_halt("assets_evst_crc32", esp_err_to_name(err));
        }
        crc = esp_rom_crc32_le(crc, s_crc_buf, chunk);
        off += chunk;
        remaining -= chunk;
    }

    if (hdr.crc32 == 0 || crc != hdr.crc32) {
        char msg[96];
        snprintf(msg, sizeof(msg), "hdr=0x%08lx calc=0x%08lx", (unsigned long)hdr.crc32, (unsigned long)crc);
        fail_and_halt("assets_evst_crc32", msg);
    }

    printf("[QEMU_SMOKE] PASS: assets_evst_v%lu_crc32 (size=%luB, crc32=0x%08lx)\n", (unsigned long)hdr.version,
           (unsigned long)hdr.data_size, (unsigned long)crc);
    fflush(stdout);
}

static void check_weather_offline_demo(void)
{
    esp_err_t err = svc_weather_start();
    if (err != ESP_OK) {
        fail_and_halt("svc_weather_offline_demo", esp_err_to_name(err));
    }

    everest_weather_t weather;
    memset(&weather, 0, sizeof(weather));
    svc_weather_get(&weather);

    if (weather.is_live) {
        fail_and_halt("svc_weather_offline_demo", "expected is_live=false");
    }
    if (strcmp(weather.updated_str, "DEMO") != 0) {
        fail_and_halt("svc_weather_offline_demo", "expected updated_str=DEMO");
    }
    if (!(weather.temp_c < 0.0f)) {
        fail_and_halt("svc_weather_offline_demo", "expected negative summit temp_c");
    }

    printf("[QEMU_SMOKE] PASS: svc_weather_offline_demo (temp=%.1fC, updated=%s)\n", weather.temp_c,
           weather.updated_str);
    fflush(stdout);
}

void app_main(void)
{
    printf("[QEMU_SMOKE] Starting ESP32-S3 smoke checks...\n");
    fflush(stdout);

    check_nvs();
    const esp_partition_t *assets_part = check_assets_partition();
    check_assets_evst_crc32(assets_part);
    check_weather_offline_demo();

    printf("[QEMU_SMOKE] ALL_TESTS_PASSED\n");
    fflush(stdout);

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
