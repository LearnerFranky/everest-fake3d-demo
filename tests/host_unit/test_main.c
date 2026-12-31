#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "everest_types.h"
#include "svc_assets.h"
#include "unity.h"

#ifndef EVEREST_ASSETS_BIN_DEFAULT
#define EVEREST_ASSETS_BIN_DEFAULT "../../assets/everest_assets.bin"
#endif

#ifndef EVEREST_PARTITIONS_CSV_DEFAULT
#define EVEREST_PARTITIONS_CSV_DEFAULT "../../partitions.csv"
#endif

static uint32_t ieee_crc32_update(uint32_t crc, const uint8_t *buf, size_t len)
{
    uint32_t c = crc ^ 0xFFFFFFFFUL;
    for (size_t i = 0; i < len; i++) {
        c ^= (uint32_t)buf[i];
        for (int b = 0; b < 8; b++) {
            uint32_t mask = (uint32_t)(-(int32_t)(c & 1U));
            c             = (c >> 1) ^ (0xEDB88320UL & mask);
        }
    }
    return c ^ 0xFFFFFFFFUL;
}

static inline uint16_t rgb888_to_rgb565_be(uint8_t r, uint8_t g, uint8_t b)
{
    const uint16_t rgb565 =
        (uint16_t)((((uint16_t)r & 0xF8U) << 8) | (((uint16_t)g & 0xFCU) << 3) | ((uint16_t)b >> 3));
    return (uint16_t)((rgb565 >> 8) | (rgb565 << 8));
}

static inline float clampf(float v, float lo, float hi)
{
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

static inline float apply_soft_deadzone(float v, float dz)
{
    if (v > dz) {
        return v - dz;
    }
    if (v < -dz) {
        return v + dz;
    }
    return 0.0f;
}

void setUp(void) {}

void tearDown(void) {}

static void test_evst_header_abi_and_offsets(void)
{
    TEST_ASSERT_EQUAL_UINT(64U, sizeof(evst_asset_v3_header_t));
    TEST_ASSERT_EQUAL_UINT(64U, sizeof(evst_asset_header_t));

    TEST_ASSERT_EQUAL_UINT(0U, offsetof(evst_asset_v3_header_t, magic));
    TEST_ASSERT_EQUAL_UINT(4U, offsetof(evst_asset_v3_header_t, version));
    TEST_ASSERT_EQUAL_UINT(8U, offsetof(evst_asset_v3_header_t, peak_w));
    TEST_ASSERT_EQUAL_UINT(10U, offsetof(evst_asset_v3_header_t, peak_h));
    TEST_ASSERT_EQUAL_UINT(12U, offsetof(evst_asset_v3_header_t, fg_w));
    TEST_ASSERT_EQUAL_UINT(14U, offsetof(evst_asset_v3_header_t, fg_h));
    TEST_ASSERT_EQUAL_UINT(16U, offsetof(evst_asset_v3_header_t, cloud_w));
    TEST_ASSERT_EQUAL_UINT(18U, offsetof(evst_asset_v3_header_t, cloud_h));
    TEST_ASSERT_EQUAL_UINT(20U, offsetof(evst_asset_v3_header_t, peak_x));
    TEST_ASSERT_EQUAL_UINT(22U, offsetof(evst_asset_v3_header_t, peak_y));
    TEST_ASSERT_EQUAL_UINT(32U, offsetof(evst_asset_v3_header_t, data_size));
    TEST_ASSERT_EQUAL_UINT(36U, offsetof(evst_asset_v3_header_t, crc32));

    TEST_ASSERT_EQUAL_HEX32(0x54535645UL, EVST_ASSET_MAGIC);
    TEST_ASSERT_EQUAL_UINT(3U, EVST_ASSET_VERSION_V3);

    TEST_ASSERT_EQUAL_UINT(64U, sizeof(evst_asset_v4_header_t));
    TEST_ASSERT_EQUAL_UINT(24U, offsetof(evst_asset_v4_header_t, fg_y_offset));
    TEST_ASSERT_EQUAL_UINT(26U, offsetof(evst_asset_v4_header_t, cloud_y_offset));
    TEST_ASSERT_EQUAL_UINT(28U, offsetof(evst_asset_v4_header_t, peak_sky_row));
    TEST_ASSERT_EQUAL_UINT(30U, offsetof(evst_asset_v4_header_t, flags));
    TEST_ASSERT_EQUAL_UINT(4U, EVST_ASSET_VERSION_V4);
    TEST_ASSERT_EQUAL_UINT(EVST_ASSET_VERSION_V4, EVST_ASSET_VERSION);
}

static void test_common_data_contracts(void)
{
    everest_weather_t weather;
    imu_pose_t        pose;
    memset(&weather, 0, sizeof(weather));
    memset(&pose, 0, sizeof(pose));

    TEST_ASSERT_GREATER_OR_EQUAL_UINT(20U, sizeof(weather.updated_str));
    TEST_ASSERT_FALSE(weather.is_live);
    TEST_ASSERT_FALSE(pose.valid);
    TEST_ASSERT_TRUE(sizeof(everest_weather_t) <= 64U);
}

static void test_real_assets_bin_header_and_crc32(void)
{
    const char *path = getenv("EVEREST_ASSETS_BIN");
    if (path == NULL || path[0] == '\0') {
        path = EVEREST_ASSETS_BIN_DEFAULT;
    }

    FILE *fp = fopen(path, "rb");
    TEST_ASSERT_NOT_NULL_MESSAGE(fp, "Failed to open assets/everest_assets.bin");

    uint8_t raw_hdr[64];
    TEST_ASSERT_EQUAL_UINT(64U, fread(raw_hdr, 1, sizeof(raw_hdr), fp));

    evst_asset_v4_header_t hdr;
    memcpy(&hdr, raw_hdr, sizeof(hdr));

    TEST_ASSERT_EQUAL_HEX32(EVST_ASSET_MAGIC, hdr.magic);
    TEST_ASSERT_EQUAL_UINT32(EVST_ASSET_VERSION, hdr.version);

    TEST_ASSERT_TRUE(hdr.peak_w > 0 && hdr.peak_w <= 1024);
    TEST_ASSERT_TRUE(hdr.peak_h > 0 && hdr.peak_h <= 1024);
    TEST_ASSERT_TRUE(hdr.fg_w > 0 && hdr.fg_w <= 720);
    TEST_ASSERT_TRUE(hdr.fg_h > 0 && hdr.fg_h <= 720);
    TEST_ASSERT_TRUE(hdr.cloud_w > 0 && hdr.cloud_w <= 1024);
    TEST_ASSERT_TRUE(hdr.cloud_h > 0 && hdr.cloud_h <= 512);
    TEST_ASSERT_TRUE(hdr.peak_x < hdr.peak_w);
    TEST_ASSERT_TRUE(hdr.peak_y < hdr.peak_h);
    TEST_ASSERT_TRUE(hdr.peak_sky_row <= hdr.peak_h);

    const uint32_t peak_bpp           = (hdr.version == EVST_ASSET_VERSION_V4) ? 3U : 2U;
    const uint32_t expected_data_size = (uint32_t)hdr.peak_w * (uint32_t)hdr.peak_h * peak_bpp +
                                        (uint32_t)hdr.fg_w * (uint32_t)hdr.fg_h * 3U +
                                        (uint32_t)hdr.cloud_w * (uint32_t)hdr.cloud_h * 3U;
    TEST_ASSERT_EQUAL_UINT32(expected_data_size, hdr.data_size);

    TEST_ASSERT_EQUAL_INT(0, fseek(fp, 0, SEEK_END));
    const long file_size = ftell(fp);
    TEST_ASSERT_EQUAL_INT64((long)(64UL + (unsigned long)hdr.data_size), file_size);

    TEST_ASSERT_EQUAL_INT(0, fseek(fp, 64, SEEK_SET));
    uint8_t  chunk[16384];
    uint32_t remaining = hdr.data_size;
    uint32_t crc       = 0;

    while (remaining > 0) {
        size_t to_read = (remaining > sizeof(chunk)) ? sizeof(chunk) : remaining;
        size_t got     = fread(chunk, 1, to_read, fp);
        TEST_ASSERT_EQUAL_UINT(to_read, got);
        crc = ieee_crc32_update(crc, chunk, got);
        remaining -= (uint32_t)got;
    }

    fclose(fp);
    TEST_ASSERT_NOT_EQUAL_UINT32(0U, hdr.crc32);
    TEST_ASSERT_EQUAL_HEX32(hdr.crc32, crc);
}

typedef struct {
    char     name[32];
    uint32_t offset;
    uint32_t size;
} part_entry_t;

static void trim_inplace(char *s)
{
    char *start = s;
    while (*start == ' ' || *start == '\t' || *start == '\r' || *start == '\n') {
        start++;
    }
    if (start != s) {
        memmove(s, start, strlen(start) + 1);
    }
    size_t n = strlen(s);
    while (n > 0 && (s[n - 1] == ' ' || s[n - 1] == '\t' || s[n - 1] == '\r' || s[n - 1] == '\n')) {
        s[--n] = '\0';
    }
}

static void test_partitions_csv_layout(void)
{
    const char *path = getenv("EVEREST_PARTITIONS_CSV");
    if (path == NULL || path[0] == '\0') {
        path = EVEREST_PARTITIONS_CSV_DEFAULT;
    }

    FILE *fp = fopen(path, "r");
    TEST_ASSERT_NOT_NULL_MESSAGE(fp, "Failed to open partitions.csv");

    part_entry_t parts[16];
    size_t       count = 0;
    char         line[256];

    while (fgets(line, sizeof(line), fp) != NULL) {
        trim_inplace(line);
        if (line[0] == '\0' || line[0] == '#') {
            continue;
        }
        char        *tok = strtok(line, ",");
        int          col = 0;
        part_entry_t entry;
        memset(&entry, 0, sizeof(entry));
        while (tok != NULL) {
            trim_inplace(tok);
            if (col == 0) {
                strncpy(entry.name, tok, sizeof(entry.name) - 1);
            } else if (col == 3) {
                entry.offset = (uint32_t)strtoul(tok, NULL, 0);
            } else if (col == 4) {
                entry.size = (uint32_t)strtoul(tok, NULL, 0);
            }
            tok = strtok(NULL, ",");
            col++;
        }
        TEST_ASSERT_TRUE(count < 16U);
        parts[count++] = entry;
    }
    fclose(fp);

    int            found_factory = 0;
    int            found_assets  = 0;
    const uint32_t flash_16m     = 16U * 1024U * 1024U;
    const uint32_t flash_32m     = 32U * 1024U * 1024U;

    for (size_t i = 0; i < count; i++) {
        TEST_ASSERT_TRUE(parts[i].size > 0U);
        TEST_ASSERT_TRUE(parts[i].offset < flash_16m);
        TEST_ASSERT_TRUE(parts[i].size <= flash_16m - parts[i].offset);
        TEST_ASSERT_TRUE(parts[i].offset + parts[i].size <= flash_32m);

        if (strcmp(parts[i].name, "factory") == 0) {
            found_factory = 1;
            TEST_ASSERT_EQUAL_HEX32(0x10000U, parts[i].offset);
            TEST_ASSERT_EQUAL_HEX32(0x400000U, parts[i].size);
        }
        if (strcmp(parts[i].name, "assets") == 0) {
            found_assets = 1;
            TEST_ASSERT_EQUAL_HEX32(0x410000U, parts[i].offset);
            TEST_ASSERT_EQUAL_HEX32(0x400000U, parts[i].size);
        }

        for (size_t j = i + 1; j < count; j++) {
            uint32_t a_end    = parts[i].offset + parts[i].size;
            uint32_t b_end    = parts[j].offset + parts[j].size;
            int      overlaps = (parts[i].offset < b_end) && (parts[j].offset < a_end);
            TEST_ASSERT_FALSE_MESSAGE(overlaps, "Partition table entries must not overlap");
        }
    }

    TEST_ASSERT_TRUE_MESSAGE(found_factory, "Missing 'factory' partition");
    TEST_ASSERT_TRUE_MESSAGE(found_assets, "Missing 'assets' partition");
}

static void test_rgb565_big_endian_conversion(void)
{
    /* Pure red: 0xF800 LE -> 0x00F8 BE */
    TEST_ASSERT_EQUAL_HEX16(0x00F8U, rgb888_to_rgb565_be(255, 0, 0));
    /* Pure green: 0x07E0 LE -> 0xE007 BE */
    TEST_ASSERT_EQUAL_HEX16(0xE007U, rgb888_to_rgb565_be(0, 255, 0));
    /* Pure blue: 0x001F LE -> 0x1F00 BE */
    TEST_ASSERT_EQUAL_HEX16(0x1F00U, rgb888_to_rgb565_be(0, 0, 255));
    /* Black & White */
    TEST_ASSERT_EQUAL_HEX16(0x0000U, rgb888_to_rgb565_be(0, 0, 0));
    TEST_ASSERT_EQUAL_HEX16(0xFFFFU, rgb888_to_rgb565_be(255, 255, 255));
}

static void test_pose_clamp_and_soft_deadzone(void)
{
    const float max_tilt = 30.0f;
    const float dz       = 0.06f;

    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 30.0f, clampf(45.0f, -max_tilt, max_tilt));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, -30.0f, clampf(-45.0f, -max_tilt, max_tilt));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 12.5f, clampf(12.5f, -max_tilt, max_tilt));

    /* Inside deadzone */
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, apply_soft_deadzone(0.0f, dz));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, apply_soft_deadzone(0.059f, dz));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, apply_soft_deadzone(-0.059f, dz));

    /* Continuity across +/- deadzone boundary */
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.001f, apply_soft_deadzone(0.061f, dz));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -0.001f, apply_soft_deadzone(-0.061f, dz));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 9.94f, apply_soft_deadzone(10.0f, dz));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, -9.94f, apply_soft_deadzone(-10.0f, dz));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_evst_header_abi_and_offsets);
    RUN_TEST(test_common_data_contracts);
    RUN_TEST(test_real_assets_bin_header_and_crc32);
    RUN_TEST(test_partitions_csv_layout);
    RUN_TEST(test_rgb565_big_endian_conversion);
    RUN_TEST(test_pose_clamp_and_soft_deadzone);
    return UNITY_END();
}
