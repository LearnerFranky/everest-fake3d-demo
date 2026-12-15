/**
 * @file app_everest.c
 * @brief 珠峰 2.5D 水晶球视差与实时气象演示应用主编排实现（APP 应用层）
 *
 * 【所属分层】APP（应用层：`components/app_everest`）
 * 【核心职责】
 *   1. 按硬件上电与视觉无闪烁要求顺序装配 BSP 硬件层（I2C0 / ST77916 / CST816S）与
 *      SERVICE 服务层（视觉资产、IMU 姿态解算、Open-Meteo 后台气象）；
 *   2. 分配 64B Cache 行对齐的 PSRAM 整帧缓冲，并与 BSP 内部 SRAM DMA 双缓冲推屏安全对接；
 *   3. 运行 60Hz 主渲染循环：轮询防抖单击触发推拉镜头 + 节流气象刷新、采样姿态/气象快照、
 *      调度双核光学渲染与 TE 防撕裂刷屏，并每 5 秒输出性能与系统健康遥测。
 * 【线程与优先级模型】
 *   - Core 0：主渲染循环（提权至 PRIO 5）、`svc_pose`（PRIO 4, 100Hz）、`svc_weather`（PRIO 2）；
 *   - Core 1：`everest_ren_w` 渲染从核（PRIO 5，由 `everest_renderer_init()` 自动绑至对端核心）；
 *   - 主循环虽高于 Core 0 后台服务，但每帧调用 `bsp_display_flush()` 时会在 TE 信号量与
 *     9 段 QSPI DMA 完成信号量上阻塞挂起（合计 ~7~16ms），自然让出 Core 0 供 IMU、Wi-Fi/TLS
 *     及 IDLE0 看门狗任务顺畅执行。
 */

#include "app_everest.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#include "app_everest_renderer.h"
#include "bsp_board_pins.h"
#include "bsp_display_touch.h"
#include "everest_types.h"
#include "svc_assets.h"
#include "svc_pose.h"
#include "svc_weather.h"

static const char *TAG = "app_everest";

#ifdef CONFIG_EVEREST_LCD_DEFAULT_BRIGHTNESS
#define LCD_TARGET_BRIGHTNESS_PCT   CONFIG_EVEREST_LCD_DEFAULT_BRIGHTNESS
#else
#define LCD_TARGET_BRIGHTNESS_PCT   85
#endif

/** 主渲染任务优先级：与 Core 1 渲染从核（everest_ren_w）保持同级，高于后台 IMU/气象服务 */
#define RENDER_MAIN_TASK_PRIO       (tskIDLE_PRIORITY + 5)

/** 串口状态遥测输出周期（5 秒） */
#define TELEMETRY_INTERVAL_US       (5000LL * 1000LL)

/**
 * @brief 平滑渐亮 LCD 背光（0% -> target_pct，总耗时 ~360ms）
 *
 * 在首帧干净珠峰画面已写入 ST77916 GRAM 后再调用，彻底杜绝上电 GRAM 杂色闪烁。
 */
static void fade_in_backlight(uint8_t target_pct)
{
    const int steps = 24;
    for (int i = 1; i <= steps; ++i) {
        uint8_t pct = (uint8_t)(((int)target_pct * i + steps / 2) / steps);
        bsp_display_set_brightness(pct);
        vTaskDelay(pdMS_TO_TICKS(15));
    }
}

esp_err_t app_everest_start(void)
{
    ESP_LOGI(TAG, "=== Everest 2.5D 水晶球视差与实时气象橱窗（ESP-VoCat V1.0）===");
    ESP_LOGI(TAG, "启动初始堆余量: internal=%u B, psram=%u B",
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));

    /* 1. 初始化共享 I2C0 主总线（SCL=GPIO1, SDA=GPIO2, 400kHz），供触摸与 IMU 共用 */
    esp_err_t err = bsp_i2c_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "bsp_i2c_init 失败: %s（触摸与 IMU 可能不可用）", esp_err_to_name(err));
    }

    /* 2. 初始化 ST77916 360x360 圆形 QSPI 屏（此时背光保持 0%，避免未清屏前闪雪花） */
    err = bsp_display_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "bsp_display_init 失败: %s，无法继续显示", esp_err_to_name(err));
        return err;
    }

    /* 3. 初始化 CST816S 电容触摸（允许硬件缺席时优雅降级，不影响 2.5D 视差展示） */
    err = bsp_touch_init();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "bsp_touch_init 告警 (%s)，降级运行（无触摸推镜）", esp_err_to_name(err));
    }

    /*
     * 4. 在 16MB Octal PSRAM 中分配 360x360 RGB565 大端整帧缓冲（259,200 字节）：
     *    - 按 64 字节对齐，与 ESP32-S3 64B Data Cache 行及双核渲染上下半圆分界
     *      （180 行 * 360 * 2B = 129,600B = 2025 * 64B）完全对齐，消除跨核伪共享；
     *    - SPI2 DMA 安全性：bsp_display_flush() 内部自动经两块内部 SRAM DMA 条带
     *      （MALLOC_CAP_DMA|MALLOC_CAP_INTERNAL，2x40 行）交替推送，不直接将 PSRAM 地址交予 SPI DMA。
     */
    const size_t fb_bytes = (size_t)BSP_LCD_H_RES * (size_t)BSP_LCD_V_RES * sizeof(uint16_t);
    uint16_t *fb = (uint16_t *)heap_caps_aligned_alloc(64, fb_bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (fb == NULL) {
        fb = (uint16_t *)heap_caps_malloc(fb_bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    }
    if (fb == NULL) {
        ESP_LOGE(TAG, "PSRAM 整帧缓冲分配失败（需 %u B）", (unsigned)fb_bytes);
        return ESP_ERR_NO_MEM;
    }

    /* 先向屏幕推送一帧纯黑，清除 ST77916 上电残留 GRAM 随机噪点 */
    memset(fb, 0, fb_bytes);
    (void)bsp_display_flush(0, BSP_LCD_V_RES, fb);

    /* 5. 加载珠峰 2.5D 视觉资产至 PSRAM（优先 Flash assets 分区，缺失自动程序化兜底） */
    everest_assets_t assets = {0};
    err = svc_assets_load(&assets);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "svc_assets_load 失败: %s", esp_err_to_name(err));
        heap_caps_free(fb);
        return err;
    }
    ESP_LOGI(TAG, "视觉资产就绪: 来源=%s (%ux%u 主图, %ux%u 深度, %ux%u 云雾, 峰顶=%u,%u)",
             assets.from_flash ? "FLASH" : "PROCEDURAL_FALLBACK",
             assets.color_w, assets.color_h,
             assets.depth_w, assets.depth_h,
             assets.cloud_w, assets.cloud_h,
             assets.peak_x, assets.peak_y);

    /* 6. 启动 BMI270 100Hz 姿态解算服务（失败时渲染器自动切换柔和呼吸微摆） */
    err = svc_pose_init();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "svc_pose_init 告警 (%s)，渲染器将使用柔和呼吸微摆模式", esp_err_to_name(err));
    }

    /* 7. 初始化双核 2.5D 水晶球渲染引擎（自动在另一核心创建常驻辅助渲染任务） */
    err = everest_renderer_init(&assets);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "everest_renderer_init 失败: %s", esp_err_to_name(err));
        svc_assets_free(&assets);
        heap_caps_free(fb);
        return err;
    }

    /* 8. 启动非阻塞后台气象服务（Core 0 低优先级；无 Wi-Fi 配置时自动使用珠峰 DEMO 数据） */
    err = svc_weather_start();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "svc_weather_start 告警 (%s)，继续保持珠峰 DEMO 气象", esp_err_to_name(err));
    }

    /* 9. 渲染并推送首帧珠峰水晶球画面，再平滑渐亮背光呈现仪式感开屏 */
    imu_pose_t pose = {0};
    everest_weather_t weather = {0};
    svc_pose_get(&pose);
    svc_weather_get(&weather);
    everest_renderer_render_frame(fb, &pose, &weather, 1.0f / 60.0f, 60.0f);
    (void)bsp_display_flush(0, BSP_LCD_V_RES, fb);
    fade_in_backlight((uint8_t)LCD_TARGET_BRIGHTNESS_PCT);

    /* 10. 将主渲染任务提权至 PRIO 5，与 Core 1 渲染从核对齐，避免渲染热段被低优先级任务抢占 */
    vTaskPrioritySet(NULL, RENDER_MAIN_TASK_PRIO);

    ESP_LOGI(TAG, "进入主渲染循环（Core %d, prio %u, internal_free=%u B, psram_free=%u B）",
             xPortGetCoreID(),
             (unsigned)uxTaskPriorityGet(NULL),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));

    /* 预置 16.67ms 步长偏移，避免首帧 dt 过小导致指数平滑 FPS 初始尖峰 */
    int64_t prev_us = esp_timer_get_time() - 16667LL;
    int64_t stat_start_us = esp_timer_get_time();
    int64_t stat_ren_us = 0;
    int64_t stat_flush_us = 0;
    uint32_t stat_frames = 0;
    float smooth_fps = 60.0f;

    while (true) {
        const int64_t now_us = esp_timer_get_time();
        float dt_sec = (float)(now_us - prev_us) * 1e-6f;
        prev_us = now_us;

        if (dt_sec < 0.001f) {
            dt_sec = 0.001f;
        } else if (dt_sec > 0.250f) {
            dt_sec = 0.250f;
        }

        float inst_fps = 1.0f / dt_sec;
        smooth_fps += 0.12f * (inst_fps - smooth_fps);

        /* 轮询防抖单击事件：切换全景水晶球 <-> 山顶特写；推入山顶时按需节流刷新实时气象 */
        int tap_x = 0;
        int tap_y = 0;
        if (bsp_touch_poll_tap(&tap_x, &tap_y)) {
            everest_renderer_toggle_zoom();
            bool zoomed = everest_renderer_is_zoomed();
            ESP_LOGI(TAG, "触摸单击 (%d, %d) -> 切换镜头: %s",
                     tap_x, tap_y, zoomed ? "SUMMIT_WEATHER_ZOOM" : "PANORAMA_CRYSTAL_GLOBE");
            if (zoomed) {
                svc_weather_request_refresh();
            }
        }

        /* 自旋锁零阻塞拷贝最新姿态与气象快照 */
        svc_pose_get(&pose);
        svc_weather_get(&weather);

        /* 双核并行渲染 + TE 场同步防撕裂 DMA 推屏（同步采样分段耗时供 5s 遥测定位瓶颈） */
        const int64_t t_ren_start = esp_timer_get_time();
        everest_renderer_render_frame(fb, &pose, &weather, dt_sec, smooth_fps);
        const int64_t t_ren_end = esp_timer_get_time();

        esp_err_t flush_err = bsp_display_flush(0, BSP_LCD_V_RES, fb);
        const int64_t t_flush_end = esp_timer_get_time();

        stat_ren_us += (t_ren_end - t_ren_start);
        stat_flush_us += (t_flush_end - t_ren_end);

        if (flush_err != ESP_OK) {
            /* 兜底让权：防止屏幕通信异常立即返回导致高优先级紧循环饿死 IDLE 看门狗 */
            vTaskDelay(pdMS_TO_TICKS(10));
        }

        /* 每 5 秒串口输出一次帧率、分段耗时、IMU 倾角、镜头状态、气象摘要与内部堆余量 */
        stat_frames++;
        const int64_t stat_elapsed_us = t_flush_end - stat_start_us;
        if (stat_elapsed_us >= TELEMETRY_INTERVAL_US) {
            float avg_fps = (float)stat_frames * 1e6f / (float)stat_elapsed_us;
            float avg_ren_ms = (float)stat_ren_us / ((float)stat_frames * 1000.0f);
            float avg_flush_ms = (float)stat_flush_us / ((float)stat_frames * 1000.0f);
            ESP_LOGI(TAG,
                     "[5s] FPS=%.1f (ren=%.1fms flush=%.1fms) | IMU(%s) pitch=%+.1f deg roll=%+.1f deg | "
                     "Zoom=%s | Weather[%s %s]: %.1fC (feels %.1fC), wind %.0f/%.0f km/h @%.0f deg, "
                     "cloud %u%%, snow %.2fcm, WMO=%u | heap_int=%uB",
                     avg_fps,
                     avg_ren_ms,
                     avg_flush_ms,
                     pose.valid ? "OK" : "SIM",
                     pose.pitch_deg,
                     pose.roll_deg,
                     everest_renderer_is_zoomed() ? "SUMMIT" : "PANORAMA",
                     weather.is_live ? "LIVE" : "DEMO",
                     weather.updated_str,
                     weather.temp_c,
                     weather.apparent_temp_c,
                     weather.wind_speed_kmh,
                     weather.wind_gusts_kmh,
                     weather.wind_dir_deg,
                     (unsigned)weather.cloud_cover_pct,
                     weather.snowfall_cm,
                     (unsigned)weather.weather_code,
                     (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
            stat_start_us = t_flush_end;
            stat_ren_us = 0;
            stat_flush_us = 0;
            stat_frames = 0;
        }
    }
}
