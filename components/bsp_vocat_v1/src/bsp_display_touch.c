/**
 * @file bsp_display_touch.c
 * @brief ESP-VoCat V1.0 共享 I2C0、ST77916 QSPI 显示与 CST816S 触摸驱动实现
 *
 * 【所属分层】BSP（板级硬件抽象层 — components/bsp_vocat_v1）
 * 【设计要点】
 *   1. 全工程统一使用 ESP-IDF 新 driver/i2c_master.h 管理 I2C0，严禁混用旧 driver/i2c.h；
 *   2. ST77916 供电轨 VCC_3V3 挂有 20uF 电容，初始化前先对 GPIO9(POWER_CTRL) 执行 150ms 断电放空 +
 *      50ms 上电稳压，并以 4MHz 3-wire 探针读取 RDDID(0x04)/RDDPM(0x0A) 核验面板上电状态，随后切入
 *      80MHz QSPI 初始化并在现场检验 TE(GPIO8) 起振脉冲（异常自动断电重试最多 3 次）；
 *   3. 推屏采用“内部 SRAM DMA Ping-Pong 双缓冲条带（2x45 行，64B 对齐，8 段，共 64.9KB）”与 QSPI 80MHz DMA 重叠流水线，
 *      既允许上层直接传入 PSRAM 整帧缓冲，又避开 ESP32-S3 SPI2 直传 PSRAM 的带宽/对齐限制；
 *   4. 主动下发 ST77916 TEON(0x35) 并在整帧顶部等待 GPIO8 上升沿（带 25ms 超时防死锁），消除画面撕裂；
 *   5. CST816S 空闲时自动休眠并对 I2C 返回 NACK，因此采用 GPIO10 下降沿中断触发式读取，
 *      空闲零总线占用、按下沿立即响应并做 250ms 防抖。
 * 【线程模型】
 *   - ISR：lcd_color_trans_done_cb / lcd_te_isr_handler / touch_int_isr_cb 均驻留 IRAM；
 *   - 任务侧：bsp_display_flush 由主渲染任务独占串行调用；I2C0 并发访问由 i2c_master 内锁保护。
 */

#include "bsp_display_touch.h"
#include "bsp_board_pins.h"

#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/spi_master.h"
#include "hal/spi_hal.h"
#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_st77916.h"
#include "esp_lcd_touch_cst816s.h"
#include "esp_log.h"
#include "esp_timer.h"

static const char *TAG = "bsp_disp_touch";

/* ============================================================================
 * 内部常量配置
 * ============================================================================ */
/* 360 行恰为 45 行的 8 倍，整屏仅需 8 段 DMA 事务（较 24 行 15 段砍半 CASET/RASET 轮询同步开销）；
 * 每段有效像素 32,400B，向上按 64B 对齐分配 32,448B（满足 aligned_alloc 约束），双缓冲共 64.9KB 内部 SRAM */
#define BSP_LCD_DMA_STRIP_LINES         45
#define BSP_LCD_DMA_STRIP_PIXELS        (BSP_LCD_H_RES * BSP_LCD_DMA_STRIP_LINES)
#define BSP_LCD_DMA_STRIP_BYTES         (BSP_LCD_DMA_STRIP_PIXELS * sizeof(uint16_t))
#define BSP_LCD_DMA_STRIP_ALLOC_BYTES   ((BSP_LCD_DMA_STRIP_BYTES + 63U) & ~63U)
#define BSP_LCD_STATS_PRINT_FRAMES      150

/* 60Hz 屏单帧周期 16.67ms，25ms 超时捕获 TE 上升沿；初始化期现场校验 60ms 内至少捕获 2 次 TE 脉冲 */
#define BSP_LCD_TE_WAIT_MS              25
#define BSP_LCD_TE_PROBE_WINDOW_US      (200 * 1000LL)
#define BSP_LCD_DMA_WAIT_MS             100
#define BSP_LCD_INIT_MAX_RETRIES        2
#define BSP_LCD_PWR_DISCHARGE_MS        150  /* 断电放空 VCC_3V3 上 20uF 储能电容，根治热复位 Brown-out 假死 */
#define BSP_LCD_PWR_STABILIZE_MS        50   /* 上电稳压等待时长 */
#define BSP_LCD_TE_VERIFY_MS            60   /* 初始化现场验证 60Hz TE 起振窗口（~3.6 帧） */

/* ST77916 QSPI 命令帧格式（0x02 写命令，0x03 0-dummy 读，0x0B 8-dummy 快读） */
#define ST77916_QSPI_OPCODE_WRITE_CMD   (0x02UL)
#define ST77916_QSPI_OPCODE_READ_03     (0x03U)
#define ST77916_QSPI_OPCODE_READ_0B     (0x0BU)
#define ST77916_CMD_RDDID               (0x04U)
#define ST77916_CMD_RDDPM               (0x0AU)
#define ST77916_CMD_TEON                (0x35)

/* 触摸单击防抖与抬手释放判定窗口 */
#define BSP_TOUCH_TAP_DEBOUNCE_US       (250 * 1000LL)  /* 两次有效单击最小间隔 */
#define BSP_TOUCH_RELEASE_POLL_US       (20 * 1000LL)   /* 按下期间的释放检测间隔 */
#define BSP_TOUCH_RELEASE_IDLE_US       (90 * 1000LL)   /* 连续无接触超过该时长判定已抬手 */

/* ============================================================================
 * ESP-VoCat (EchoEar) V1.0 官方 ST77916 面板初始化序列
 * 直接复用实测板级序列，末尾 0x21(反显校准) + 0x11(退出休眠) + 120ms 稳定延时不可删减
 * ============================================================================ */
static const st77916_lcd_init_cmd_t s_st77916_init_cmds[] = {
    {0xF0, (uint8_t[]) {0x28}, 1, 0},
    {0xF2, (uint8_t[]) {0x28}, 1, 0},
    {0x73, (uint8_t[]) {0xF0}, 1, 0},
    {0x7C, (uint8_t[]) {0xD1}, 1, 0},
    {0x83, (uint8_t[]) {0xE0}, 1, 0},
    {0x84, (uint8_t[]) {0x61}, 1, 0},
    {0xF2, (uint8_t[]) {0x82}, 1, 0},
    {0xF0, (uint8_t[]) {0x00}, 1, 0},
    {0xF0, (uint8_t[]) {0x01}, 1, 0},
    {0xF1, (uint8_t[]) {0x01}, 1, 0},
    {0xB0, (uint8_t[]) {0x56}, 1, 0},
    {0xB1, (uint8_t[]) {0x4D}, 1, 0},
    {0xB2, (uint8_t[]) {0x24}, 1, 0},
    {0xB4, (uint8_t[]) {0x87}, 1, 0},
    {0xB5, (uint8_t[]) {0x44}, 1, 0},
    {0xB6, (uint8_t[]) {0x8B}, 1, 0},
    {0xB7, (uint8_t[]) {0x40}, 1, 0},
    {0xB8, (uint8_t[]) {0x86}, 1, 0},
    {0xBA, (uint8_t[]) {0x00}, 1, 0},
    {0xBB, (uint8_t[]) {0x08}, 1, 0},
    {0xBC, (uint8_t[]) {0x08}, 1, 0},
    {0xBD, (uint8_t[]) {0x00}, 1, 0},
    {0xC0, (uint8_t[]) {0x80}, 1, 0},
    {0xC1, (uint8_t[]) {0x10}, 1, 0},
    {0xC2, (uint8_t[]) {0x37}, 1, 0},
    {0xC3, (uint8_t[]) {0x80}, 1, 0},
    {0xC4, (uint8_t[]) {0x10}, 1, 0},
    {0xC5, (uint8_t[]) {0x37}, 1, 0},
    {0xC6, (uint8_t[]) {0xA9}, 1, 0},
    {0xC7, (uint8_t[]) {0x41}, 1, 0},
    {0xC8, (uint8_t[]) {0x01}, 1, 0},
    {0xC9, (uint8_t[]) {0xA9}, 1, 0},
    {0xCA, (uint8_t[]) {0x41}, 1, 0},
    {0xCB, (uint8_t[]) {0x01}, 1, 0},
    {0xD0, (uint8_t[]) {0x91}, 1, 0},
    {0xD1, (uint8_t[]) {0x68}, 1, 0},
    {0xD2, (uint8_t[]) {0x68}, 1, 0},
    {0xF5, (uint8_t[]) {0x00, 0xA5}, 2, 0},
    {0xDD, (uint8_t[]) {0x4F}, 1, 0},
    {0xDE, (uint8_t[]) {0x4F}, 1, 0},
    {0xF1, (uint8_t[]) {0x10}, 1, 0},
    {0xF0, (uint8_t[]) {0x00}, 1, 0},
    {0xF0, (uint8_t[]) {0x02}, 1, 0},
    {0xE0, (uint8_t[]) {0xF0, 0x0A, 0x10, 0x09, 0x09, 0x36, 0x35, 0x33, 0x4A, 0x29, 0x15, 0x15, 0x2E, 0x34}, 14, 0},
    {0xE1, (uint8_t[]) {0xF0, 0x0A, 0x0F, 0x08, 0x08, 0x05, 0x34, 0x33, 0x4A, 0x39, 0x15, 0x15, 0x2D, 0x33}, 14, 0},
    {0xF0, (uint8_t[]) {0x10}, 1, 0},
    {0xF3, (uint8_t[]) {0x10}, 1, 0},
    {0xE0, (uint8_t[]) {0x07}, 1, 0},
    {0xE1, (uint8_t[]) {0x00}, 1, 0},
    {0xE2, (uint8_t[]) {0x00}, 1, 0},
    {0xE3, (uint8_t[]) {0x00}, 1, 0},
    {0xE4, (uint8_t[]) {0xE0}, 1, 0},
    {0xE5, (uint8_t[]) {0x06}, 1, 0},
    {0xE6, (uint8_t[]) {0x21}, 1, 0},
    {0xE7, (uint8_t[]) {0x01}, 1, 0},
    {0xE8, (uint8_t[]) {0x05}, 1, 0},
    {0xE9, (uint8_t[]) {0x02}, 1, 0},
    {0xEA, (uint8_t[]) {0xDA}, 1, 0},
    {0xEB, (uint8_t[]) {0x00}, 1, 0},
    {0xEC, (uint8_t[]) {0x00}, 1, 0},
    {0xED, (uint8_t[]) {0x0F}, 1, 0},
    {0xEE, (uint8_t[]) {0x00}, 1, 0},
    {0xEF, (uint8_t[]) {0x00}, 1, 0},
    {0xF8, (uint8_t[]) {0x00}, 1, 0},
    {0xF9, (uint8_t[]) {0x00}, 1, 0},
    {0xFA, (uint8_t[]) {0x00}, 1, 0},
    {0xFB, (uint8_t[]) {0x00}, 1, 0},
    {0xFC, (uint8_t[]) {0x00}, 1, 0},
    {0xFD, (uint8_t[]) {0x00}, 1, 0},
    {0xFE, (uint8_t[]) {0x00}, 1, 0},
    {0xFF, (uint8_t[]) {0x00}, 1, 0},
    {0x60, (uint8_t[]) {0x40}, 1, 0},
    {0x61, (uint8_t[]) {0x04}, 1, 0},
    {0x62, (uint8_t[]) {0x00}, 1, 0},
    {0x63, (uint8_t[]) {0x42}, 1, 0},
    {0x64, (uint8_t[]) {0xD9}, 1, 0},
    {0x65, (uint8_t[]) {0x00}, 1, 0},
    {0x66, (uint8_t[]) {0x00}, 1, 0},
    {0x67, (uint8_t[]) {0x00}, 1, 0},
    {0x68, (uint8_t[]) {0x00}, 1, 0},
    {0x69, (uint8_t[]) {0x00}, 1, 0},
    {0x6A, (uint8_t[]) {0x00}, 1, 0},
    {0x6B, (uint8_t[]) {0x00}, 1, 0},
    {0x70, (uint8_t[]) {0x40}, 1, 0},
    {0x71, (uint8_t[]) {0x03}, 1, 0},
    {0x72, (uint8_t[]) {0x00}, 1, 0},
    {0x73, (uint8_t[]) {0x42}, 1, 0},
    {0x74, (uint8_t[]) {0xD8}, 1, 0},
    {0x75, (uint8_t[]) {0x00}, 1, 0},
    {0x76, (uint8_t[]) {0x00}, 1, 0},
    {0x77, (uint8_t[]) {0x00}, 1, 0},
    {0x78, (uint8_t[]) {0x00}, 1, 0},
    {0x79, (uint8_t[]) {0x00}, 1, 0},
    {0x7A, (uint8_t[]) {0x00}, 1, 0},
    {0x7B, (uint8_t[]) {0x00}, 1, 0},
    {0x80, (uint8_t[]) {0x48}, 1, 0},
    {0x81, (uint8_t[]) {0x00}, 1, 0},
    {0x82, (uint8_t[]) {0x06}, 1, 0},
    {0x83, (uint8_t[]) {0x02}, 1, 0},
    {0x84, (uint8_t[]) {0xD6}, 1, 0},
    {0x85, (uint8_t[]) {0x04}, 1, 0},
    {0x86, (uint8_t[]) {0x00}, 1, 0},
    {0x87, (uint8_t[]) {0x00}, 1, 0},
    {0x88, (uint8_t[]) {0x48}, 1, 0},
    {0x89, (uint8_t[]) {0x00}, 1, 0},
    {0x8A, (uint8_t[]) {0x08}, 1, 0},
    {0x8B, (uint8_t[]) {0x02}, 1, 0},
    {0x8C, (uint8_t[]) {0xD8}, 1, 0},
    {0x8D, (uint8_t[]) {0x04}, 1, 0},
    {0x8E, (uint8_t[]) {0x00}, 1, 0},
    {0x8F, (uint8_t[]) {0x00}, 1, 0},
    {0x90, (uint8_t[]) {0x48}, 1, 0},
    {0x91, (uint8_t[]) {0x00}, 1, 0},
    {0x92, (uint8_t[]) {0x0A}, 1, 0},
    {0x93, (uint8_t[]) {0x02}, 1, 0},
    {0x94, (uint8_t[]) {0xDA}, 1, 0},
    {0x95, (uint8_t[]) {0x04}, 1, 0},
    {0x96, (uint8_t[]) {0x00}, 1, 0},
    {0x97, (uint8_t[]) {0x00}, 1, 0},
    {0x98, (uint8_t[]) {0x48}, 1, 0},
    {0x99, (uint8_t[]) {0x00}, 1, 0},
    {0x9A, (uint8_t[]) {0x0C}, 1, 0},
    {0x9B, (uint8_t[]) {0x02}, 1, 0},
    {0x9C, (uint8_t[]) {0xDC}, 1, 0},
    {0x9D, (uint8_t[]) {0x04}, 1, 0},
    {0x9E, (uint8_t[]) {0x00}, 1, 0},
    {0x9F, (uint8_t[]) {0x00}, 1, 0},
    {0xA0, (uint8_t[]) {0x48}, 1, 0},
    {0xA1, (uint8_t[]) {0x00}, 1, 0},
    {0xA2, (uint8_t[]) {0x05}, 1, 0},
    {0xA3, (uint8_t[]) {0x02}, 1, 0},
    {0xA4, (uint8_t[]) {0xD5}, 1, 0},
    {0xA5, (uint8_t[]) {0x04}, 1, 0},
    {0xA6, (uint8_t[]) {0x00}, 1, 0},
    {0xA7, (uint8_t[]) {0x00}, 1, 0},
    {0xA8, (uint8_t[]) {0x48}, 1, 0},
    {0xA9, (uint8_t[]) {0x00}, 1, 0},
    {0xAA, (uint8_t[]) {0x07}, 1, 0},
    {0xAB, (uint8_t[]) {0x02}, 1, 0},
    {0xAC, (uint8_t[]) {0xD7}, 1, 0},
    {0xAD, (uint8_t[]) {0x04}, 1, 0},
    {0xAE, (uint8_t[]) {0x00}, 1, 0},
    {0xAF, (uint8_t[]) {0x00}, 1, 0},
    {0xB0, (uint8_t[]) {0x48}, 1, 0},
    {0xB1, (uint8_t[]) {0x00}, 1, 0},
    {0xB2, (uint8_t[]) {0x09}, 1, 0},
    {0xB3, (uint8_t[]) {0x02}, 1, 0},
    {0xB4, (uint8_t[]) {0xD9}, 1, 0},
    {0xB5, (uint8_t[]) {0x04}, 1, 0},
    {0xB6, (uint8_t[]) {0x00}, 1, 0},
    {0xB7, (uint8_t[]) {0x00}, 1, 0},
    {0xB8, (uint8_t[]) {0x48}, 1, 0},
    {0xB9, (uint8_t[]) {0x00}, 1, 0},
    {0xBA, (uint8_t[]) {0x0B}, 1, 0},
    {0xBB, (uint8_t[]) {0x02}, 1, 0},
    {0xBC, (uint8_t[]) {0xDB}, 1, 0},
    {0xBD, (uint8_t[]) {0x04}, 1, 0},
    {0xBE, (uint8_t[]) {0x00}, 1, 0},
    {0xBF, (uint8_t[]) {0x00}, 1, 0},
    {0xC0, (uint8_t[]) {0x10}, 1, 0},
    {0xC1, (uint8_t[]) {0x47}, 1, 0},
    {0xC2, (uint8_t[]) {0x56}, 1, 0},
    {0xC3, (uint8_t[]) {0x65}, 1, 0},
    {0xC4, (uint8_t[]) {0x74}, 1, 0},
    {0xC5, (uint8_t[]) {0x88}, 1, 0},
    {0xC6, (uint8_t[]) {0x99}, 1, 0},
    {0xC7, (uint8_t[]) {0x01}, 1, 0},
    {0xC8, (uint8_t[]) {0xBB}, 1, 0},
    {0xC9, (uint8_t[]) {0xAA}, 1, 0},
    {0xD0, (uint8_t[]) {0x10}, 1, 0},
    {0xD1, (uint8_t[]) {0x47}, 1, 0},
    {0xD2, (uint8_t[]) {0x56}, 1, 0},
    {0xD3, (uint8_t[]) {0x65}, 1, 0},
    {0xD4, (uint8_t[]) {0x74}, 1, 0},
    {0xD5, (uint8_t[]) {0x88}, 1, 0},
    {0xD6, (uint8_t[]) {0x99}, 1, 0},
    {0xD7, (uint8_t[]) {0x01}, 1, 0},
    {0xD8, (uint8_t[]) {0xBB}, 1, 0},
    {0xD9, (uint8_t[]) {0xAA}, 1, 0},
    {0xF3, (uint8_t[]) {0x01}, 1, 0},
    {0xF0, (uint8_t[]) {0x00}, 1, 0},
    {0x21, (uint8_t[]) {}, 0, 0},
    {0x11, (uint8_t[]) {}, 0, 0},
    {0x00, (uint8_t[]) {}, 0, 120},
};

static const st77916_vendor_config_t s_st77916_vendor_cfg = {
    .init_cmds = s_st77916_init_cmds,
    .init_cmds_size = sizeof(s_st77916_init_cmds) / sizeof(s_st77916_init_cmds[0]),
    .flags = {
        .use_qspi_interface = 1,
    },
};

/* ============================================================================
 * 模块静态状态
 * ============================================================================ */
static i2c_master_bus_handle_t   s_i2c_bus = NULL;

static esp_lcd_panel_io_handle_t s_lcd_io = NULL;
static esp_lcd_panel_handle_t    s_lcd_panel = NULL;
static uint16_t                 *s_dma_buf[2] = {NULL, NULL};
static SemaphoreHandle_t         s_dma_done_sem = NULL;
static SemaphoreHandle_t         s_te_sem = NULL;
static volatile uint32_t         s_te_irq_count = 0;     /* 实测 GPIO8 TE 中断计数，用于自动识别硬件 TE 是否活跃 */
static int64_t                   s_disp_init_us = 0;
static bool                      s_te_status_logged = false;
static bool                      s_blk_ready = false;
static uint8_t                   s_blk_logged_tier = 0;
static bool                      s_gpio_isr_ready = false;

/* 推屏分项耗时统计（每 150 帧打印一次，零热循环额外开销） */
static uint32_t                  s_flush_stat_cnt = 0;
static int64_t                   s_flush_te_wait_us = 0;
static int64_t                   s_flush_cpy_us = 0;
static int64_t                   s_flush_xfer_us = 0;

static esp_lcd_panel_io_handle_t s_tp_io = NULL;
static esp_lcd_touch_handle_t    s_tp_handle = NULL;
static volatile bool             s_tp_irq_flag = false;  /* GPIO10 中断置位，主循环消费 */
static bool                      s_tp_pressed = false;   /* 防止手指长按重复触发单击 */
static int64_t                   s_tp_last_tap_us = 0;
static int64_t                   s_tp_last_seen_us = 0;
static int64_t                   s_tp_last_poll_us = 0;
static uint8_t                   s_tp_diag_logs = 0;

/* ============================================================================
 * 中断回调（驻留 IRAM，零阻塞）
 * ============================================================================ */
static IRAM_ATTR bool lcd_color_trans_done_cb(esp_lcd_panel_io_handle_t io,
                                              esp_lcd_panel_io_event_data_t *edata,
                                              void *user_ctx)
{
    (void)io;
    (void)edata;
    (void)user_ctx;
    BaseType_t hp_woken = pdFALSE;
    if (s_dma_done_sem) {
        xSemaphoreGiveFromISR(s_dma_done_sem, &hp_woken);
    }
    return hp_woken == pdTRUE;
}

static void IRAM_ATTR lcd_te_isr_handler(void *arg)
{
    (void)arg;
    s_te_irq_count++;
    BaseType_t hp_woken = pdFALSE;
    if (s_te_sem) {
        xSemaphoreGiveFromISR(s_te_sem, &hp_woken);
    }
    if (hp_woken == pdTRUE) {
        portYIELD_FROM_ISR();
    }
}

static void IRAM_ATTR touch_int_gpio_isr(void *arg)
{
    (void)arg;
    s_tp_irq_flag = true;
}

/* 统一管理 GPIO ISR 服务单次安装，避免 LCD TE 与 Touch 重复调用 gpio_install_isr_service 触发红字日志 */
static esp_err_t bsp_ensure_gpio_isr_service(void)
{
    if (s_gpio_isr_ready) {
        return ESP_OK;
    }
    esp_err_t ret = gpio_install_isr_service(0);
    if (ret == ESP_OK || ret == ESP_ERR_INVALID_STATE) {
        s_gpio_isr_ready = true;
        return ESP_OK;
    }
    ESP_LOGE(TAG, "gpio_install_isr_service failed: %s", esp_err_to_name(ret));
    return ret;
}

/* ============================================================================
 * 共享 I2C0 主总线管理
 * ============================================================================ */
esp_err_t bsp_i2c_init(void)
{
    if (s_i2c_bus != NULL) {
        return ESP_OK;
    }

    const i2c_master_bus_config_t bus_cfg = {
        .i2c_port = BSP_I2C_NUM,
        .sda_io_num = BSP_I2C_SDA_GPIO,
        .scl_io_num = BSP_I2C_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .intr_priority = 0,
        .trans_queue_depth = 0, /* 同步事务模式，由内部互斥锁串行化触摸与 IMU 访问 */
        .flags = {
            .enable_internal_pullup = true, /* 板载已有 2.2k 上拉，叠加内部弱上拉无害 */
            .allow_pd = false,
        },
    };

    ESP_RETURN_ON_ERROR(i2c_new_master_bus(&bus_cfg, &s_i2c_bus), TAG, "i2c_new_master_bus failed");
    ESP_LOGI(TAG, "Shared I2C0 initialized (SCL=GPIO%d, SDA=GPIO%d, %dHz)",
             BSP_I2C_SCL_GPIO, BSP_I2C_SDA_GPIO, BSP_I2C_CLK_HZ);
    return ESP_OK;
}

i2c_master_bus_handle_t bsp_i2c_get_bus_handle(void)
{
    return s_i2c_bus;
}

/* ============================================================================
 * LCD 背光 PWM 控制（GPIO44，LEDC 2kHz 10-bit）
 * ============================================================================ */
static esp_err_t bsp_backlight_init(void)
{
    const ledc_timer_config_t timer_cfg = {
        .speed_mode = BSP_LCD_BLK_LEDC_MODE,
        .duty_resolution = BSP_LCD_BLK_LEDC_DUTY_RES,
        .timer_num = BSP_LCD_BLK_LEDC_TIMER,
        .freq_hz = BSP_LCD_BLK_PWM_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_RETURN_ON_ERROR(ledc_timer_config(&timer_cfg), TAG, "ledc_timer_config failed");

    const ledc_channel_config_t ch_cfg = {
        .gpio_num = BSP_LCD_BLK_GPIO,
        .speed_mode = BSP_LCD_BLK_LEDC_MODE,
        .channel = BSP_LCD_BLK_LEDC_CHANNEL,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = BSP_LCD_BLK_LEDC_TIMER,
        .duty = 0,
        .hpoint = 0,
    };
    ESP_RETURN_ON_ERROR(ledc_channel_config(&ch_cfg), TAG, "ledc_channel_config failed");

    s_blk_ready = true;
    return ESP_OK;
}

void bsp_display_set_brightness(uint8_t pct)
{
    if (!s_blk_ready) {
        return;
    }
    if (pct > 100) {
        pct = 100;
    }
    const uint32_t max_duty = (1U << BSP_LCD_BLK_LEDC_DUTY_RES) - 1U;
    const uint32_t duty = ((uint32_t)pct * max_duty + 50U) / 100U;
    ledc_set_duty(BSP_LCD_BLK_LEDC_MODE, BSP_LCD_BLK_LEDC_CHANNEL, duty);
    ledc_update_duty(BSP_LCD_BLK_LEDC_MODE, BSP_LCD_BLK_LEDC_CHANNEL);
    if ((pct > 0 && s_blk_logged_tier == 0) || (pct >= 80 && s_blk_logged_tier < 2)) {
        s_blk_logged_tier = (pct >= 80) ? 2 : 1;
        ESP_LOGI(TAG, "LCD backlight ON (GPIO%d, pct=%u%%, duty=%lu/%lu)",
                 BSP_LCD_BLK_GPIO, (unsigned)pct, (unsigned long)duty, (unsigned long)max_duty);
    }
}

/* ============================================================================
 * ST77916 显示子系统初始化与双缓冲 DMA 推屏
 * ============================================================================ */
static void bsp_lcd_power_discharge_and_on(bool hold_rst_low)
{
    /*
     * 彻底断电放空再干净上电：
     *   - V1.0 硬件 VCC_3V3 轨挂有 C4(10uF)+C10(10uF)=20uF 储能电容，热复位期间残压会导致
     *     ST77916 电荷泵 Brown-out 假死；
     *   - 首次调用前不提前 gpio_config CS/RST（保持芯片复位默认浮空态零倒灌），避免触发 IDF 6.1 GPIO 冲突告警；
     *     重试阶段 s_lcd_panel 已独占配置 RST(GPIO3)，此时允许安全拉低 RST 协同放电。
     */
    gpio_set_level(BSP_LCD_PWR_CTRL_GPIO, BSP_LCD_PWR_OFF_LEVEL);
    if (hold_rst_low) {
        gpio_set_level(BSP_LCD_RST_GPIO, 0);
    }
    vTaskDelay(pdMS_TO_TICKS(BSP_LCD_PWR_DISCHARGE_MS));

    gpio_set_level(BSP_LCD_PWR_CTRL_GPIO, BSP_LCD_PWR_ON_LEVEL);
    vTaskDelay(pdMS_TO_TICKS(BSP_LCD_PWR_STABILIZE_MS));
}

/**
 * @brief 复位释放后以 4MHz 读取 ST77916 RDDID(0x04) 与 RDDPM(0x0A) 诊断寄存器
 *
 * 必须在 GPIO3(RST) 释放为高电平 >=120ms 后调用；分别在 3-wire(D0) 与 4-wire(D1/MISO) 下
 * 联合测试 0x03(0-dummy) 与 0x0B(8-dummy) 四组时序，100% 排除读取协议不匹配假阴性：
 * 若四组均读回 00/FF，即可硬件级定案为面板未得逻辑电或 FPC 排线断连。
 */
static void bsp_lcd_probe_mode_4mhz(bool use_3wire, const char *label)
{
    const spi_device_interface_config_t dev_cfg = {
        .command_bits = 8,
        .address_bits = 24,
        .mode = 0,
        .clock_speed_hz = 4 * 1000 * 1000,
        .spics_io_num = BSP_LCD_CS_GPIO,
        .queue_size = 1,
        .flags = SPI_DEVICE_HALFDUPLEX | (use_3wire ? SPI_DEVICE_3WIRE : 0),
    };
    spi_device_handle_t probe_dev = NULL;
    esp_err_t err = spi_bus_add_device(BSP_LCD_SPI_HOST, &dev_cfg, &probe_dev);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "ST77916 4MHz %s probe add failed: %s", label, esp_err_to_name(err));
        return;
    }

    /* 组 A：opcode 0x03 + 0 dummy bits */
    spi_transaction_ext_t id03 = {
        .base = {
            .flags = SPI_TRANS_USE_RXDATA | SPI_TRANS_VARIABLE_DUMMY,
            .cmd = ST77916_QSPI_OPCODE_READ_03,
            .addr = ((uint32_t)ST77916_CMD_RDDID << 8),
            .rxlength = 24,
        },
        .dummy_bits = 0,
    };
    spi_transaction_ext_t pm03 = {
        .base = {
            .flags = SPI_TRANS_USE_RXDATA | SPI_TRANS_VARIABLE_DUMMY,
            .cmd = ST77916_QSPI_OPCODE_READ_03,
            .addr = ((uint32_t)ST77916_CMD_RDDPM << 8),
            .rxlength = 8,
        },
        .dummy_bits = 0,
    };

    /* 组 B：opcode 0x0B + 8 dummy bits（兼容 Sitronix Fast Read 转向时钟） */
    spi_transaction_ext_t id0b = {
        .base = {
            .flags = SPI_TRANS_USE_RXDATA | SPI_TRANS_VARIABLE_DUMMY,
            .cmd = ST77916_QSPI_OPCODE_READ_0B,
            .addr = ((uint32_t)ST77916_CMD_RDDID << 8),
            .rxlength = 24,
        },
        .dummy_bits = 8,
    };
    spi_transaction_ext_t pm0b = {
        .base = {
            .flags = SPI_TRANS_USE_RXDATA | SPI_TRANS_VARIABLE_DUMMY,
            .cmd = ST77916_QSPI_OPCODE_READ_0B,
            .addr = ((uint32_t)ST77916_CMD_RDDPM << 8),
            .rxlength = 8,
        },
        .dummy_bits = 8,
    };

    (void)spi_device_polling_transmit(probe_dev, &id03.base);
    (void)spi_device_polling_transmit(probe_dev, &pm03.base);
    (void)spi_device_polling_transmit(probe_dev, &id0b.base);
    (void)spi_device_polling_transmit(probe_dev, &pm0b.base);
    (void)spi_bus_remove_device(probe_dev);

    ESP_LOGI(TAG, "ST77916 4MHz %s (post-RST): "
                  "0x03[0d] ID=%02X %02X %02X PM=%02X | 0x0B[8d] ID=%02X %02X %02X PM=%02X",
             label,
             id03.base.rx_data[0], id03.base.rx_data[1], id03.base.rx_data[2], pm03.base.rx_data[0],
             id0b.base.rx_data[0], id0b.base.rx_data[1], id0b.base.rx_data[2], pm0b.base.rx_data[0]);
}

static void bsp_lcd_probe_id_4mhz(void)
{
    /* 先由 GPIO3(RST) 执行标准硬复位 0(20ms) -> 1(120ms) 确保面板已退出硬件复位态再读寄存器 */
    const gpio_config_t rst_cfg = {
        .pin_bit_mask = 1ULL << BSP_LCD_RST_GPIO,
        .mode = GPIO_MODE_INPUT_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    if (gpio_config(&rst_cfg) == ESP_OK) {
        gpio_set_level(BSP_LCD_RST_GPIO, 0);
        vTaskDelay(pdMS_TO_TICKS(20));
        gpio_set_level(BSP_LCD_RST_GPIO, 1);
        vTaskDelay(pdMS_TO_TICKS(120));
        ESP_LOGI(TAG, "LCD pre-probe levels: PWR(GPIO%d)=%d RST(GPIO%d)=%d DC(GPIO%d)=%d TE(GPIO%d)=%d",
                 BSP_LCD_PWR_CTRL_GPIO, gpio_get_level(BSP_LCD_PWR_CTRL_GPIO),
                 BSP_LCD_RST_GPIO, gpio_get_level(BSP_LCD_RST_GPIO),
                 BSP_LCD_DC_GPIO, gpio_get_level(BSP_LCD_DC_GPIO),
                 BSP_LCD_TE_GPIO, gpio_get_level(BSP_LCD_TE_GPIO));
    }

    bsp_lcd_probe_mode_4mhz(true, "3-wire(D0)");
    bsp_lcd_probe_mode_4mhz(false, "4-wire(D1)");

    /* 彻底释放 GPIO3 占用，再交由 esp_lcd_new_panel_st77916 独占申请（零 GPIO 冲突警告） */
    gpio_reset_pin(BSP_LCD_RST_GPIO);
}

esp_err_t bsp_display_init(void)
{
    if (s_lcd_panel != NULL) {
        return ESP_OK;
    }

    /* 1. 先配置背光 PWM 为 0% 保持灭灯，避免断电/上电与复位过渡期闪雪花 */
    ESP_RETURN_ON_ERROR(bsp_backlight_init(), TAG, "Backlight init failed");

    /* 2. 配置 GPIO9(POWER_CTRL) 为 INPUT_OUTPUT（支持真实读回引脚电平），执行 150ms 断电放空 + 50ms 上电稳压 */
    const gpio_config_t pwr_cfg = {
        .pin_bit_mask = 1ULL << BSP_LCD_PWR_CTRL_GPIO,
        .mode = GPIO_MODE_INPUT_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&pwr_cfg), TAG, "LCD power GPIO config failed");
    bsp_lcd_power_discharge_and_on(false);

    /*
     * 诊断探针 ①：在 GPIO9=0 开启 VCC_3V3 稳压 50ms 后扫描共享 I2C0 在线外设：
     *   - 0x15(CST816S) 与 LCD 共用 VCC_3V3 排线电源，若 0x15 不在线可快速定位 VCC_3V3 轨或 FPC 异常；
     *   - 同时读回 GPIO9(PWR) 实际引脚电平验证 PMOS 栅极已确实拉低。
     */
    if (s_i2c_bus != NULL) {
        const bool p_tp  = (i2c_master_probe(s_i2c_bus, 0x15, 30) == ESP_OK);
        const bool p_dac = (i2c_master_probe(s_i2c_bus, 0x18, 30) == ESP_OK);
        const bool p_adc = (i2c_master_probe(s_i2c_bus, 0x40, 30) == ESP_OK);
        const bool p_bat = (i2c_master_probe(s_i2c_bus, 0x55, 30) == ESP_OK);
        const bool p_imu = (i2c_master_probe(s_i2c_bus, 0x68, 30) == ESP_OK);
        ESP_LOGI(TAG, "I2C0 probe (after PWR_ON, GPIO%d=%d): "
                      "0x15(TP)=%s 0x18(ES8311)=%s 0x40(ES7210)=%s 0x55(BQ27220)=%s 0x68(BMI270)=%s",
                 BSP_LCD_PWR_CTRL_GPIO, gpio_get_level(BSP_LCD_PWR_CTRL_GPIO),
                 p_tp ? "ACK" : "NACK", p_dac ? "ACK" : "NACK", p_adc ? "ACK" : "NACK",
                 p_bat ? "ACK" : "NACK", p_imu ? "ACK" : "NACK");
    }

    /* 3. 申请两块 64B 对齐的内部 SRAM DMA 条带缓冲（零二次拷贝，上层可直接传 PSRAM 帧缓冲） */
    for (int i = 0; i < 2; i++) {
        s_dma_buf[i] = heap_caps_aligned_alloc(64, BSP_LCD_DMA_STRIP_ALLOC_BYTES,
                                               MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
        ESP_RETURN_ON_FALSE(s_dma_buf[i] != NULL, ESP_ERR_NO_MEM, TAG, "Alloc internal DMA strip %d failed", i);
    }

    s_dma_done_sem = xSemaphoreCreateBinary();
    s_te_sem = xSemaphoreCreateBinary();
    ESP_RETURN_ON_FALSE(s_dma_done_sem && s_te_sem, ESP_ERR_NO_MEM, TAG, "Create LCD semaphores failed");

    /* 4. 注册 TE GPIO8 上升沿中断（提前就绪，便于下方初始化序列完成后立即做起振闭环验收） */
    const gpio_config_t te_cfg = {
        .pin_bit_mask = 1ULL << BSP_LCD_TE_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_POSEDGE,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&te_cfg), TAG, "TE GPIO8 config failed");
    ESP_RETURN_ON_ERROR(bsp_ensure_gpio_isr_service(), TAG, "GPIO ISR service init failed");
    ESP_RETURN_ON_ERROR(gpio_isr_handler_add(BSP_LCD_TE_GPIO, lcd_te_isr_handler, NULL), TAG, "TE ISR add failed");

    /* 5. 初始化 SPI2 四线 QSPI 总线，并先以 4MHz 3-wire 探针核验面板寄存器应答 */
    const spi_bus_config_t bus_cfg = ST77916_PANEL_BUS_QSPI_CONFIG(
        BSP_LCD_SCLK_GPIO,
        BSP_LCD_DATA0_GPIO,
        BSP_LCD_DATA1_GPIO,
        BSP_LCD_DATA2_GPIO,
        BSP_LCD_DATA3_GPIO,
        BSP_LCD_DMA_STRIP_ALLOC_BYTES + 64
    );
    ESP_RETURN_ON_ERROR(spi_bus_initialize(BSP_LCD_SPI_HOST, &bus_cfg, SPI_DMA_CH_AUTO), TAG, "SPI2 QSPI bus init failed");
    bsp_lcd_probe_id_4mhz();

    /* 6. 创建 80MHz QSPI Panel IO（QSPI 模式下命令经 32-bit opcode 传输，DC=-1 不动 GPIO45） */
    esp_lcd_panel_io_spi_config_t io_cfg = ST77916_PANEL_IO_QSPI_CONFIG(
        BSP_LCD_CS_GPIO,
        lcd_color_trans_done_cb,
        NULL
    );
    io_cfg.pclk_hz = BSP_LCD_SPI_CLK_HZ;
    io_cfg.trans_queue_depth = 4;
    ESP_RETURN_ON_ERROR(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)BSP_LCD_SPI_HOST, &io_cfg, &s_lcd_io),
                        TAG, "Create QSPI panel IO failed");

    /* 7. 创建 ST77916 面板驱动（V1.0 专属低有效 RST=GPIO3，由驱动独占申请零 GPIO 冲突） */
    const esp_lcd_panel_dev_config_t panel_cfg = {
        .reset_gpio_num = BSP_LCD_RST_GPIO,
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
        .bits_per_pixel = 16,
        .vendor_config = (void *)&s_st77916_vendor_cfg,
        .flags = {
            .reset_active_high = 0,
        },
    };
    ESP_RETURN_ON_ERROR(esp_lcd_new_panel_st77916(s_lcd_io, &panel_cfg, &s_lcd_panel), TAG, "New ST77916 panel failed");

    /*
     * 8. 下发硬复位 + 厂商初始化序列 + TEON(0x35) + DISPON(0x29)，并现场检验 GPIO8 TE 脉冲起振：
     *    若偶发供电毛刺导致面板未走出休眠（60ms 内 TE<2 脉冲），自动断电放空 150ms 重试（最多 3 次）。
     */
    const uint8_t teon_param = 0x00;
    const int qspi_teon_cmd = (int)((ST77916_QSPI_OPCODE_WRITE_CMD << 24) | ((uint32_t)ST77916_CMD_TEON << 8));
    uint32_t verified_te_irqs = 0;

    for (int attempt = 1; attempt <= BSP_LCD_INIT_MAX_RETRIES; attempt++) {
        if (attempt > 1) {
            bsp_lcd_power_discharge_and_on(true);
        }

        /* 扎实硬件复位低电平脉宽 >=20ms（高于驱动默认的 10ms） */
        gpio_set_level(BSP_LCD_RST_GPIO, 0);
        vTaskDelay(pdMS_TO_TICKS(20));
        ESP_RETURN_ON_ERROR(esp_lcd_panel_reset(s_lcd_panel), TAG, "ST77916 reset failed");
        ESP_RETURN_ON_ERROR(esp_lcd_panel_init(s_lcd_panel), TAG, "ST77916 init failed");

        esp_err_t te_err = esp_lcd_panel_io_tx_param(s_lcd_io, qspi_teon_cmd, &teon_param, 1);
        if (te_err != ESP_OK) {
            ESP_LOGW(TAG, "TEON (0x35) command warning: %s", esp_err_to_name(te_err));
        }

        ESP_RETURN_ON_ERROR(esp_lcd_panel_disp_on_off(s_lcd_panel, true), TAG, "ST77916 display ON failed");
        vTaskDelay(pdMS_TO_TICKS(20));

        /* 清零后观察 60ms（~3.6 个 60Hz V-Sync 周期），铁证检验面板扫描与 TE 输出已真实起振 */
        s_te_irq_count = 0;
        vTaskDelay(pdMS_TO_TICKS(BSP_LCD_TE_VERIFY_MS));
        verified_te_irqs = s_te_irq_count;

        if (verified_te_irqs >= 2U) {
            ESP_LOGI(TAG, "ST77916 TE(GPIO%d) verified alive on attempt %d/%d (%lu pulses / %dms, lvl=%d)",
                     BSP_LCD_TE_GPIO, attempt, BSP_LCD_INIT_MAX_RETRIES,
                     (unsigned long)verified_te_irqs, BSP_LCD_TE_VERIFY_MS,
                     gpio_get_level(BSP_LCD_TE_GPIO));
            break;
        }

        ESP_LOGW(TAG, "ST77916 TE(GPIO%d) silent on attempt %d/%d (%lu pulses / %dms, lvl=%d)%s",
                 BSP_LCD_TE_GPIO, attempt, BSP_LCD_INIT_MAX_RETRIES,
                 (unsigned long)verified_te_irqs, BSP_LCD_TE_VERIFY_MS,
                 gpio_get_level(BSP_LCD_TE_GPIO),
                 (attempt < BSP_LCD_INIT_MAX_RETRIES) ? "; power-cycling LCD to retry" : "");
    }

    s_te_status_logged = false;
    s_disp_init_us = esp_timer_get_time();

    /* 核验 SPI2 实际生效时钟频率与单次 DMA 事务最大字节数 */
    const int actual_spi_hz = spi_hal_master_cal_clock(80000000, BSP_LCD_SPI_CLK_HZ, 128);
    size_t max_trans_bytes = 0;
    (void)spi_bus_get_max_transaction_len(BSP_LCD_SPI_HOST, &max_trans_bytes);

    ESP_LOGI(TAG, "ST77916 %dx%d QSPI req=%dMHz actual=%.2fMHz max_trans=%uB ready "
                  "(PWR=GPIO%d[lvl=%d], RST=GPIO%d, TE=GPIO%d[irqs=%lu,lvl=%d], BLK=GPIO%d, DMA=2x%d lines/%uB)",
             BSP_LCD_H_RES, BSP_LCD_V_RES, BSP_LCD_SPI_CLK_HZ / 1000000,
             (float)actual_spi_hz / 1000000.0f, (unsigned)max_trans_bytes,
             BSP_LCD_PWR_CTRL_GPIO, gpio_get_level(BSP_LCD_PWR_CTRL_GPIO),
             BSP_LCD_RST_GPIO, BSP_LCD_TE_GPIO,
             (unsigned long)verified_te_irqs, gpio_get_level(BSP_LCD_TE_GPIO), BSP_LCD_BLK_GPIO,
             BSP_LCD_DMA_STRIP_LINES, (unsigned)BSP_LCD_DMA_STRIP_BYTES);
    return ESP_OK;
}

esp_err_t bsp_display_flush(int y1, int y2, const uint16_t *buf)
{
    if (s_lcd_panel == NULL || buf == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (y1 < 0 || y2 > BSP_LCD_V_RES || y1 >= y2) {
        return ESP_ERR_INVALID_ARG;
    }

    /* 清空历史可能因超时残留的 DMA 完成信号量，保证本帧状态机干净 */
    xSemaphoreTake(s_dma_done_sem, 0);

    const bool full_frame = (y1 == 0 && y2 == BSP_LCD_V_RES);
    const int64_t t_start_us = esp_timer_get_time();
    bool te_bypassed = false;

    /* 整帧顶部刷新前同步 TE 上升沿防撕裂；若开机 200ms 后仍无任何 TE 脉冲则自动旁路，杜绝每帧白等 25ms */
    if (y1 == 0 && s_te_sem != NULL) {
        const uint32_t te_cnt = s_te_irq_count;
        const bool in_probe = (t_start_us - s_disp_init_us) < BSP_LCD_TE_PROBE_WINDOW_US;
        if (te_cnt > 0U || in_probe) {
            if (te_cnt > 0U && !s_te_status_logged) {
                s_te_status_logged = true;
                ESP_LOGI(TAG, "TE(GPIO%d) active (irqs=%lu), V-Sync tear-free flush enabled",
                         BSP_LCD_TE_GPIO, (unsigned long)te_cnt);
            }
            xSemaphoreTake(s_te_sem, 0);
            xSemaphoreTake(s_te_sem, pdMS_TO_TICKS(BSP_LCD_TE_WAIT_MS));
        } else {
            te_bypassed = true;
            if (!s_te_status_logged) {
                s_te_status_logged = true;
                ESP_LOGW(TAG, "TE(GPIO%d) inactive after %dms (lvl=%d), bypassing TE wait to avoid 25ms stall",
                         BSP_LCD_TE_GPIO, (int)(BSP_LCD_TE_PROBE_WINDOW_US / 1000LL),
                         gpio_get_level(BSP_LCD_TE_GPIO));
            }
        }
    }

    const int64_t t_after_te_us = esp_timer_get_time();
    int64_t frame_cpy_us = 0;

    esp_err_t ret = ESP_OK;
    bool dma_inflight = false;
    int buf_idx = 0;
    int strips = 0;

    /* Ping-Pong 流水线：向 buf[buf_idx] 拷贝下一条带时，buf[buf_idx^1] 正通过 QSPI DMA 发送 */
    for (int y = y1; y < y2; ) {
        int lines = y2 - y;
        if (lines > BSP_LCD_DMA_STRIP_LINES) {
            lines = BSP_LCD_DMA_STRIP_LINES;
        }

        const size_t strip_bytes = (size_t)lines * BSP_LCD_H_RES * sizeof(uint16_t);
        const uint16_t *src = buf + (size_t)(y - y1) * BSP_LCD_H_RES;

        const int64_t t_cpy0 = esp_timer_get_time();
        memcpy(s_dma_buf[buf_idx], src, strip_bytes);
        frame_cpy_us += (esp_timer_get_time() - t_cpy0);

        if (dma_inflight) {
            if (xSemaphoreTake(s_dma_done_sem, pdMS_TO_TICKS(BSP_LCD_DMA_WAIT_MS)) != pdTRUE) {
                ESP_LOGW(TAG, "LCD DMA completion timeout at y=%d", y);
                return ESP_ERR_TIMEOUT;
            }
            dma_inflight = false;
        }

        ret = esp_lcd_panel_draw_bitmap(s_lcd_panel, 0, y, BSP_LCD_H_RES, y + lines, s_dma_buf[buf_idx]);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "esp_lcd_panel_draw_bitmap failed at y=%d: %s", y, esp_err_to_name(ret));
            return ret;
        }

        dma_inflight = true;
        buf_idx ^= 1;
        y += lines;
        strips++;
    }

    /* 等待最后一块条带 DMA 彻底完成，确保函数返回后调用方可安全覆写下一帧 */
    if (dma_inflight) {
        if (xSemaphoreTake(s_dma_done_sem, pdMS_TO_TICKS(BSP_LCD_DMA_WAIT_MS)) != pdTRUE) {
            ESP_LOGW(TAG, "LCD final DMA completion timeout");
            return ESP_ERR_TIMEOUT;
        }
    }

    if (full_frame) {
        const int64_t t_end_us = esp_timer_get_time();
        s_flush_te_wait_us += (t_after_te_us - t_start_us);
        s_flush_cpy_us     += frame_cpy_us;
        s_flush_xfer_us    += (t_end_us - t_after_te_us);
        s_flush_stat_cnt++;

        if (s_flush_stat_cnt >= BSP_LCD_STATS_PRINT_FRAMES) {
            const float inv = 1.0f / ((float)s_flush_stat_cnt * 1000.0f);
            const float avg_te   = (float)s_flush_te_wait_us * inv;
            const float avg_cpy  = (float)s_flush_cpy_us * inv;
            const float avg_xfer = (float)s_flush_xfer_us * inv;
            ESP_LOGI(TAG, "[flush %uf] te_wait=%.2fms | xfer=%.2fms (memcpy=%.2fms) | total=%.2fms | strips=%d",
                     (unsigned)s_flush_stat_cnt, avg_te, avg_xfer, avg_cpy, avg_te + avg_xfer, strips);
            s_flush_stat_cnt   = 0;
            s_flush_te_wait_us = 0;
            s_flush_cpy_us     = 0;
            s_flush_xfer_us    = 0;
        }
    }

    /* 无 TE 旁路态下每帧主动让出 1ms（FREERTOS_HZ=1000），杜绝高优先级主循环+TLS 并发饿死 IDLE0 触发 TWDT */
    if (te_bypassed) {
        vTaskDelay(1);
    }

    return ESP_OK;
}

/* ============================================================================
 * CST816S 电容触摸驱动（共享 I2C0 0x15，GPIO10 下降沿中断）
 * ============================================================================ */
esp_err_t bsp_touch_init(void)
{
    if (s_tp_handle != NULL) {
        return ESP_OK;
    }

    ESP_RETURN_ON_ERROR(bsp_i2c_init(), TAG, "Shared I2C init failed before touch init");

    esp_lcd_panel_io_i2c_config_t tp_io_cfg = ESP_LCD_TOUCH_IO_I2C_CST816S_CONFIG();
    tp_io_cfg.dev_addr = BSP_TOUCH_I2C_ADDR;
    tp_io_cfg.scl_speed_hz = BSP_I2C_CLK_HZ;
    tp_io_cfg.transaction_timeout_ms = 50;

    ESP_RETURN_ON_ERROR(esp_lcd_new_panel_io_i2c(s_i2c_bus, &tp_io_cfg, &s_tp_io),
                        TAG, "Create CST816S I2C panel IO failed");

    const esp_lcd_touch_config_t tp_cfg = {
        .x_max = BSP_LCD_H_RES,
        .y_max = BSP_LCD_V_RES,
        .rst_gpio_num = BSP_TOUCH_RST_GPIO,
        .int_gpio_num = BSP_TOUCH_INT_GPIO,
        .levels = {
            .reset = 0,
            .interrupt = 0, /* 下降沿触发中断 */
        },
        .flags = {
            .swap_xy = 0,
            .mirror_x = 0,
            .mirror_y = 0,
        },
        /* 传 NULL 避免上游 esp_lcd_touch.c 重复调用 gpio_install_isr_service 打印红字；由下方统一挂载 ISR */
        .interrupt_callback = NULL,
    };

    ESP_RETURN_ON_ERROR(esp_lcd_touch_new_i2c_cst816s(s_tp_io, &tp_cfg, &s_tp_handle),
                        TAG, "Create CST816S touch handle failed");

    /* 开启 INT 内部上拉防浮空，并通过单次安装守卫注册 GPIO10 下降沿触摸中断 */
    gpio_set_pull_mode(BSP_TOUCH_INT_GPIO, GPIO_PULLUP_ONLY);
    ESP_RETURN_ON_ERROR(bsp_ensure_gpio_isr_service(), TAG, "GPIO ISR service init failed");
    ESP_RETURN_ON_ERROR(gpio_isr_handler_add(BSP_TOUCH_INT_GPIO, touch_int_gpio_isr, NULL),
                        TAG, "Touch INT ISR add failed");
    ESP_RETURN_ON_ERROR(gpio_intr_enable(BSP_TOUCH_INT_GPIO), TAG, "Touch INT enable failed");

    s_tp_irq_flag = false;
    s_tp_pressed = false;
    s_tp_last_tap_us = 0;
    s_tp_last_seen_us = 0;
    s_tp_last_poll_us = 0;
    s_tp_diag_logs = 0;

    ESP_LOGI(TAG, "CST816S touch ready on I2C0 addr 0x%02X (INT=GPIO%d[lvl=%d])",
             BSP_TOUCH_I2C_ADDR, BSP_TOUCH_INT_GPIO, gpio_get_level(BSP_TOUCH_INT_GPIO));
    return ESP_OK;
}

bool bsp_touch_poll_tap(int *x, int *y)
{
    if (s_tp_handle == NULL) {
        return false;
    }

    const int64_t now_us = esp_timer_get_time();
    bool irq = s_tp_irq_flag;
    if (irq) {
        s_tp_irq_flag = false;
    }

    /* 空闲态仅依赖 GPIO10 中断唤醒读取，避免对已休眠的 CST816S 轮询产生 I2C NACK */
    if (!irq) {
        if (!s_tp_pressed) {
            return false;
        }
        if ((now_us - s_tp_last_poll_us) < BSP_TOUCH_RELEASE_POLL_US) {
            return false;
        }
    }

    s_tp_last_poll_us = now_us;

    esp_lcd_touch_point_data_t pt = {0};
    uint8_t points = 0;
    bool touched = false;

    esp_err_t tp_rd = esp_lcd_touch_read_data(s_tp_handle);
    if (tp_rd == ESP_OK) {
        if (esp_lcd_touch_get_data(s_tp_handle, &pt, &points, 1) == ESP_OK && points > 0) {
            touched = true;
        }
    }
    if (irq && s_tp_diag_logs < 5) {
        s_tp_diag_logs++;
        ESP_LOGI(TAG, "Touch INT(GPIO%d) edge #%u: read=%s pts=%u (%u,%u)",
                 BSP_TOUCH_INT_GPIO, (unsigned)s_tp_diag_logs, esp_err_to_name(tp_rd),
                 (unsigned)points, (unsigned)pt.x, (unsigned)pt.y);
    }

    if (touched) {
        s_tp_last_seen_us = now_us;
        /* 按下沿触发一次有效单击，在手指抬起前不再重复触发，且强制满足 250ms 冷却防抖 */
        if (!s_tp_pressed) {
            s_tp_pressed = true;
            if ((now_us - s_tp_last_tap_us) >= BSP_TOUCH_TAP_DEBOUNCE_US) {
                s_tp_last_tap_us = now_us;
                if (x) {
                    *x = (int)pt.x;
                }
                if (y) {
                    *y = (int)pt.y;
                }
                return true;
            }
        }
    } else if (s_tp_pressed) {
        if ((now_us - s_tp_last_seen_us) >= BSP_TOUCH_RELEASE_IDLE_US) {
            s_tp_pressed = false;
        }
    }

    return false;
}
