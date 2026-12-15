/**
 * @file bsp_display_touch.h
 * @brief ESP-VoCat V1.0 共享 I2C0、ST77916 圆形屏与 CST816S 触摸板级驱动接口
 *
 * 【所属分层】BSP（板级硬件抽象层 — components/bsp_vocat_v1）
 * 【核心职责】
 *   1. 管理唯一的共享 I2C0 主总线实例（新 driver/i2c_master.h），供触摸与 IMU 共用；
 *   2. 封装 ST77916 QSPI 80MHz 屏幕初始化、TE 场同步防撕裂、内部 SRAM DMA 双缓冲分段推屏与背光 PWM；
 *   3. 封装 CST816S 中断触发式触摸读取与 250ms 防抖单击检测。
 * 【线程模型】
 *   - 共享 I2C0 总线由 ESP-IDF i2c_master 内部互斥锁保障跨任务并发安全；
 *   - bsp_display_flush() 应由单一渲染/显示任务串行调用；
 *   - bsp_touch_poll_tap() 为非阻塞轮询接口，由主循环周期调用。
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "driver/i2c_master.h"
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 初始化共享 I2C0 主总线（SCL=GPIO1, SDA=GPIO2, 400kHz）
 *
 * 接口幂等：重复调用不会重复创建总线，直接返回 ESP_OK。
 *
 * @return ESP_OK 成功；其余错误码来自 i2c_new_master_bus()。
 */
esp_err_t bsp_i2c_init(void);

/**
 * @brief 获取共享 I2C0 主总线句柄
 *
 * 供同层 BSP 设备（如 bsp_imu）挂载子设备。调用前需先执行 bsp_i2c_init()。
 *
 * @return 有效总线句柄；若尚未初始化返回 NULL。
 */
i2c_master_bus_handle_t bsp_i2c_get_bus_handle(void);

/**
 * @brief 初始化 ST77916 360x360 QSPI 圆屏、TE 同步中断、内部 DMA 双缓冲与背光 PWM
 *
 * 严格遵循 V1.0 上电时序：GPIO9 拉低使能供电 -> 延时 20ms -> 初始化背光（0% 防花屏）
 * -> 分配两块内部 SRAM DMA 条带缓冲 -> SPI2 QSPI 80MHz -> RST(GPIO3) 与 V1.0 官方序列
 * -> 开启 TEON(0x35) 与 GPIO8 上升沿中断 -> 开显示。
 *
 * @return ESP_OK 初始化成功；失败返回对应 ESP-IDF 错误码。
 */
esp_err_t bsp_display_init(void);

/**
 * @brief 设置 LCD 背光亮度（LEDC 2kHz 10-bit PWM，GPIO44）
 *
 * @param pct 亮度百分比 [0..100]，超出 100 将自动钳位。若背光未初始化则安全忽略。
 */
void bsp_display_set_brightness(uint8_t pct);

/**
 * @brief 将水平行区间 [y1, y2) 的大端 RGB565 像素缓冲推送至 ST77916
 *
 * 内存安全说明：ESP32-S3 SPI2 DMA 对 PSRAM 地址存在对齐与带宽限制，本函数内部维护
 * 两块 64B 对齐内部 SRAM DMA 条带（2x45 行，8 段，共 64.9KB）以 memcpy + 异步 QSPI DMA 流水线交替发送，
 * 因此调用方可直接传入位于 PSRAM 的整帧缓冲而零风险。
 *
 * @param y1  起始行（包含），需满足 0 <= y1 < y2 <= BSP_LCD_V_RES。当 y1==0 时自动同步 TE 脉冲。
 * @param y2  结束行（不包含，半开区间）。全屏刷新请传 (0, BSP_LCD_V_RES, fb)。
 * @param buf 指向 (y2 - y1) * BSP_LCD_H_RES 个大端 RGB565 像素的指针。
 * @return ESP_OK 推送完成；ESP_ERR_INVALID_STATE / ESP_ERR_INVALID_ARG / ESP_ERR_TIMEOUT 等。
 */
esp_err_t bsp_display_flush(int y1, int y2, const uint16_t *buf);

/**
 * @brief 在共享 I2C0 上初始化 CST816S 电容触摸芯片（地址 0x15，INT=GPIO10）
 *
 * 自动确保 I2C0 已初始化。已配合 CONFIG_ESP_LCD_TOUCH_CST816S_DISABLE_READ_ID=y
 * 规避 CST816S 无人触摸休眠态上电 NACK 问题。
 *
 * @return ESP_OK 成功；失败返回对应错误码。
 */
esp_err_t bsp_touch_init(void);

/**
 * @brief 非阻塞轮询带 250ms 防抖的单击事件
 *
 * 仅在 GPIO10 硬件下降沿中断触发或手指按下跟踪释放期间访问 I2C，
 * 空闲态零 I2C 访问，避免 CST816S 自动休眠引发的 NACK 日志刷屏。
 * 按下沿立即触发单击（零抬手延迟），松手前不重复触发，两次单击最小间隔 250ms。
 *
 * @param[out] x 可选，返回点击 X 坐标 [0..359]（传 NULL 表示忽略）。
 * @param[out] y 可选，返回点击 Y 坐标 [0..359]（传 NULL 表示忽略）。
 * @return true 检测到一次新的有效单击；false 无新单击事件。
 */
bool bsp_touch_poll_tap(int *x, int *y);

#ifdef __cplusplus
}
#endif
