/**
 * @file bsp_imu.h
 * @brief ESP-VoCat V1.0 BMI270 6 轴 IMU 硬件抽象驱动接口
 *
 * 【所属分层】BSP（板级硬件抽象层 — components/bsp_vocat_v1）
 * 【核心职责】
 *   仅负责 BMI270 芯片的底层硬件通信与寄存器配置：挂载共享 I2C0（地址 0x68）、
 *   校验 Chip ID (0x24)、烧写官方 8KB 配置固件、配置 Accel/Gyro ODR 与量程，
 *   并向上层 Service 提供物理量纲化后的 6 轴瞬时采样值。
 *   不包含任何滤波、标定或姿态解算算法（由上层 svc_pose 负责）。
 * 【线程模型】
 *   bsp_imu_init() 在启动阶段调用一次；bsp_imu_read_raw() 可由后台采样任务周期调用，
 *   底层经共享 i2c_master_bus 互斥锁与 CST816S 安全复用 I2C0。
 */

#pragma once

#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief BMI270 单次物理量 6 轴采样结果
 */
typedef struct {
    float ax_g;        /**< X 轴加速度（单位 g，±2G 量程换算） */
    float ay_g;        /**< Y 轴加速度（单位 g，±2G 量程换算） */
    float az_g;        /**< Z 轴加速度（单位 g，±2G 量程换算） */
    float gx_dps;      /**< X 轴角速度（单位 deg/s，±500dps 量程换算） */
    float gy_dps;      /**< Y 轴角速度（单位 deg/s，±500dps 量程换算） */
    float gz_dps;      /**< Z 轴角速度（单位 deg/s，±500dps 量程换算） */
    bool  data_ready;  /**< true 表示本次读取到新鲜的 Accel 或 Gyro 数据（DRDY 置位） */
} bsp_imu_raw_sample_t;

/**
 * @brief 初始化 BMI270 传感器并配置 200Hz Accel(±2G) + Gyro(±500dps)
 *
 * 自动确保共享 I2C0 已初始化。接口幂等；若硬件缺席或初始化失败将干净释放
 * I2C 子设备句柄并返回错误码，绝不触发 abort/panic。
 *
 * @return ESP_OK 初始化成功；ESP_FAIL / ESP_ERR_* 硬件不可用或通信异常。
 */
esp_err_t bsp_imu_init(void);

/**
 * @brief 从 BMI270 读取一帧最新 6 轴物理量采样数据
 *
 * @param[out] out 接收采样结果的结构体指针，不可为 NULL。
 * @return ESP_OK I2C 通信成功（需结合 out->data_ready 判断是否为新采样）；
 *         ESP_ERR_INVALID_ARG / ESP_ERR_INVALID_STATE / ESP_FAIL 通信失败。
 */
esp_err_t bsp_imu_read_raw(bsp_imu_raw_sample_t *out);

#ifdef __cplusplus
}
#endif
