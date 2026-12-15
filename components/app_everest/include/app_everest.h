/**
 * @file app_everest.h
 * @brief 珠峰 2.5D 水晶球视差与实时气象演示应用入口接口（APP 应用层）
 *
 * 【所属分层】APP（应用层：`components/app_everest`）
 * 【核心职责】
 *   编排 BSP 硬件层（显示/触摸）与 SERVICE 服务层（姿态解算、资产加载、气象联网），
 *   驱动双核 2.5D 水晶球体渲染引擎，并运行触摸交互与 5 秒串口遥测主循环。
 * 【依赖关系】单向依赖 `bsp_vocat_v1`、`svc_pose`、`svc_assets`、`svc_weather`、`everest_common`。
 * 【线程模型】
 *   - `app_everest_start()` 在调用任务（通常为 Core 0 上的 `app_main`）中完成外设与服务装配，
 *     随后将当前任务提升至与渲染从核（Core 1）同等的 PRIO 5 并进入常驻渲染循环；
 *   - 渲染期间 Core 0/Core 1 双核并行合成帧缓冲，TE 同步与 QSPI DMA 阻塞期间自动让权给后台服务。
 */

#pragma once

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 启动珠峰 2.5D 水晶球视差演示应用并进入主渲染循环
 *
 * 启动顺序：
 *   I2C0 共享总线 -> ST77916 圆形屏（初始背光 0%）-> CST816S 触摸 -> 分配 64B 对齐 PSRAM 帧缓冲并清黑
 *   -> 加载珠峰视觉资产 -> BMI270 姿态解算服务 -> 双核渲染引擎 -> Open-Meteo 后台气象服务
 *   -> 渲染首帧并平滑渐亮背光 -> 常驻 60Hz 视差/触摸/遥测主循环。
 *
 * @note 调用前应先在 `main.c` 完成 `nvs_flash_init()`（供 `svc_weather` Wi-Fi 栈使用）。
 * @return 正常运行时永不返回；仅在 LCD 初始化、PSRAM 帧缓冲分配或核心资产/渲染引擎初始化致命失败时返回对应错误码。
 */
esp_err_t app_everest_start(void);

#ifdef __cplusplus
}
#endif
