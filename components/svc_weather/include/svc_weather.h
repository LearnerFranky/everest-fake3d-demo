/**
 * @file svc_weather.h
 * @brief 珠峰山顶实时气象与 Wi-Fi STA 后台服务接口（SERVICE 服务层）
 *
 * 【所属分层】SERVICE（服务层：`components/svc_weather`）
 * 【核心职责】
 *   1. 管理 Wi-Fi STA 异步联网、断线退避重连及离线 DEMO 优雅降级；
 *   2. 定时或按需通过 HTTPS（Open-Meteo 公开 API，海拔 8848m）拉取并解析珠峰顶峰实时气象；
 *   3. 为上层应用提供零阻塞、线程安全的气象快照读取接口。
 * 【依赖关系】仅公开依赖 `everest_common`（`everest_types.h`），内部封装 Wi-Fi/HTTPS/cJSON。
 * 【线程模型】
 *   - 联网模式下创建独立低优先级后台任务（Core 0，PRIO 2，栈 8KB），绝不阻塞 60Hz 渲染主循环；
 *   - `svc_weather_get()` 使用自旋锁短临界区拷贝，可在任意核心高频调用；
 *   - `svc_weather_request_refresh()` 仅置位事件组标志并带 60 秒冷却节流，永不阻塞调用方。
 */

#pragma once

#include "esp_err.h"
#include "everest_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 启动后台 Wi-Fi STA 与 Open-Meteo 珠峰山顶气象服务
 *
 * 非阻塞幂等接口：
 * - 立即写入内置高真实度珠峰顶峰演示气象（`-24.5°C`、阵风 64 km/h、轻微吹雪、`is_live=false`），
 *   确保在联网完成前或无网环境下画面与 HUD 均可正常展示；
 * - 若 `CONFIG_EVEREST_WIFI_SSID` 为空，跳过 Wi-Fi 初始化直接停留在离线 DEMO 模式；
 * - 若配置了有效 SSID，则在后台异步发起联网，获取 IP 后立即拉取一次实时数据，
 *   之后按 `CONFIG_EVEREST_WEATHER_REFRESH_MIN`（默认 10 分钟）定时刷新。
 *
 * @note 若需启用联网模式，调用前应先完成 `nvs_flash_init()`（ESP-IDF Wi-Fi 协议栈依赖 NVS）。
 * @return ESP_OK 启动成功（含离线 DEMO 模式）；其他错误码表示 Wi-Fi/任务初始化异常（此时仍保持 DEMO 数据可用）。
 */
esp_err_t svc_weather_start(void);

/**
 * @brief 线程安全地获取最新一份珠峰山顶气象数据快照
 *
 * 内部通过自旋锁临界区拷贝约 48 字节结构体，耗时仅百纳秒级且无动态内存分配，
 * 可安全地在 60Hz 主渲染循环中每帧调用。
 *
 * @param[out] out 接收气象快照的输出结构体指针；传 NULL 时安全忽略。
 */
void svc_weather_get(everest_weather_t *out);

/**
 * @brief 请求后台异步刷新一次实时气象（例如用户单击推镜至山顶 HUD 时触发）
 *
 * 内部带 60 秒冷却节流：若距上次拉取成功或尝试不足 60 秒，或当前处于离线/未联网状态，
 * 本调用直接静默忽略，避免频繁点击引发 HTTPS 风暴。绝不阻塞调用线程。
 */
void svc_weather_request_refresh(void);

#ifdef __cplusplus
}
#endif
