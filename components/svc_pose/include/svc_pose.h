/**
 * @file svc_pose.h
 * @brief 6 轴姿态解算服务接口（200Hz 3D 单位重力矢量旋转融合 + 切平面零奇点投影）
 *
 * 【所属分层】Service（领域服务层 — components/svc_pose）
 * 【依赖方向】单向依赖 bsp_vocat_v1（bsp_imu）与 everest_common（everest_types）
 * 【核心职责】
 *   以 200Hz（5ms）独立后台任务从 BSP 采集 6 轴数据，执行开机 250ms 静止重力零点与三轴陀螺静偏标定、
 *   芯片原生右手系 3D 单位重力矢量陀螺仪旋转互补融合、相对开机零点的正交切平面无奇点投影、
 *   线加速度抗冲击门控与极低延迟平滑滤波，向上层 App 提供线程安全的姿态快照。
 * 【线程模型】
 *   - 内部在 Core 0 运行常驻采样任务（PRIO 4, 4KB 栈）；
 *   - svc_pose_get() 使用自旋锁（portMUX）拷贝快照，纳秒级零阻塞，可供任意任务随时调用；
 *   - svc_pose_recenter() 通过原子标志异步请求重新锁定当前 3D 重力矢量为零点基准。
 */

#pragma once

#include "esp_err.h"
#include "everest_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 初始化姿态解算服务（内部初始化 BSP IMU 并启动 200Hz 后台滤波任务）
 *
 * 容错保证：若底层 IMU 缺席或初始化失败，本函数记录警告并返回错误码而不崩溃；
 * 调用方仍可正常启动渲染，后续 svc_pose_get() 将安全返回 valid=false 与零倾角。
 *
 * @return ESP_OK 启动成功；ESP_FAIL / ESP_ERR_NO_MEM 等表示硬件或任务创建失败。
 */
esp_err_t svc_pose_init(void);

/**
 * @brief 获取最新融合姿态快照（线程安全、非阻塞）
 *
 * @param[out] out 接收姿态数据的结构体指针（传 NULL 时安全忽略）。
 */
void svc_pose_get(imu_pose_t *out);

/**
 * @brief 将当前机身握持角度重新锁定为中性零点基准
 *
 * 适合用户在平放桌面与手持竖屏之间切换观看姿态时重新居中 2.5D 视差。
 */
void svc_pose_recenter(void);

#ifdef __cplusplus
}
#endif
