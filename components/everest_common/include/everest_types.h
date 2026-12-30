/**
 * @file everest_types.h
 * @brief 珠峰 2.5D 演示工程跨层共享数据契约定义
 *
 * 【所属分层】Common（公共契约层，0 外部依赖）
 * 【核心职责】集中声明姿态、气象、视觉资产三大值对象结构体，使 BSP / Service / App
 *             各组件仅单向依赖本头文件即可完成数据交换，彻底杜绝模块间循环依赖。
 * 【线程模型】所有结构体均为纯 POD 值对象，由各自 Service 通过拷贝语义提供线程安全快照。
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 6 轴 IMU 融合姿态快照（由 svc_pose 200Hz 3D 单位重力矢量互补滤波产出）
 *
 * 角度基于 3D 重力矢量相对开机零点的正交切平面投影解算，平放/斜放/竖持均无奇点，
 * 经低延迟滤波与 ±30° 限幅后直接映射至 V2 3D 圆筒空间离轴视差。
 */
typedef struct {
    float pitch_deg;    /**< 相对开机零点的前后俯仰角（度），范围 [-30.0, +30.0] */
    float roll_deg;     /**< 相对开机零点的左右横滚角（度），范围 [-30.0, +30.0] */
    float accel_x;      /**< 原始 X 轴加速度（g） */
    float accel_y;      /**< 原始 Y 轴加速度（g） */
    float accel_z;      /**< 原始 Z 轴加速度（g） */
    bool  valid;        /**< true 表示 IMU 通信正常且数据有效；false 时角度保持安全零态 */
} imu_pose_t;

/**
 * @brief 珠峰顶峰（8848m）实时或离线演示气象快照（由 svc_weather 维护）
 */
typedef struct {
    float   temp_c;             /**< 实测气温（°C） */
    float   apparent_temp_c;    /**< 体感温度（°C） */
    float   wind_speed_kmh;     /**< 10 米持续风速（km/h） */
    float   wind_gusts_kmh;     /**< 瞬时阵风风速（km/h） */
    float   wind_dir_deg;       /**< 风向（度，0°=北风，顺时针递增） */
    float   snowfall_cm;        /**< 降雪量（cm），驱动前景飘雪密度 */
    uint8_t humidity_pct;       /**< 相对湿度（0..100%） */
    uint8_t cloud_cover_pct;    /**< 云量覆盖率（0..100%），驱动近景云海透明度 */
    uint8_t weather_code;       /**< WMO 天气代码（0=晴，71/73/75=雪，95=暴风雪等） */
    bool    is_day;             /**< true=日间色温，false=高寒月夜冷蓝调 */
    bool    is_live;            /**< true=Open-Meteo 实时数据，false=离线演示兜底数据 */
    char    updated_str[20];    /**< 更新时间 ISO-8601 字符串（含 'T' 供提取 HH:MM）或 "DEMO" */
} everest_weather_t;

/**
 * @brief 驻留于 PSRAM 的珠峰多平面/2.5D 视觉资产集合（由 svc_assets 加载并管理生命周期）
 *
 * 字节序与像素约定（兼容 EVST v1 / v2 / v3 多平面与 v4 孤峰透明遮罩 6 段协议）：
 * - color_rgb565：大端字节序（Big-Endian）RGB565，与 ST77916 QSPI 线序一致，透传零字节交换；
 *                 V3/V4 下承载 720x720 远景主峰实拍原画；
 * - peak_alpha  ：V4 独立微缩孤峰 8-bit 抗锯齿透明遮罩（color_w x color_h，0=透明，255=完全不透明；
 *                 v1/v2/v3 协议为 NULL）；
 * - depth_map   ：v1/v2 8-bit 线性深度图；V3/V4 多平面架构不再需要深度图，置为 NULL；
 * - cloud_alpha ：8-bit 横向无缝循环云雾不透明度（0 = 透明，255 = 浓云；V3/V4 为 512x220）；
 * - cloud_rgb565：立体受光云海 RGB565 大端色图（V3/V4 为 512x220 去黑底反乘直色；v1 为 NULL）；
 * - fg_rgb565   ：V3 近景昆布冰川 V 型峡谷 / V4 低矮球底雪麓 RGB565 大端色图（v1/v2 为 NULL）；
 * - fg_alpha    ：V3/V4 近景层 8-bit 抗锯齿透明遮罩（fg_w x fg_h，0=透明，255=完全不透明）。
 */
typedef struct {
    const uint16_t *color_rgb565;   /**< 远景/主纹理 RGB565 大端像素缓冲区（通常 720x720） */
    const uint8_t  *peak_alpha;     /**< V4 孤峰 8-bit 抗锯齿透明遮罩（color_w x color_h；v1/v2/v3 为 NULL） */
    uint16_t        color_w;        /**< 主纹理宽度（像素） */
    uint16_t        color_h;        /**< 主纹理高度（像素） */
    const uint8_t  *depth_map;      /**< v1/v2 8-bit 深度图缓冲区（V3/V4 为 NULL） */
    uint16_t        depth_w;        /**< 深度图宽度（像素；V3/V4 为 0） */
    uint16_t        depth_h;        /**< 深度图高度（像素；V3/V4 为 0） */
    const uint8_t  *cloud_alpha;    /**< 8-bit 横向无缝云雾遮罩（V3/V4 为 512x220） */
    const uint16_t *cloud_rgb565;   /**< 独立云海 RGB565 大端色图（cloud_w x cloud_h，v1 可为 NULL） */
    uint16_t        cloud_w;        /**< 云雾图层宽度（像素） */
    uint16_t        cloud_h;        /**< 云雾图层高度（像素） */
    uint16_t        peak_x;         /**< 主峰顶在主纹理中的 X 坐标（推镜目标锚点） */
    uint16_t        peak_y;         /**< 主峰顶在主纹理中的 Y 坐标（推镜目标锚点） */
    bool            from_flash;     /**< true=从 Flash assets 分区校验加载，false=程序化兜底生成 */
    /* ---- V3/V4 Multi-Plane 多平面字段 ---- */
    const uint16_t *fg_rgb565;      /**< V3/V4 近景层 RGB565 大端色图（fg_w x fg_h；v1/v2 为 NULL） */
    const uint8_t  *fg_alpha;       /**< V3/V4 近景层 8-bit 抗锯齿 Alpha 遮罩（fg_w x fg_h；v1/v2 为 NULL） */
    uint16_t        fg_w;           /**< 近景图层宽度（像素，默认 460） */
    uint16_t        fg_h;           /**< 近景图层高度（像素，V4 默认 160，V3 默认 280） */
    int16_t         fg_y_offset;    /**< 近景图在 460x460 全景坐标系中的起始 Y（V4 默认 300，V3 默认 180） */
    int16_t         cloud_y_offset; /**< 中景云海在 360 屏零倾角下的基准起始 Y（V4 默认 144，V3 默认 136） */
    uint16_t        peak_sky_row;   /**< 远景 720 原画纯天空/透明顶界安全行 */
    uint8_t         format_version; /**< 已加载资产协议版本（1 / 2 / 3 / 4） */
} everest_assets_t;

#ifdef __cplusplus
}
#endif
