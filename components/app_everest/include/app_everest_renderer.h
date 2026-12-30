/**
 * @file app_everest_renderer.h
 * @brief 珠峰 V4「球内微缩珠峰（Sphere Diorama）」双核渲染引擎接口
 *
 * 【所属分层】App（应用表现层，components/app_everest）
 * 【核心职责】
 *   零 LVGL / 图形库依赖，直接将驻留于 PSRAM 的珠峰 EVST v4 6 段多平面资产
 *   （兼容 EVST v3 优雅降级）以 1:1 满解析度、0 色带、0 格栅逐像素光栅化至
 *   360x360 RGB565 大端帧缓冲，实现「把珠峰装进喵伴玻璃球体内部」的立体沉浸效果：
 *   1. Layer 0 — 程序化午夜藏蓝球腔背板（z=1.00，R_BACK=142，0 PSRAM 访存）：
 *      深邃午夜藏蓝渐变 + 近边界投影 AO + 4x4 Bayer 有序抖动彻底 0 色带；
 *   2. Layer 1 — 连续光滑亚克力/玻璃球腔内壁（z∈[0,1]，R_BACK=142 → R_WALL_OUT=175.5）：
 *      单张 512 极角环宽表计算连续深度渐变、柔和冷灰蓝环境漫反射与两侧玻璃切向导光，
 *      并在内底圆 R_BACK 边缘 ±1.5px 勾勒极克制细腻冷蓝倒角高光线；
 *   3. Layer 2 — 独立抠像微缩珠峰孤峰（z=0.52，裁于球壳内口 R_INNER_CLIP=174.5）：
 *      PSRAM Premultiplied-Alpha 3:2 下采样至 480x480 双缓冲 + 4 像素块 32-bit Alpha 极速核；
 *      倾斜时实实在在地越过内底圆边缘、遮挡在光滑球腔内壁前方；推镜平滑过渡至 720x720 1:1 原画；
 *   4. Layer 3 — 缠绕山腰的蓬松暖粉白流云（z=0.38，裁于 R_CLOUD=173.5 并带 18px 宽柔羽化）：
 *      复用单流打包 `(raw_a<<16)|rgb565_le` 极速 1:1 渲染核，联动实时风速风向；
 *   5. Layer 4 — 极低矮球底暗蓝雪麓底座（z=0.25）：
 *      4 像素块极速近景核（顶部 80% 整行跳过），适配 EVST v4 460x160 (fg_y_offset=300)；
 *   6. Layer 5 — 最前景球面玻璃外壳（z=0.00）：
 *      R∈[173.0, 177.5] 细腻透明玻璃厚壁折光唇边 + R∈[177.5, 180.0] 柔边抗锯齿沉入 #030508，
 *      叠加顶弧极克制球面新月反光（最高 ~10%~12%），推镜时随球腔平滑隐退。
 * 【线程模型】
 *   - `everest_renderer_init()` 与 `everest_renderer_render_frame()` 须由同一主渲染线程顺序调用；
 *     引擎初始化时自动将常驻从核渲染任务（everest_ren_w）绑定至对端核心实现双核 4 行交错并行。
 *   - `everest_renderer_toggle_zoom()` 与 `everest_renderer_is_zoomed()` 基于 C11 原子操作，
 *     可从任意任务安全无锁调用。
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "everest_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 圆形屏幕渲染帧缓冲分辨率（像素，与 ST77916 1.85" 圆屏一一对应） */
#define EVEREST_RENDER_WIDTH   360
#define EVEREST_RENDER_HEIGHT  360

/**
 * @brief 初始化珠峰 V4「球内微缩珠峰」渲染引擎并启动双核辅助渲染任务
 *
 * 预计算圆屏弦表、玻璃唇边与沉黑弦表、1024 项高精度平方根表、512 极角快速反三角表、
 * 午夜藏蓝背板/光滑亚克力腔壁/玻璃唇边直出表、云海径向羽化表、夜间月夜色温表与 HUD 圆角表；
 * 在 PSRAM 生成 480x480 Premultiplied-Alpha 孤峰双缓冲（0 内部 SRAM 占用！）及
 * 512x220 单流打包流云表，预计算行剪枝区间，并启动对端核心常驻渲染任务。
 *
 * @note
 *   - 建议在主渲染循环所在的核心上调用本函数，以便自动获得跨核双核并行加速；
 *   - 原生支持 EVST v4 六段多平面资产（含 `peak_alpha`），并向下兼容 EVST v3（`peak_alpha == NULL`）。
 *
 * @param[in] assets 已由 svc_assets 加载至 PSRAM 的视觉资产结构体指针；
 *                   其内部像素指针在渲染引擎运行期间必须持续有效，不可提前释放。
 *
 * @return
 *   - ESP_OK              初始化成功（即使从核创建失败亦会安全降级为单核继续运行）
 *   - ESP_ERR_INVALID_ARG assets 为空，或主纹理指针为空、尺寸过小
 *   - ESP_ERR_NO_MEM      静态同步信号量创建失败
 */
esp_err_t everest_renderer_init(const everest_assets_t *assets);

/**
 * @brief 切换镜头目标模式（全景球内微缩珠峰 <-> 山顶特写气象 HUD）
 *
 * 点击屏幕时调用，原子翻转目标状态，以 1.25s Cubic Ease-In-Out 缓动将内底圆与球腔壁
 * 平滑扩张出屏、雪麓向下方沉退、聚焦至 720x720 1:1 珠峰金顶并在午夜蓝高空淡入毛玻璃 HUD；
 * 途中可无缝折返。
 *
 * @note 线程安全（无锁 C11 原子操作），可从任意任务调用。
 */
void everest_renderer_toggle_zoom(void);

/**
 * @brief 查询当前镜头目标是否处于山顶气象特写模式
 *
 * @note 线程安全（无锁 C11 原子操作）。返回目标模式而非实时插值进度。
 *
 * @return true 当前目标为山顶气象特写模式；false 当前目标为全景球内微缩珠峰模式
 */
bool everest_renderer_is_zoomed(void);

/**
 * @brief 渲染一帧 360x360 RGB565 大端图像到目标帧缓冲
 *
 * 内部以严格锁步（Lock-step）调度双核 4 行交错并行渲染程序化午夜藏蓝背板、
 * 光滑球腔内壁与内底倒角高光线、独立抠像珠峰孤峰、暖粉白无缝流云、低矮球底雪麓
 * 以及外唇边玻璃折光与沉黑收边；合流后顺序叠加顶弧球面新月反光、稀疏微雪晶、
 * 山顶毛玻璃气象 HUD 与左下微弱 FPS 指示。
 *
 * @note 仅允许由主渲染线程单线程顺序调用，不可并发重入。
 *
 * @param[out] fb_rgb565_be 目标帧缓冲指针（容量 >= 360*360 个 uint16_t，RGB565 大端，推荐 64B 对齐）
 * @param[in]  pose         当前 IMU 姿态快照（±15° 满行程极速跟手；NULL/无效时轻柔呼吸微摆）
 * @param[in]  weather      当前气象快照（可为 NULL，此时自动使用内置珠峰高寒兜底参数）
 * @param[in]  dt_sec       距上一帧的时间间隔（秒），内部自动限幅至 [0.001, 0.100]
 * @param[in]  fps          当前实测帧率（Hz），用于左下圆弧微弱 FPS 指示
 */
void everest_renderer_render_frame(uint16_t *fb_rgb565_be,
                                   const imu_pose_t *pose,
                                   const everest_weather_t *weather,
                                   float dt_sec,
                                   float fps);

#ifdef __cplusplus
}
#endif
