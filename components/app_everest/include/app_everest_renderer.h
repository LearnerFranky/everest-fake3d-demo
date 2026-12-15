/**
 * @file app_everest_renderer.h
 * @brief 珠峰 V3 Multi-Plane 暗黑镜头深筒与三层实拍流云双核渲染引擎接口
 *
 * 【所属分层】App（应用表现层，components/app_everest）
 * 【核心职责】
 *   零 LVGL / 图形库依赖，直接将驻留于 PSRAM 的珠峰 EVST v3（兼容 v1/v2 优雅降级）
 *   多平面实拍摄影资产以 1:1 满解析度、0 格栅、1x1 逐像素精度光栅化至 360x360 RGB565 大端帧缓冲：
 *   1. 满圆屏暗黑镜头深筒（Lens Barrel Baffle）：
 *      - 最外缘 R=180 平滑沉入接近纯黑 #030508 无缝融入屏幕物理黑框（0 发白亮银圈）；
 *      - 3 道低调偏心消光阶梯暗环（R0=148@z=1.00、R2=160@z=0.66、R1=170@z=0.34），色调严控于
 *        #04060A -> #121721 -> 顶微枪灰 #252E3E，配 4x4 Bayer 有序抖动彻底 0 色带、0 格栅；
 *   2. 5 层真 3D 穿插刚体合成（±15° 满行程 eye=±28px，极速跟手零滞后）：
 *      - 远景哈苏珠峰日照金山（z=0.78，全景 480x480 1:1 顺序直拷、推镜 720x720 1:1 零 bswap，
 *        自动区分高空天际线，保证上方高空完整呈现 3 道消光暗环且山脚扎根 R2=160 绝无黑缝）；
 *      - 中景横向 512px 无缝实拍流云（z=0.50，16~40 px/s 肉眼清晰飘动并实时响应风速风向，
 *        裁于 R1=170 筒壁内并带径向平滑羽化消散）；
 *      - 近景昆布冰川 V 型峡谷（z=0.24，挡于后方全部消光暗环与流云之前，透明零开销跳过、
 *        实心零 bswap 直覆，谷底叠 ~18% 实时同源流动暖白轻雾柔化衔接前后光影）；
 *   3. 电影级 1.25s 穿筒推镜与山顶毛玻璃气象 HUD：
 *      - 点击后近景峡谷向下方两侧退场、3 层镜头暗环向外退隐、镜头穿云直抵 720x720 1:1 珠峰金顶
 *        `(peak_x, peak_y-36)`，上方深海午夜蓝高空淡入带 1px 细腻玻璃描边的 Open-Meteo 气象卡片。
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
 * @brief 初始化珠峰 V3 Multi-Plane 暗黑镜头深筒渲染引擎并启动双核辅助渲染任务
 *
 * 预计算圆屏弦表、外缘纯黑收边弦表、1024 项高精度平方根表、512 极角快速反三角表、
 * 暗黑镜头消光筒壁亮度表、谷底轻雾包络表、夜间月夜色温表与 HUD 圆角表；在 PSRAM 生成
 * 480x480 精确 3:2 滤波远景高清图（零内部 SRAM 深度/云缓存，进一步释放内部堆余量）及
 * 512x220 预展开日间云色表，扫描远景天际线与近景有效行，并启动对端核心渲染任务。
 *
 * @note
 *   - 建议在主渲染循环所在的核心上调用本函数，以便自动获得跨核双核并行加速；
 *   - 原生支持 EVST v3 五段多平面资产（`depth_map == NULL` 合法），并兼容 v1/v2 优雅降级。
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
 * @brief 切换镜头目标模式（全景 3D 暗黑镜头橱窗 <-> 穿筒山顶气象特写）
 *
 * 点击屏幕时调用，原子翻转目标状态，以 1.25s Cubic Ease-In-Out 缓动将近景峡谷与 3 道
 * 暗黑镜头消光环平滑退隐、聚焦至 `(peak_x, peak_y - 36)` 并淡入毛玻璃气象 HUD；途中可无缝折返。
 *
 * @note 线程安全（无锁 C11 原子操作），可从任意任务调用。
 */
void everest_renderer_toggle_zoom(void);

/**
 * @brief 查询当前镜头目标是否处于山顶气象特写模式
 *
 * @note 线程安全（无锁 C11 原子操作）。返回目标模式而非实时插值进度。
 *
 * @return true 当前目标为山顶气象特写模式；false 当前目标为全景暗黑镜头橱窗模式
 */
bool everest_renderer_is_zoomed(void);

/**
 * @brief 渲染一帧 360x360 RGB565 大端图像到目标帧缓冲
 *
 * 内部以严格锁步（Lock-step）调度双核 4 行交错并行渲染远景珠峰、3 道偏心暗黑镜头消光暗环、
 * 实时流动实拍云海、近景 V 型冰川峡谷、谷底流动轻雾与外缘纯黑收边，合流后顺序叠加
 * 稀疏近景微雪粒子、山顶毛玻璃气象 HUD 与左下微弱 FPS 指示。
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
