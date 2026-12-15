/**
 * @file svc_pose.c
 * @brief 6 轴姿态解算服务实现（200Hz 3D 单位重力矢量旋转融合 + 正交切平面零奇点投影）
 *
 * 【所属分层】Service（领域服务层 — components/svc_pose）
 * 【核心职责】
 *   与底层 IMU 芯片细节完全解耦，仅通过 bsp_imu 抽象接口按 200Hz（5ms）拉取 6 轴物理量，
 *   在传感器原生右手坐标系内用陀螺仪旋转融合 3D 单位重力（天顶）矢量，并投影至开机零点的
 *   正交切平面标架，为 V2 3D 深邃圆筒空间提供极速跟手、全握持姿态零奇点的视差倾角。
 *
 * 【第一性原理算法要点】
 *   1. 彻底消灭欧拉角奇点与陀螺/加计反号打架：
 *      - ESP-VoCat V1.0 的 BMI270 焊在 CoreBoard 背面（芯片 +Z 指向机身背面），且用户常将圆形机身
 *        平放、45° 斜靠或 90° 竖直立在桌面观看；传统平放欧拉公式在背面倒置（az<0）时会与陀螺仪
 *        反号打架，在竖持（az≈0）时会陷入 ±90° 极值盲区并丢失 Z 轴歪头响应；
 *      - 改在 BMI270 硅片原生右手坐标系中维护单位天顶矢量 u = a/|a|，严格按刚体运动学方程
 *        du/dt = -ω × u = u × ω 做二阶 Rodrigues 旋转预测并互补融合加速度计方向；因硅片内加计与
 *        陀螺共用同一右手系，无论贴在 PCB 正面还是背面、无论任意握持倾角，瞬态陀螺与稳态重力
 *        永远 100% 同号！
 *   2. 相对开机零点 u0 的正交切平面标架（eR, eU）与 S² 球面对数映射：
 *      - 将屏幕右向参考轴 sR 投影至 u0 的正交切平面得 eR（横躺 90° 极端姿态自动切换备用轴防除零），
 *        再由 eU = u0 × eR 自动构造严格右手正交切平面基；从平放到 45° 斜放到 90° 竖立，左右歪头与
 *        前后俯仰 360° 符号连续一致、无万向锁、无双轴畸变；
 *   3. 抗敲屏冲击门控 + 极低延迟响应：
 *      - 仅当 |a| ∈ [0.65g, 1.45g] 时才执行加速度计回正，避免手指点击屏幕瞬间的线性冲击引起画面抖动；
 *      - 200Hz 采样 + 互补权重 α=0.96（τ≈0.12s）+ 输出低通 β=0.62（群延迟 <6ms）+ 0.06° 软死区，
 *        达成“零滞后跟手 + 静止丝滑稳态”。
 * 【线程模型】
 *   - 写线程：Core 0 常驻后台任务 svc_pose（200Hz, PRIO 4, 4KB 栈）；
 *   - 读线程：任意任务调用 svc_pose_get() 经 portMUX 自旋锁拷贝 24B 快照，纳秒级无阻塞。
 */

#include "svc_pose.h"
#include "bsp_imu.h"

#include <math.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"

static const char *TAG = "svc_pose";

/* ============================================================================
 * 滤波与调度参数（V2 200Hz 极速跟手规格）
 * ============================================================================ */
#define SVC_POSE_TASK_PERIOD_MS         5       /* 200Hz 固定采样周期（FREERTOS_HZ=1000 精确 5 ticks） */
#define SVC_POSE_TASK_STACK_SIZE        4096
#define SVC_POSE_TASK_PRIORITY          4
#define SVC_POSE_TASK_CORE_ID           0       /* 绑定 Core 0，避免抢占 Core 1 渲染从核 */

#define SVC_POSE_RAD_TO_DEG             57.2957795f
#define SVC_POSE_DEG_TO_RAD             0.0174532925f

/* 互补滤波权重 α=0.96（200Hz 下 τ ≈ 0.12s：瞬态完全由陀螺仪 0 滞后主导，稳态无漂移） */
#define SVC_POSE_COMP_ALPHA             0.96f
/* 输出端一阶低通系数 β=0.62（200Hz 下群延迟 <6ms，滤除高频底噪同时保持极速跟手） */
#define SVC_POSE_OUTPUT_LPF_BETA        0.62f
/* 软死区：消除静止微抖，同时保持过零点连续无阶跃 */
#define SVC_POSE_DEADZONE_DEG           0.06f
/* 输出倾角限幅（渲染层 ±15° 满行程，±30° 留足平滑饱和动态余量） */
#define SVC_POSE_MAX_TILT_DEG           30.0f

/* 加速度计可信模长窗口：超出范围视为点击/甩动线加速度冲击，该拍跳过加计拉回 */
#define SVC_POSE_ACC_NORM_MIN_G         0.65f
#define SVC_POSE_ACC_NORM_MAX_G         1.45f

/* 开机静止零点与三轴陀螺静偏标定窗口（50 帧 @ 200Hz = 250ms） */
#define SVC_POSE_CALIB_SAMPLES          50
/* 标定静偏过滤门限与合理限幅（BMI270 出厂零偏 <3 dps，防开机晃动误标飞） */
#define SVC_POSE_CALIB_MAX_GYRO_DPS     30.0f
#define SVC_POSE_GYRO_BIAS_CLAMP_DPS    8.0f

/* 连续 I2C 读取失败达到 40 次（200ms @ 200Hz）后对外置 valid=false 并输出节流告警 */
#define SVC_POSE_MAX_CONSECUTIVE_ERRS   40

/* ============================================================================
 * 内部 3D 向量类型定义与屏幕物理三轴映射基
 *
 * 物理依据（ESP-VoCat V1.0 CoreBoard）：
 *   - 屏幕位于机身正面，BMI270 (U3) 焊在 CoreBoard 背面（面朝机身背面），
 *     故芯片 +Z 指向屏后，屏前法向 FRONT = (0, 0, -1)；
 *   - 绕 Y 轴翻贴 PCB 背面构成标准右手正交基（RIGHT × UP = FRONT）：
 *     屏幕正右方 RIGHT = (-1, 0, 0)，屏幕 12 点正上方 UP = (0, +1, 0)；
 *   - 开机标定日志会打印实测初始重力矢量 g0=(gx0, gy0, gz0)，若实机贴片存在平面内 90° 旋转，
 *     仅需调整下方 3 组常矢量（保持右手正交），无需触动融合与投影算法。
 * ============================================================================ */
typedef struct {
    float x;
    float y;
    float z;
} vec3_t;

#define SVC_POSE_SCREEN_RIGHT_AXIS      ((vec3_t){ -1.0f,  0.0f,  0.0f })
#define SVC_POSE_SCREEN_UP_AXIS         ((vec3_t){  0.0f,  1.0f,  0.0f })
#define SVC_POSE_SCREEN_FRONT_AXIS      ((vec3_t){  0.0f,  0.0f, -1.0f })

/* ============================================================================
 * 模块静态状态
 * ============================================================================ */

static TaskHandle_t  s_pose_task = NULL;
static bool          s_pose_inited = false;
static portMUX_TYPE  s_pose_lock = portMUX_INITIALIZER_UNLOCKED;
static imu_pose_t    s_pose = {0};
static volatile bool s_recenter_req = false;

/* ============================================================================
 * 数值与 3D 矢量辅助函数
 * ============================================================================ */
static inline float clampf(float v, float lo, float hi)
{
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

static inline float apply_soft_deadzone(float v, float dz)
{
    if (v > dz) {
        return v - dz;
    }
    if (v < -dz) {
        return v + dz;
    }
    return 0.0f;
}

static inline float vec3_dot(vec3_t a, vec3_t b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

static inline vec3_t vec3_cross(vec3_t a, vec3_t b)
{
    return (vec3_t){
        .x = a.y * b.z - a.z * b.y,
        .y = a.z * b.x - a.x * b.z,
        .z = a.x * b.y - a.y * b.x,
    };
}

static inline float vec3_norm(vec3_t v)
{
    return sqrtf(v.x * v.x + v.y * v.y + v.z * v.z);
}

static inline vec3_t vec3_normalize(vec3_t v, vec3_t fallback)
{
    const float n = vec3_norm(v);
    if (n < 1e-6f) {
        return fallback;
    }
    const float inv = 1.0f / n;
    return (vec3_t){ v.x * inv, v.y * inv, v.z * inv };
}

/**
 * @brief 在单位零点重力矢量 u0 处构造严格右手正交切平面基 (e_right, e_up)
 *
 * 几何原理：
 *   - 先将屏幕右向轴 sR 去除沿 u0 的平行分量，得到垂直于 u0 的屏幕横向切矢量 e_right；
 *     无论设备平放（u0≈FRONT）、45° 斜靠还是 90° 竖直正对人脸（u0≈UP），sR 与 u0 均近似垂直，
 *     投影模长接近 1，绝无奇点；仅在横躺 90° 极端姿态开机时退化切换至备用参考轴；
 *   - 再由 e_up = u0 × e_right 构造与 u0、e_right 均正交的俯仰切矢量，使绕屏幕左右轴的俯仰
 *     在平放/斜放/竖立 360° 全姿态下保持统一正负号与 1:1 线性灵敏度。
 */
static void build_tangent_basis(vec3_t u0, vec3_t *out_er, vec3_t *out_eu)
{
    const vec3_t refs[3] = {
        SVC_POSE_SCREEN_RIGHT_AXIS,
        SVC_POSE_SCREEN_FRONT_AXIS,
        SVC_POSE_SCREEN_UP_AXIS,
    };

    vec3_t er = SVC_POSE_SCREEN_RIGHT_AXIS;
    for (int i = 0; i < 3; i++) {
        const float proj = vec3_dot(refs[i], u0);
        const vec3_t cand = {
            refs[i].x - proj * u0.x,
            refs[i].y - proj * u0.y,
            refs[i].z - proj * u0.z,
        };
        const float n = vec3_norm(cand);
        if (n >= 0.25f) {
            const float inv = 1.0f / n;
            er = (vec3_t){ cand.x * inv, cand.y * inv, cand.z * inv };
            break;
        }
    }

    const vec3_t eu = vec3_normalize(vec3_cross(u0, er), SVC_POSE_SCREEN_UP_AXIS);
    *out_er = er;
    *out_eu = eu;
}

/* ============================================================================
 * 200Hz 后台 3D 重力矢量姿态解算任务
 * ============================================================================ */
static void svc_pose_task(void *arg)
{
    (void)arg;

    TickType_t last_wake = xTaskGetTickCount();
    int64_t last_ts_us = esp_timer_get_time();

    bool filter_seeded = false;
    vec3_t u_est   = SVC_POSE_SCREEN_FRONT_AXIS;
    vec3_t u_zero  = SVC_POSE_SCREEN_FRONT_AXIS;
    vec3_t e_right = SVC_POSE_SCREEN_RIGHT_AXIS;
    vec3_t e_up    = SVC_POSE_SCREEN_UP_AXIS;

    float out_pitch = 0.0f;
    float out_roll  = 0.0f;

    /* 开机 250ms 静止零点重力矢量与三轴陀螺仪静偏累加器 */
    int calib_count = 0;
    int calib_gyro_cnt = 0;
    vec3_t calib_acc_sum  = {0};
    vec3_t calib_gyro_sum = {0};
    vec3_t gyro_bias_dps  = {0};

    int err_streak = 0;

    while (true) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(SVC_POSE_TASK_PERIOD_MS));

        bsp_imu_raw_sample_t raw;
        if (bsp_imu_read_raw(&raw) != ESP_OK) {
            err_streak++;
            if (err_streak == SVC_POSE_MAX_CONSECUTIVE_ERRS) {
                ESP_LOGW(TAG, "IMU read error streak (%d); holding safe invalid pose", err_streak);
                portENTER_CRITICAL(&s_pose_lock);
                s_pose.valid = false;
                portEXIT_CRITICAL(&s_pose_lock);
            }
            continue;
        }

        if (err_streak >= SVC_POSE_MAX_CONSECUTIVE_ERRS) {
            ESP_LOGI(TAG, "IMU communication recovered");
        }
        err_streak = 0;

        /* 避免在 200Hz 晶振微偏导致未产出新样本时对旧陀螺仪数据重复积分 */
        if (!raw.data_ready) {
            continue;
        }

        /* 使用单调微秒时钟计算真实采样步长，并限幅防止偶发调度延迟引发积分跳变 */
        const int64_t now_us = esp_timer_get_time();
        float dt = (float)(now_us - last_ts_us) * 1e-6f;
        last_ts_us = now_us;
        dt = clampf(dt, 0.001f, 0.030f);

        const vec3_t acc = { raw.ax_g, raw.ay_g, raw.az_g };
        const float acc_norm = vec3_norm(acc);
        const bool acc_trusted = (acc_norm >= SVC_POSE_ACC_NORM_MIN_G) &&
                                 (acc_norm <= SVC_POSE_ACC_NORM_MAX_G);
        const vec3_t u_acc = (acc_norm > 1e-4f)
            ? (vec3_t){ acc.x / acc_norm, acc.y / acc_norm, acc.z / acc_norm }
            : u_est;

        if (!filter_seeded) {
            if (acc_norm < 0.2f) {
                continue;
            }
            u_est  = u_acc;
            u_zero = u_acc;
            build_tangent_basis(u_zero, &e_right, &e_up);
            filter_seeded = true;
        } else {
            /*
             * 1. 陀螺仪 3D 旋转预测（硅片原生右手系，du/dt = u × ω）：
             *    采用二阶 Rodrigues 展开（200Hz 下单步转角 <0.044 rad，截断误差 <1.3e-5），
             *    随后归一化严格保持单位球面约束，无需昂贵三角函数。
             */
            const float rad_dt = SVC_POSE_DEG_TO_RAD * dt;
            const vec3_t theta = {
                (raw.gx_dps - gyro_bias_dps.x) * rad_dt,
                (raw.gy_dps - gyro_bias_dps.y) * rad_dt,
                (raw.gz_dps - gyro_bias_dps.z) * rad_dt,
            };
            const vec3_t d1 = vec3_cross(u_est, theta);
            const vec3_t d2 = vec3_cross(d1, theta);
            const vec3_t u_pred = vec3_normalize((vec3_t){
                u_est.x + d1.x + 0.5f * d2.x,
                u_est.y + d1.y + 0.5f * d2.y,
                u_est.z + d1.z + 0.5f * d2.z,
            }, u_est);

            /* 2. 加速度计抗冲击门控互补融合：稳态拉回消除积分漂移，敲屏冲击时纯陀螺保稳 */
            if (acc_trusted) {
                const float a = SVC_POSE_COMP_ALPHA;
                const float b = 1.0f - a;
                u_est = vec3_normalize((vec3_t){
                    a * u_pred.x + b * u_acc.x,
                    a * u_pred.y + b * u_acc.y,
                    a * u_pred.z + b * u_acc.z,
                }, u_pred);
            } else {
                u_est = u_pred;
            }
        }

        /* 开机前 250ms（50 帧 @ 200Hz）矢量均值锁定初始握持零点与三轴陀螺静偏 */
        if (calib_count < SVC_POSE_CALIB_SAMPLES) {
            if (acc_trusted) {
                calib_acc_sum.x += acc.x;
                calib_acc_sum.y += acc.y;
                calib_acc_sum.z += acc.z;
            }
            if (fabsf(raw.gx_dps) < SVC_POSE_CALIB_MAX_GYRO_DPS &&
                fabsf(raw.gy_dps) < SVC_POSE_CALIB_MAX_GYRO_DPS &&
                fabsf(raw.gz_dps) < SVC_POSE_CALIB_MAX_GYRO_DPS) {
                calib_gyro_sum.x += raw.gx_dps;
                calib_gyro_sum.y += raw.gy_dps;
                calib_gyro_sum.z += raw.gz_dps;
                calib_gyro_cnt++;
            }
            calib_count++;

            if (vec3_norm(calib_acc_sum) > 0.2f) {
                u_zero = vec3_normalize(calib_acc_sum, u_est);
                build_tangent_basis(u_zero, &e_right, &e_up);
            }
            if (calib_gyro_cnt > 0) {
                const float inv_g = 1.0f / (float)calib_gyro_cnt;
                gyro_bias_dps.x = clampf(calib_gyro_sum.x * inv_g, -SVC_POSE_GYRO_BIAS_CLAMP_DPS, SVC_POSE_GYRO_BIAS_CLAMP_DPS);
                gyro_bias_dps.y = clampf(calib_gyro_sum.y * inv_g, -SVC_POSE_GYRO_BIAS_CLAMP_DPS, SVC_POSE_GYRO_BIAS_CLAMP_DPS);
                gyro_bias_dps.z = clampf(calib_gyro_sum.z * inv_g, -SVC_POSE_GYRO_BIAS_CLAMP_DPS, SVC_POSE_GYRO_BIAS_CLAMP_DPS);
            }

            if (calib_count == SVC_POSE_CALIB_SAMPLES) {
                u_est     = u_zero;
                out_pitch = 0.0f;
                out_roll  = 0.0f;
                ESP_LOGI(TAG,
                         "Neutral zero-ref locked (200Hz): g0=(%.3f, %.3f, %.3f) | "
                         "eR=(%.2f, %.2f, %.2f) eU=(%.2f, %.2f, %.2f) | "
                         "gyro_bias=(%.2f, %.2f, %.2f) dps",
                         u_zero.x, u_zero.y, u_zero.z,
                         e_right.x, e_right.y, e_right.z,
                         e_up.x, e_up.y, e_up.z,
                         gyro_bias_dps.x, gyro_bias_dps.y, gyro_bias_dps.z);
            }
        }

        /* 响应外部重归零请求：将当前 3D 重力矢量设为新零点并重建正交切平面基 */
        if (s_recenter_req) {
            s_recenter_req = false;
            u_zero = u_est;
            build_tangent_basis(u_zero, &e_right, &e_up);
            out_pitch = 0.0f;
            out_roll  = 0.0f;
        }

        /*
         * 3. 单位球面 S² 对数映射（相对 u0 的等距保角投影）：
         *    - 设备向右倾/向右歪头时，天顶矢量 u 偏向屏幕左侧(-e_right)，取负号使 roll_deg > 0；
         *    - 屏幕顶部向观察者抬起/前倾时，u 偏向 +e_up，使 pitch_deg > 0；
         *    - 按真实 3D 球面夹角 θ = atan2(r_perp, p_0) 等比放大切向分量，避免大角度 sin 压扁与两轴耦合。
         */
        const float p_r    = -vec3_dot(u_est, e_right);
        const float p_u    =  vec3_dot(u_est, e_up);
        const float p_0    =  vec3_dot(u_est, u_zero);
        const float r_perp = sqrtf(p_r * p_r + p_u * p_u);
        const float scale  = (r_perp > 1e-5f)
            ? ((atan2f(r_perp, p_0) / r_perp) * SVC_POSE_RAD_TO_DEG)
            : SVC_POSE_RAD_TO_DEG;

        float rel_roll  = clampf(p_r * scale, -SVC_POSE_MAX_TILT_DEG, SVC_POSE_MAX_TILT_DEG);
        float rel_pitch = clampf(p_u * scale, -SVC_POSE_MAX_TILT_DEG, SVC_POSE_MAX_TILT_DEG);

        rel_roll  = apply_soft_deadzone(rel_roll,  SVC_POSE_DEADZONE_DEG);
        rel_pitch = apply_soft_deadzone(rel_pitch, SVC_POSE_DEADZONE_DEG);

        /* 输出端高速一阶低通（β=0.62 @ 200Hz，滞后 <6ms），兼具极速跟手与微抖滤除 */
        out_roll  += SVC_POSE_OUTPUT_LPF_BETA * (rel_roll  - out_roll);
        out_pitch += SVC_POSE_OUTPUT_LPF_BETA * (rel_pitch - out_pitch);

        portENTER_CRITICAL(&s_pose_lock);
        s_pose.pitch_deg = clampf(out_pitch, -SVC_POSE_MAX_TILT_DEG, SVC_POSE_MAX_TILT_DEG);
        s_pose.roll_deg  = clampf(out_roll,  -SVC_POSE_MAX_TILT_DEG, SVC_POSE_MAX_TILT_DEG);
        s_pose.accel_x   = raw.ax_g;
        s_pose.accel_y   = raw.ay_g;
        s_pose.accel_z   = raw.az_g;
        s_pose.valid     = true;
        portEXIT_CRITICAL(&s_pose_lock);
    }
}

/* ============================================================================
 * 对外 API 实现
 * ============================================================================ */
esp_err_t svc_pose_init(void)
{
    if (s_pose_inited) {
        return ESP_OK;
    }

    esp_err_t err = bsp_imu_init();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "BSP IMU init failed (%s); pose service stays in safe fallback mode",
                 esp_err_to_name(err));
        return err;
    }

    BaseType_t ok = xTaskCreatePinnedToCore(
        svc_pose_task,
        "svc_pose",
        SVC_POSE_TASK_STACK_SIZE,
        NULL,
        SVC_POSE_TASK_PRIORITY,
        &s_pose_task,
        SVC_POSE_TASK_CORE_ID
    );
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "Failed to create svc_pose task");
        return ESP_ERR_NO_MEM;
    }

    s_pose_inited = true;
    ESP_LOGI(TAG, "Pose service started (200Hz 3D gravity-vector fusion on Core %d)", SVC_POSE_TASK_CORE_ID);
    return ESP_OK;
}

void svc_pose_get(imu_pose_t *out)
{
    if (out == NULL) {
        return;
    }
    portENTER_CRITICAL(&s_pose_lock);
    *out = s_pose;
    portEXIT_CRITICAL(&s_pose_lock);
}

void svc_pose_recenter(void)
{
    s_recenter_req = true;
}
