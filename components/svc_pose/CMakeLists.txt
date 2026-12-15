# ==============================================================================
# 分层：Service 领域服务层 — 6 轴姿态解算服务
# 职责：100Hz 后台采样调度、开机零点与零偏标定、互补滤波与平滑限幅，输出线程安全姿态快照。
# 依赖：单向依赖 everest_common（数据结构）与 bsp_vocat_v1（原始 IMU 读取），零上层依赖。
# ==============================================================================

idf_component_register(
    SRCS
        "src/svc_pose.c"
    INCLUDE_DIRS
        "include"
    REQUIRES
        everest_common
        esp_common
    PRIV_REQUIRES
        bsp_vocat_v1
        esp_timer
        log
        freertos
)
