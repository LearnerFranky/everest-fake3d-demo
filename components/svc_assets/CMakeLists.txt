# ==============================================================================
# 分层：Service 领域服务层 — 视觉资产加载与兜底生成服务
# 职责：解析校验 Flash assets 分区 EVST v1 二进制资产并搬运至 PSRAM；缺失时程序化生成兜底场景。
# 依赖：仅单向依赖 everest_common（数据结构）及 ESP-IDF 分区/ROM/PSRAM 基础组件，零硬件外设依赖。
# ==============================================================================

idf_component_register(
    SRCS
        "src/svc_assets.c"
    INCLUDE_DIRS
        "include"
    REQUIRES
        everest_common
        esp_common
    PRIV_REQUIRES
        esp_partition
        esp_rom
        esp_psram
        log
)
