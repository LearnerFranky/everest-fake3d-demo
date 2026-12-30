# ==============================================================================
# 分层：App 应用编排与表现层 — 珠峰 2.5D 水晶球视差演示应用
# 职责：
#   - app_everest.c          ：装配 BSP 与各 Service，管理 PSRAM 帧缓冲、触摸交互、主渲染循环与遥测；
#   - app_everest_renderer.c ：双核纯定点 2.5D 水晶球体五重光学渲染与山顶毛玻璃气象 HUD 引擎。
# 依赖：严格单向向下依赖 bsp_vocat_v1 / svc_pose / svc_assets / svc_weather / everest_common。
# ==============================================================================

idf_component_register(
    SRCS
        "src/app_everest.c"
        "src/app_everest_renderer.c"
    INCLUDE_DIRS
        "include"
    REQUIRES
        everest_common
        esp_common
    PRIV_REQUIRES
        bsp_vocat_v1
        svc_pose
        svc_assets
        svc_weather
        esp_timer
        esp_psram
        heap
        freertos
        log
)

if(EVEREST_EMU)
    target_sources(${COMPONENT_LIB} PRIVATE "../../tools/esp-emulator/offload.c")
    target_link_options(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=everest_renderer_render_frame")
endif()
