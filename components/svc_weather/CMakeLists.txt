# ==============================================================================
# 分层：Service 领域服务层 — 珠峰实时气象与 Wi-Fi STA 后台服务
# 职责：Wi-Fi 异步连接与退避重连、Open-Meteo 8848m HTTPS 拉取解析、离线 DEMO 兜底与线程安全快照。
# 依赖：仅公开依赖 everest_common/esp_common，网络栈与 cJSON（通过 idf_component.yml 注入）私有封装。
# ==============================================================================

idf_component_register(
    SRCS
        "src/svc_weather.c"
    INCLUDE_DIRS
        "include"
    REQUIRES
        everest_common
        esp_common
    PRIV_REQUIRES
        esp_wifi
        esp_netif
        esp_event
        esp_http_client
        esp-tls
        mbedtls
        esp_timer
        heap
        freertos
        log
)
