/**
 * @file svc_weather.c
 * @brief 珠峰山顶实时气象与 Wi-Fi STA 后台服务实现（SERVICE 服务层）
 *
 * 【所属分层】SERVICE（服务层：`components/svc_weather`）
 * 【核心设计说明】
 *   1. 零阻塞渲染架构：
 *      TLS 握手与 HTTPS 请求耗时可达数秒，因此全部隔离在绑定于 Core 1 的低优先级后台任务
 *      （`svc_weather`，PRIO 2，栈 8KB）中执行：
 *      - 优先级（PRIO 2）低于 Core 1 渲染从核（PRIO 5），绝不干扰 30~34 FPS 渲染热段；
 *      - 避开 Core 0（承载主渲染循环、Wi-Fi/LwIP 与 100Hz IMU），充分利用主核推屏期间
 *        Core 1 的空闲窗口快速完成 TLS/HTTPS 交互，同时彻底避免饿死 `IDLE0` 触发看门狗；
 *      - 渲染主循环通过 `portMUX_TYPE` 自旋锁读取气象快照，不会因互斥锁优先级反转而掉帧。
 *   2. 断网退避重连状态机：
 *      不在 `WIFI_EVENT_STA_DISCONNECTED` 回调里直接紧循环调用 `esp_wifi_connect()`，
 *      以免路由器关机或密码错误时引发事件环路刷屏与射频抖动；而是通过 EventGroup 唤醒后台任务，
 *      按“前 3 次间隔 5s，之后每 30s”退避重连，全程不重启、不阻塞，且保留已有缓存/DEMO 数据。
 *   3. 32 位平台 64 位时间戳原子保护：
 *      ESP32-S3（Xtensa LX7）为 32 位 CPU，`int64_t` 跨任务读写存在高低字撕裂风险，
 *      因此 `s_last_success_us` 与 `s_last_attempt_us` 与 `s_weather` 统一纳入同一自旋锁保护。
 */

#include "svc_weather.h"

#include <inttypes.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "cJSON.h"
#include "esp_event.h"
#include "esp_heap_caps.h"
#include "esp_http_client.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_tls.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/task.h"
#include "mbedtls/ssl.h"
#include "mbedtls/x509.h"
#include "mbedtls/x509_crt.h"
#include "sdkconfig.h"

static const char *TAG = "svc_weather";

/*
 * Open-Meteo 公开气象端点（无需 API Key）：
 * 显式指定珠峰坐标（27.9881°N, 86.9250°E）及 elevation=8848，
 * 使 Open-Meteo 按 8848 米高空大气压层递减率推算顶峰真实温度与西风急流风速。
 */
static const char *OPEN_METEO_URL =
    "https://api.open-meteo.com/v1/forecast"
    "?latitude=27.9881&longitude=86.9250&elevation=8848"
    "&current=temperature_2m,apparent_temperature,relative_humidity_2m,"
    "is_day,snowfall,weather_code,cloud_cover,"
    "wind_speed_10m,wind_direction_10m,wind_gusts_10m"
    "&timezone=Asia%2FShanghai";

/*
 * Let's Encrypt / ISRG 官方完整根证书链（ISRG Root X1 有效至 2035-06-04 + ISRG Root X2 有效至 2040-09-17），
 * 提取自 ESP-IDF 内置 Mozilla NSS 根证书库 cacrt_all.pem。
 *
 * 为什么采用原生 cert_pem（ca_chain）而非 esp_crt_bundle：
 *   api.open-meteo.com 下发 4 层交叉签名链（叶子 -> Let's Encrypt YE2 -> ISRG Root YE -> ISRG Root X2 [by X1]），
 *   ESP-IDF 6.1 的 esp_crt_bundle 合成根回调路径在该交叉链下存在握手失败(-0x2700)；
 *   通过 mbedTLS 原生 ca_chain 加载完整 X1+X2 根证书，可在绝不降低验签严格度的前提下稳定验证完整证书链与域名。
 */
static const char s_isrg_root_pem_bundle[] =
    /* ISRG Root X1 (RSA 4096, Valid until 2035-06-04) */
    "-----BEGIN CERTIFICATE-----\n"
    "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\n"
    "m+kXQ99b21/+jh5Xos1AnX5iItreGCc=\n"
    "-----END CERTIFICATE-----\n"
    /* ISRG Root X2 (ECDSA P-384, Valid until 2040-09-17) */
    "-----BEGIN CERTIFICATE-----\n"
    "MIICGzCCAaGgAwIBAgIQQdKd0XLq7qeAwSxs6S+HUjAKBggqhkjOPQQDAzBPMQswCQYDVQQGEwJV\n"
    "UzEpMCcGA1UEChMgSW50ZXJuZXQgU2VjdXJpdHkgUmVzZWFyY2ggR3JvdXAxFTATBgNVBAMTDElT\n"
    "UkcgUm9vdCBYMjAeFw0yMDA5MDQwMDAwMDBaFw00MDA5MTcxNjAwMDBaME8xCzAJBgNVBAYTAlVT\n"
    "MSkwJwYDVQQKEyBJbnRlcm5ldCBTZWN1cml0eSBSZXNlYXJjaCBHcm91cDEVMBMGA1UEAxMMSVNS\n"
    "RyBSb290IFgyMHYwEAYHKoZIzj0CAQYFK4EEACIDYgAEzZvVn4CDCuwJSvMWSj5cz3es3mcFDR0H\n"
    "ttwW+1qLFNvicWDEukWVEYmO6gbf9yoWHKS5xcUy4APgHoIYOIvXRdgKam7mAHf7AlF9ItgKbppb\n"
    "d9/w+kHsOdx1ymgHDB/qo0IwQDAOBgNVHQ8BAf8EBAMCAQYwDwYDVR0TAQH/BAUwAwEB/zAdBgNV\n"
    "HQ4EFgQUfEKWrt5LSDv6kviejM9ti6lyN5UwCgYIKoZIzj0EAwMDaAAwZQIwe3lORlCEwkSHRhtF\n"
    "cP9Ymd70/aTSVaYgLXTWNLxBo1BfASdWtL4ndQavEi51mI38AjEAi/V3bNTIZargCyzuFJ0nN6T5\n"
    "U6VR5CmD1/iQMVtCnwr1/q4AaOeMSQ+2b1tbFfLn\n"
    "-----END CERTIFICATE-----\n";

#ifdef CONFIG_EVEREST_WEATHER_REFRESH_MIN
#define WEATHER_REFRESH_PERIOD_US       ((int64_t)CONFIG_EVEREST_WEATHER_REFRESH_MIN * 60LL * 1000LL * 1000LL)
#else
#define WEATHER_REFRESH_PERIOD_US       (600LL * 1000LL * 1000LL)  /* 默认 10 分钟定时刷新 */
#endif

/* 刷新节流、重试退避与后台任务资源配置 */
#define WEATHER_MANUAL_COOLDOWN_US      (60LL * 1000LL * 1000LL)   /* 手动推镜触发刷新最小间隔 60s */
#define WEATHER_RETRY_FAIL_US           (60LL * 1000LL * 1000LL)   /* HTTP/TLS 失败后冷却 60s 再试 */
#define WEATHER_HTTP_TIMEOUT_MS         10000                      /* 单次 HTTPS 请求超时 10s */
#define WEATHER_HTTP_RESP_BUF_SIZE      4096                       /* 实测响应 ~650B，4KB 留足余量 */
#define WEATHER_TASK_STACK_SIZE         8192                       /* mbedTLS + crt_bundle + cJSON 安全栈深 */
#define WEATHER_TASK_PRIO               2                          /* 低优先级，低于双核渲染(5)与 IMU(4) */
#define WEATHER_TASK_CORE               1                          /* 绑定 Core 1，利用主核 flush 空隙快速完成 TLS 且不饿死 IDLE0 */

/* 后台状态机事件组位定义 */
#define EVT_WIFI_GOT_IP                 BIT0  /* DHCP 获取 IP 成功，立即发起首次拉取 */
#define EVT_WIFI_DISCONNECTED           BIT1  /* STA 断线，交由后台任务做退避重连 */
#define EVT_REFRESH_REQ                 BIT2  /* 上层点击推镜发起的异步刷新请求 */

/* ============================================================================
 * 模块内部状态（跨核共享字段统一由自旋锁 s_weather_mux 保护）
 * ============================================================================ */

static portMUX_TYPE s_weather_mux = portMUX_INITIALIZER_UNLOCKED;

/* 默认内置珠峰顶峰演示气象：典型西风急流(275°) + 轻微吹雪(WMO 71)，离线时粒子与 HUD 亦有层次感 */
static everest_weather_t s_weather = {
    .temp_c = -24.5f,
    .apparent_temp_c = -38.2f,
    .wind_speed_kmh = 42.0f,
    .wind_gusts_kmh = 64.0f,
    .wind_dir_deg = 275.0f,
    .snowfall_cm = 0.25f,
    .humidity_pct = 58,
    .cloud_cover_pct = 35,
    .weather_code = 71,
    .is_day = true,
    .is_live = false,
    .updated_str = "DEMO",
};

/* 受 s_weather_mux 保护的 64 位单调微秒时间戳（防止 32 位架构跨核读写撕裂） */
static int64_t s_last_success_us = 0;
static int64_t s_last_attempt_us = 0;

static EventGroupHandle_t s_evt_group = NULL;
static volatile bool s_started = false;
static volatile bool s_online_enabled = false;
static volatile bool s_wifi_connected = false;
static volatile bool s_wifi_needs_reconnect = false;

/* 持久化解析后的 ISRG Root X1 + X2 根证书链（仅由单线程 weather_worker_task 懒加载一次） */
static mbedtls_x509_crt s_isrg_ca;
static bool s_isrg_ca_loaded = false;

/** HTTP 响应体接收缓冲上下文（支持分片 / chunked 增量拼接） */
typedef struct {
    char *data;
    size_t len;
    size_t cap;
    bool overflow;
} http_resp_buf_t;

/* ============================================================================
 * 内部辅助函数
 * ============================================================================ */

static void get_timestamps_us(int64_t *last_success, int64_t *last_attempt)
{
    portENTER_CRITICAL(&s_weather_mux);
    if (last_success != NULL) {
        *last_success = s_last_success_us;
    }
    if (last_attempt != NULL) {
        *last_attempt = s_last_attempt_us;
    }
    portEXIT_CRITICAL(&s_weather_mux);
}

static float clamp_f(float v, float lo, float hi)
{
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

static uint8_t clamp_u8(double v, int lo, int hi)
{
    int iv = (int)llround(v);
    if (iv < lo) {
        iv = lo;
    }
    if (iv > hi) {
        iv = hi;
    }
    return (uint8_t)iv;
}

/** 安全字符串拷贝：保证目标缓冲永不越界、始终以 '\0' 结尾，且避免 strncpy 截断告警 */
static void copy_cstr(char *dst, size_t dst_sz, const char *src)
{
    if (dst == NULL || dst_sz == 0) {
        return;
    }
    if (src == NULL) {
        dst[0] = '\0';
        return;
    }
    size_t i = 0;
    while (i + 1 < dst_sz && src[i] != '\0') {
        dst[i] = src[i];
        i++;
    }
    dst[i] = '\0';
}

static void init_demo_weather(void)
{
    everest_weather_t demo = {
        .temp_c = -24.5f,
        .apparent_temp_c = -38.2f,
        .wind_speed_kmh = 42.0f,
        .wind_gusts_kmh = 64.0f,
        .wind_dir_deg = 275.0f,
        .snowfall_cm = 0.25f,
        .humidity_pct = 58,
        .cloud_cover_pct = 35,
        .weather_code = 71,
        .is_day = true,
        .is_live = false,
        .updated_str = "DEMO",
    };
    portENTER_CRITICAL(&s_weather_mux);
    s_weather = demo;
    portEXIT_CRITICAL(&s_weather_mux);
}

/* ============================================================================
 * Open-Meteo HTTPS 拉取与 cJSON 解析
 * ============================================================================ */

/**
 * @brief mbedTLS 逐级 X.509 证书链校验观察回调（只读诊断，绝不篡改 *flags）
 *
 * 原因：TLS 1.2 握手失败时 `ssl->session` 尚未提交，`esp_tls` 内部 `mbedtls_ssl_get_peer_cert()`
 * 返回 NULL 导致跳过验签详情采集。通过本回调直接观测每一级服务器证书的 Subject、Issuer、
 * 公钥类型及精确 verify flags 明文，可在任何证书异常时一次性准确定位根因，同时保持 100% 严格验签。
 */
static int everest_tls_verify_cb(void *data, mbedtls_x509_crt *crt, int depth, uint32_t *flags)
{
    (void)data;
    char subj[128] = {0};
    char iss[128] = {0};
    const uint32_t flg = (flags != NULL) ? *flags : 0U;

    if (crt != NULL) {
        if (mbedtls_x509_dn_gets(subj, sizeof(subj), &crt->subject) < 0) {
            copy_cstr(subj, sizeof(subj), "<dn_err>");
        }
        if (mbedtls_x509_dn_gets(iss, sizeof(iss), &crt->issuer) < 0) {
            copy_cstr(iss, sizeof(iss), "<dn_err>");
        }
        const char *pk_str = mbedtls_x509_pk_type_as_string(&crt->pk);
        if (flg != 0U) {
            ESP_LOGE(TAG,
                     "[TLS verify] depth=%d flags=0x%08" PRIx32 " pk=%s | subj=[%s] | iss=[%s]",
                     depth, flg, pk_str ? pk_str : "?", subj, iss);
#if !defined(CONFIG_MBEDTLS_X509_REMOVE_INFO)
            char vrfy_buf[256] = {0};
            if (mbedtls_x509_crt_verify_info(vrfy_buf, sizeof(vrfy_buf), "  ", flg) > 0) {
                ESP_LOGE(TAG, "[TLS verify] depth=%d 明文原因:\n%s", depth, vrfy_buf);
            }
#endif
        } else {
            ESP_LOGI(TAG,
                     "[TLS verify] depth=%d OK (flags=0x0) pk=%s | subj=[%s] | iss=[%s]",
                     depth, pk_str ? pk_str : "?", subj, iss);
        }
    }

    /* 逐级证书验签间短暂让权 1 tick，确保高开销 ECDSA/RSA 链验签时 IDLE1 看门狗亦可及时喂狗 */
    vTaskDelay(1);

    /* 严格保留 mbedTLS 原始 *flags，绝不跳过或弱化任何验签检查 */
    return 0;
}

/**
 * @brief 自定义 esp_tls 证书挂载钩子（复用 crt_bundle_attach 扩展点）
 *
 * 将内嵌的完整 ISRG Root X1 + X2 PEM 一次性解析到静态 `s_isrg_ca`，挂载为 mbedTLS 原生
 * `ca_chain` 并绑定只读观察回调 `everest_tls_verify_cb`。因为 `esp_tls` 走 `crt_bundle_attach`
 * 分支时不接管 `tls->cacert_ptr`，静态 `s_isrg_ca` 不会被 `esp_mbedtls_cleanup()` 误释放。
 */
static esp_err_t everest_tls_attach(void *conf)
{
    mbedtls_ssl_config *ssl_conf = (mbedtls_ssl_config *)conf;
    if (ssl_conf == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    if (!s_isrg_ca_loaded) {
        mbedtls_x509_crt_init(&s_isrg_ca);
        int parse_ret = mbedtls_x509_crt_parse(
            &s_isrg_ca,
            (const unsigned char *)s_isrg_root_pem_bundle,
            sizeof(s_isrg_root_pem_bundle));

        int cert_cnt = 0;
        for (const mbedtls_x509_crt *c = &s_isrg_ca; c != NULL && c->raw.len > 0; c = c->next) {
            char ca_subj[128] = {0};
            if (mbedtls_x509_dn_gets(ca_subj, sizeof(ca_subj), &c->subject) < 0) {
                copy_cstr(ca_subj, sizeof(ca_subj), "<dn_err>");
            }
            const char *pk_str = mbedtls_x509_pk_type_as_string(&c->pk);
            ESP_LOGI(TAG, "[TLS CA #%d] pk=%s | subj=[%s]", cert_cnt, pk_str ? pk_str : "?", ca_subj);
            cert_cnt++;
        }

        if (parse_ret != 0 || cert_cnt == 0) {
            ESP_LOGE(TAG, "ISRG Root CA 解析异常: parse_ret=%d (-0x%04x), parsed_count=%d",
                     parse_ret,
                     (unsigned)(parse_ret < 0 ? -parse_ret : parse_ret),
                     cert_cnt);
            if (parse_ret < 0 || cert_cnt == 0) {
                mbedtls_x509_crt_free(&s_isrg_ca);
                return ESP_FAIL;
            }
        } else {
            ESP_LOGI(TAG, "ISRG Root CA 链加载完成: parse_ret=0, count=%d", cert_cnt);
        }
        s_isrg_ca_loaded = true;
    }

    mbedtls_ssl_conf_authmode(ssl_conf, MBEDTLS_SSL_VERIFY_REQUIRED);
    mbedtls_ssl_conf_ca_chain(ssl_conf, &s_isrg_ca, NULL);
    mbedtls_ssl_conf_verify(ssl_conf, everest_tls_verify_cb, NULL);
    return ESP_OK;
}

static esp_err_t http_event_handler(esp_http_client_event_t *evt)
{
    http_resp_buf_t *rb = (http_resp_buf_t *)evt->user_data;

    if (evt->event_id == HTTP_EVENT_ERROR) {
        if (evt->data != NULL) {
            int tls_stack_err = 0;
            int tls_cert_flags = 0;
            esp_err_t tls_last_err = esp_tls_get_and_clear_last_error(
                (esp_tls_error_handle_t)evt->data, &tls_stack_err, &tls_cert_flags);
            ESP_LOGE(TAG,
                     "HTTPS 传输错误: last_error=0x%x (%s), esp_tls_stack_err=0x%x, esp_tls_cert_verify_flags=0x%x",
                     (unsigned)tls_last_err,
                     esp_err_to_name(tls_last_err),
                     (unsigned)tls_stack_err,
                     (unsigned)tls_cert_flags);
#if !defined(CONFIG_MBEDTLS_X509_REMOVE_INFO)
            if (tls_cert_flags != 0) {
                char vrfy_buf[256];
                int n = mbedtls_x509_crt_verify_info(vrfy_buf, sizeof(vrfy_buf), "  ", (uint32_t)tls_cert_flags);
                if (n > 0) {
                    ESP_LOGE(TAG, "X.509 证书验证失败明文:\n%s", vrfy_buf);
                }
            }
#endif
        } else {
            ESP_LOGW(TAG, "HTTPS 传输发生错误（无 esp_tls 错误上下文）");
        }
        return ESP_OK;
    }

    if (evt->event_id == HTTP_EVENT_ON_DATA && rb != NULL && rb->data != NULL && evt->data_len > 0) {
        size_t avail = (rb->cap > 0) ? (rb->cap - 1 - rb->len) : 0;
        size_t to_copy = (size_t)evt->data_len;
        if (to_copy > avail) {
            to_copy = avail;
            rb->overflow = true;
        }
        if (to_copy > 0) {
            memcpy(rb->data + rb->len, evt->data, to_copy);
            rb->len += to_copy;
            rb->data[rb->len] = '\0';
        }
    }
    return ESP_OK;
}

/**
 * @brief 解析 Open-Meteo `current` 对象为内部 `everest_weather_t`
 *
 * 关键字段契约说明（经实测验证）：
 * - `temperature_2m` 与 `wind_speed_10m` 为必备数值字段，缺失则判定报文无效并保留旧缓存；
 * - `is_day` 在 Open-Meteo JSON 中为整数 `0`/`1`（非 JSON 布尔），同时兼容布尔类型以防上游变更；
 * - `time` 为 ISO-8601 `"YYYY-MM-DDTHH:MM"`，原样保留分隔符 `'T'` 供渲染器 HUD 快速截出 `"HH:MM"`。
 */
static bool parse_open_meteo_json(const char *json_str, size_t json_len, everest_weather_t *out)
{
    cJSON *root = cJSON_ParseWithLength(json_str, json_len);
    if (root == NULL) {
        ESP_LOGW(TAG, "Open-Meteo JSON 解析失败");
        return false;
    }

    cJSON *cur = cJSON_GetObjectItemCaseSensitive(root, "current");
    if (!cJSON_IsObject(cur)) {
        ESP_LOGW(TAG, "Open-Meteo 响应缺少 'current' 对象");
        cJSON_Delete(root);
        return false;
    }

    cJSON *j_temp = cJSON_GetObjectItemCaseSensitive(cur, "temperature_2m");
    cJSON *j_wind = cJSON_GetObjectItemCaseSensitive(cur, "wind_speed_10m");
    if (!cJSON_IsNumber(j_temp) || !cJSON_IsNumber(j_wind)) {
        ESP_LOGW(TAG, "Open-Meteo 'current' 缺少关键数值字段");
        cJSON_Delete(root);
        return false;
    }

    everest_weather_t w = {0};
    w.temp_c = (float)j_temp->valuedouble;

    cJSON *j_app = cJSON_GetObjectItemCaseSensitive(cur, "apparent_temperature");
    w.apparent_temp_c = cJSON_IsNumber(j_app) ? (float)j_app->valuedouble : w.temp_c;

    w.wind_speed_kmh = clamp_f((float)j_wind->valuedouble, 0.0f, 400.0f);

    cJSON *j_gusts = cJSON_GetObjectItemCaseSensitive(cur, "wind_gusts_10m");
    w.wind_gusts_kmh = cJSON_IsNumber(j_gusts)
                           ? clamp_f((float)j_gusts->valuedouble, 0.0f, 500.0f)
                           : w.wind_speed_kmh;

    /* 归一化气象风向角到 [0, 360) */
    cJSON *j_wdir = cJSON_GetObjectItemCaseSensitive(cur, "wind_direction_10m");
    if (cJSON_IsNumber(j_wdir)) {
        float deg = fmodf((float)j_wdir->valuedouble, 360.0f);
        if (deg < 0.0f) {
            deg += 360.0f;
        }
        w.wind_dir_deg = deg;
    }

    cJSON *j_snow = cJSON_GetObjectItemCaseSensitive(cur, "snowfall");
    w.snowfall_cm = cJSON_IsNumber(j_snow) ? clamp_f((float)j_snow->valuedouble, 0.0f, 100.0f) : 0.0f;

    cJSON *j_rh = cJSON_GetObjectItemCaseSensitive(cur, "relative_humidity_2m");
    w.humidity_pct = cJSON_IsNumber(j_rh) ? clamp_u8(j_rh->valuedouble, 0, 100) : 0;

    cJSON *j_cloud = cJSON_GetObjectItemCaseSensitive(cur, "cloud_cover");
    w.cloud_cover_pct = cJSON_IsNumber(j_cloud) ? clamp_u8(j_cloud->valuedouble, 0, 100) : 0;

    cJSON *j_wmo = cJSON_GetObjectItemCaseSensitive(cur, "weather_code");
    w.weather_code = cJSON_IsNumber(j_wmo) ? clamp_u8(j_wmo->valuedouble, 0, 255) : 0;

    cJSON *j_day = cJSON_GetObjectItemCaseSensitive(cur, "is_day");
    if (cJSON_IsNumber(j_day)) {
        w.is_day = (j_day->valueint != 0);
    } else if (cJSON_IsBool(j_day)) {
        w.is_day = cJSON_IsTrue(j_day);
    } else {
        w.is_day = true;
    }

    cJSON *j_time = cJSON_GetObjectItemCaseSensitive(cur, "time");
    if (cJSON_IsString(j_time) && j_time->valuestring != NULL && j_time->valuestring[0] != '\0') {
        copy_cstr(w.updated_str, sizeof(w.updated_str), j_time->valuestring);
    } else {
        copy_cstr(w.updated_str, sizeof(w.updated_str), "LIVE");
    }

    w.is_live = true;
    *out = w;

    cJSON_Delete(root);
    return true;
}

/** 执行单次 HTTPS GET 拉取，成功后原子替换共享气象快照 */
static bool fetch_everest_weather(void)
{
    /* 优先从 16MB Octal PSRAM 分配 4KB HTTP 响应缓冲，避免与内部 SRAM DMA 竞争 */
    char *buf = heap_caps_malloc(WEATHER_HTTP_RESP_BUF_SIZE, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (buf == NULL) {
        buf = malloc(WEATHER_HTTP_RESP_BUF_SIZE);
    }
    if (buf == NULL) {
        ESP_LOGE(TAG, "HTTP 响应缓冲内存分配失败");
        return false;
    }
    buf[0] = '\0';

    http_resp_buf_t rb = {
        .data = buf,
        .len = 0,
        .cap = WEATHER_HTTP_RESP_BUF_SIZE,
        .overflow = false,
    };

    esp_http_client_config_t cfg = {
        .url = OPEN_METEO_URL,
        .method = HTTP_METHOD_GET,
        .timeout_ms = WEATHER_HTTP_TIMEOUT_MS,
        /* 经自定义钩子挂载完整 ISRG Root X1+X2 原生 ca_chain 并注册只读逐级验签诊断回调 */
        .crt_bundle_attach = everest_tls_attach,
        .event_handler = http_event_handler,
        .user_data = &rb,
        .buffer_size = 2048,
        .buffer_size_tx = 1024,
    };

    esp_http_client_handle_t client = esp_http_client_init(&cfg);
    if (client == NULL) {
        ESP_LOGE(TAG, "esp_http_client_init 失败");
        heap_caps_free(buf);
        return false;
    }

    /* 先记录尝试时间戳，使失败后的冷却节流与并发点击保护生效 */
    int64_t attempt_us = esp_timer_get_time();
    portENTER_CRITICAL(&s_weather_mux);
    s_last_attempt_us = attempt_us;
    portEXIT_CRITICAL(&s_weather_mux);

    esp_err_t err = esp_http_client_perform(client);
    int status = (err == ESP_OK) ? esp_http_client_get_status_code(client) : -1;
    esp_http_client_cleanup(client);

    bool ok = false;
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Open-Meteo HTTPS 请求失败: %s", esp_err_to_name(err));
    } else if (status != 200) {
        ESP_LOGW(TAG, "Open-Meteo 返回非 200 状态码: %d", status);
    } else if (rb.len == 0) {
        ESP_LOGW(TAG, "Open-Meteo 响应体为空");
    } else {
        if (rb.overflow) {
            ESP_LOGW(TAG, "Open-Meteo 响应超过缓冲上限，已截断至 %u B", (unsigned)rb.len);
        }
        everest_weather_t parsed;
        if (parse_open_meteo_json(rb.data, rb.len, &parsed)) {
            int64_t ok_us = esp_timer_get_time();
            portENTER_CRITICAL(&s_weather_mux);
            s_weather = parsed;
            s_last_success_us = ok_us;
            portEXIT_CRITICAL(&s_weather_mux);
            ok = true;

            ESP_LOGI(TAG,
                     "珠峰实时气象已更新 [%s]: %.1f C (体感 %.1f C), 风速 %.1f (阵风 %.1f) km/h @ %.0f deg, "
                     "降雪 %.2f cm, 云量 %u%%, 湿度 %u%%, WMO=%u, %s",
                     parsed.updated_str,
                     parsed.temp_c,
                     parsed.apparent_temp_c,
                     parsed.wind_speed_kmh,
                     parsed.wind_gusts_kmh,
                     parsed.wind_dir_deg,
                     parsed.snowfall_cm,
                     (unsigned)parsed.cloud_cover_pct,
                     (unsigned)parsed.humidity_pct,
                     (unsigned)parsed.weather_code,
                     parsed.is_day ? "DAY" : "NIGHT");
        }
    }

    heap_caps_free(buf);
    return ok;
}

/* ============================================================================
 * Wi-Fi STA 事件处理与后台退避调度任务
 * ============================================================================ */

static void wifi_event_handler(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data)
{
    (void)arg;
    if (event_base == WIFI_EVENT) {
        if (event_id == WIFI_EVENT_STA_START) {
            s_wifi_needs_reconnect = false;
            ESP_LOGI(TAG, "Wi-Fi STA 已启动，正在后台连接 '%s'...", CONFIG_EVEREST_WIFI_SSID);
            esp_wifi_connect();
        } else if (event_id == WIFI_EVENT_STA_DISCONNECTED) {
            const wifi_event_sta_disconnected_t *disc = (const wifi_event_sta_disconnected_t *)event_data;
            s_wifi_connected = false;
            s_wifi_needs_reconnect = true;
            ESP_LOGW(TAG, "Wi-Fi 已断开 (reason=%u)，继续保持缓存/DEMO 气象并由后台退避重连",
                     disc ? (unsigned)disc->reason : 0U);
            if (s_evt_group != NULL) {
                xEventGroupClearBits(s_evt_group, EVT_WIFI_GOT_IP);
                xEventGroupSetBits(s_evt_group, EVT_WIFI_DISCONNECTED);
            }
        }
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        const ip_event_got_ip_t *event = (const ip_event_got_ip_t *)event_data;
        s_wifi_connected = true;
        s_wifi_needs_reconnect = false;
        ESP_LOGI(TAG, "Wi-Fi 获取 IP 成功: " IPSTR, IP2STR(&event->ip_info.ip));
        if (s_evt_group != NULL) {
            xEventGroupClearBits(s_evt_group, EVT_WIFI_DISCONNECTED);
            xEventGroupSetBits(s_evt_group, EVT_WIFI_GOT_IP);
        }
    }
}

/**
 * @brief 后台气象调度状态机任务（运行于 Core 1，低优先级）
 *
 * 状态转移：
 * - 未联网且连接进行中：最多等待 30s 观察结果，防止极端情况下事件丢失造成永久挂起；
 * - 未联网且需要重连：前 3 次间隔 5s 快速恢复，之后每 30s 低功耗重试，永不重启；
 * - 已联网：距离上次成功 >= 周期（默认 10 分钟）或上次失败 >= 60s 时自动拉取，
 *   休眠期间可被手动推镜刷新事件（带 60s 冷却校验）立即唤醒。
 */
static void weather_worker_task(void *arg)
{
    (void)arg;
    uint32_t reconnect_attempts = 0;

    while (true) {
        if (!s_wifi_connected) {
            if (!s_wifi_needs_reconnect) {
                EventBits_t bits = xEventGroupWaitBits(
                    s_evt_group,
                    EVT_WIFI_GOT_IP | EVT_WIFI_DISCONNECTED,
                    pdTRUE,
                    pdFALSE,
                    pdMS_TO_TICKS(30000));

                if (bits & EVT_WIFI_GOT_IP) {
                    reconnect_attempts = 0;
                    fetch_everest_weather();
                } else if (!s_wifi_connected && !(bits & EVT_WIFI_DISCONNECTED)) {
                    /* 30s 超时看门狗：若既未拿到 IP 也未收到断线事件，转入重连分支 */
                    s_wifi_needs_reconnect = true;
                }
                continue;
            }

            uint32_t wait_ms = (reconnect_attempts < 3) ? 5000U : 30000U;
            EventBits_t bits = xEventGroupWaitBits(
                s_evt_group,
                EVT_WIFI_GOT_IP,
                pdTRUE,
                pdFALSE,
                pdMS_TO_TICKS(wait_ms));

            if (bits & EVT_WIFI_GOT_IP) {
                reconnect_attempts = 0;
                fetch_everest_weather();
            } else if (!s_wifi_connected) {
                s_wifi_needs_reconnect = false;
                reconnect_attempts++;
                ESP_LOGI(TAG, "后台重试 Wi-Fi 连接（第 #%lu 次）...", (unsigned long)reconnect_attempts);
                esp_wifi_connect();
            }
            continue;
        }

        /* 已联网：计算距下一次定时刷新或失败重试的剩余毫秒数 */
        int64_t now_us = esp_timer_get_time();
        int64_t last_success = 0;
        int64_t last_attempt = 0;
        get_timestamps_us(&last_success, &last_attempt);

        int64_t target_interval = (last_success > 0) ? WEATHER_REFRESH_PERIOD_US : WEATHER_RETRY_FAIL_US;
        int64_t base_us = (last_success > 0) ? last_success : last_attempt;
        int64_t elapsed_us = (base_us > 0) ? (now_us - base_us) : target_interval;

        if (elapsed_us >= target_interval) {
            fetch_everest_weather();
            continue;
        }

        int64_t remain_ms = (target_interval - elapsed_us) / 1000LL;
        if (remain_ms < 500) {
            remain_ms = 500;
        }

        EventBits_t bits = xEventGroupWaitBits(
            s_evt_group,
            EVT_REFRESH_REQ | EVT_WIFI_GOT_IP | EVT_WIFI_DISCONNECTED,
            pdTRUE,
            pdFALSE,
            pdMS_TO_TICKS((uint32_t)remain_ms));

        if (bits & EVT_WIFI_DISCONNECTED) {
            reconnect_attempts = 0;
            continue;
        }

        if ((bits & EVT_WIFI_GOT_IP) && s_wifi_connected) {
            fetch_everest_weather();
        } else if ((bits & EVT_REFRESH_REQ) && s_wifi_connected) {
            int64_t cur_us = esp_timer_get_time();
            get_timestamps_us(&last_success, &last_attempt);
            int64_t ref_us = (last_attempt > last_success) ? last_attempt : last_success;
            if (ref_us == 0 || (cur_us - ref_us) >= WEATHER_MANUAL_COOLDOWN_US) {
                ESP_LOGI(TAG, "收到推镜手动刷新请求，正在异步拉取珠峰气象...");
                fetch_everest_weather();
            }
        }
    }
}

/* ============================================================================
 * 对外公共 API
 * ============================================================================ */

esp_err_t svc_weather_start(void)
{
    if (s_started) {
        return ESP_OK;
    }

    init_demo_weather();

    /* SSID 为空时直接停留在零射频离线 DEMO 模式，绝不阻塞或重启 */
    if (CONFIG_EVEREST_WIFI_SSID[0] == '\0') {
        ESP_LOGI(TAG,
                 "CONFIG_EVEREST_WIFI_SSID 为空 -> 启用离线珠峰 DEMO 气象 "
                 "(%.1f C, 风速 %.0f km/h, 吹雪 %.2f cm, 标记=%s)。"
                 "在 menuconfig 配置 SSID/密码即可切换 Open-Meteo 实时气象。",
                 s_weather.temp_c,
                 s_weather.wind_speed_kmh,
                 s_weather.snowfall_cm,
                 s_weather.updated_str);
        s_started = true;
        s_online_enabled = false;
        return ESP_OK;
    }

    s_evt_group = xEventGroupCreate();
    if (s_evt_group == NULL) {
        ESP_LOGE(TAG, "创建事件组失败，降级保持 DEMO 气象模式");
        s_started = true;
        return ESP_ERR_NO_MEM;
    }

    esp_err_t err = esp_netif_init();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "esp_netif_init 失败 (%s)，降级保持 DEMO 模式", esp_err_to_name(err));
        s_started = true;
        return err;
    }

    err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "esp_event_loop_create_default 失败 (%s)，降级保持 DEMO 模式", esp_err_to_name(err));
        s_started = true;
        return err;
    }

    esp_netif_t *sta_netif = esp_netif_create_default_wifi_sta();
    if (sta_netif == NULL) {
        ESP_LOGE(TAG, "创建默认 Wi-Fi STA 网卡失败，降级保持 DEMO 模式");
        s_started = true;
        return ESP_FAIL;
    }

    wifi_init_config_t init_cfg = WIFI_INIT_CONFIG_DEFAULT();
    err = esp_wifi_init(&init_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_wifi_init 失败 (%s)，降级保持 DEMO 模式", esp_err_to_name(err));
        s_started = true;
        return err;
    }

    err = esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL);
    if (err == ESP_OK) {
        err = esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, NULL);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "注册 Wi-Fi/IP 事件回调失败 (%s)，降级保持 DEMO 模式", esp_err_to_name(err));
        s_started = true;
        return err;
    }

    wifi_config_t wifi_cfg = {0};
    copy_cstr((char *)wifi_cfg.sta.ssid, sizeof(wifi_cfg.sta.ssid), CONFIG_EVEREST_WIFI_SSID);
    copy_cstr((char *)wifi_cfg.sta.password, sizeof(wifi_cfg.sta.password), CONFIG_EVEREST_WIFI_PASSWORD);
    wifi_cfg.sta.threshold.authmode =
        (CONFIG_EVEREST_WIFI_PASSWORD[0] == '\0') ? WIFI_AUTH_OPEN : WIFI_AUTH_WPA_PSK;
    /* 不强制要求 PMF，兼容老旧 WPA2 路由器同时自动支持 WPA3 过渡模式 */
    wifi_cfg.sta.pmf_cfg.required = false;

    err = esp_wifi_set_mode(WIFI_MODE_STA);
    if (err == ESP_OK) {
        err = esp_wifi_set_config(WIFI_IF_STA, &wifi_cfg);
    }
    if (err == ESP_OK) {
        err = esp_wifi_start();
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "启动 Wi-Fi STA 失败 (%s)，降级保持 DEMO 模式", esp_err_to_name(err));
        s_started = true;
        return err;
    }

    BaseType_t task_ok = xTaskCreatePinnedToCore(
        weather_worker_task,
        "svc_weather",
        WEATHER_TASK_STACK_SIZE,
        NULL,
        WEATHER_TASK_PRIO,
        NULL,
        WEATHER_TASK_CORE);
    if (task_ok != pdPASS) {
        ESP_LOGE(TAG, "创建 svc_weather 后台任务失败，降级保持 DEMO 模式");
        s_started = true;
        return ESP_ERR_NO_MEM;
    }

    s_online_enabled = true;
    s_started = true;
    ESP_LOGI(TAG, "后台气象服务已启动（Core %d，PRIO %d）；联网完成前将先展示 DEMO 气象",
             WEATHER_TASK_CORE, WEATHER_TASK_PRIO);
    return ESP_OK;
}

void svc_weather_get(everest_weather_t *out)
{
    if (out == NULL) {
        return;
    }
    portENTER_CRITICAL(&s_weather_mux);
    *out = s_weather;
    portEXIT_CRITICAL(&s_weather_mux);
}

void svc_weather_request_refresh(void)
{
    if (!s_online_enabled || !s_wifi_connected || s_evt_group == NULL) {
        return;
    }
    int64_t now_us = esp_timer_get_time();
    int64_t last_success = 0;
    int64_t last_attempt = 0;
    get_timestamps_us(&last_success, &last_attempt);
    int64_t ref_us = (last_attempt > last_success) ? last_attempt : last_success;
    if (ref_us != 0 && (now_us - ref_us) < WEATHER_MANUAL_COOLDOWN_US) {
        return;
    }
    xEventGroupSetBits(s_evt_group, EVT_REFRESH_REQ);
}
