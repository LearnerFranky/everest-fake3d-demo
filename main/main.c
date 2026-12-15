/**
 * @file main.c
 * @brief ESP-IDF 极简应用启动入口（Entry 启动层）
 *
 * 【所属分层】Entry（启动入口：`main/`）
 * 【核心职责】
 *   仅完成芯片级 NVS 非易失存储的容错初始化，并将执行权立即移交给 APP 层
 *   `app_everest_start()`；严禁在此堆叠硬件驱动、渲染管线或业务逻辑。
 * 【依赖关系】仅依赖 `app_everest` 与 `nvs_flash`。
 * 【线程模型】运行于 ESP-IDF 主任务 `app_main`（Core 0，栈 8KB）。
 */

#include "esp_err.h"
#include "esp_log.h"
#include "nvs_flash.h"

#include "app_everest.h"

static const char *TAG = "main";

/**
 * @brief 容错初始化 NVS 分区（供 Wi-Fi 射频校准与协议栈使用）
 *
 * 当分区表结构变更或页满时自动擦除重建，避免开发/OTA 升级后因 NVS 不兼容卡死启动流程。
 */
static esp_err_t init_nvs_safe(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_LOGW(TAG, "NVS 分区页满或版本变更，正在自动擦除并重新初始化...");
        err = nvs_flash_erase();
        if (err == ESP_OK) {
            err = nvs_flash_init();
        }
    }
    return err;
}

void app_main(void)
{
    esp_err_t err = init_nvs_safe();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "NVS 初始化失败 (%s)，继续以离线兜底模式启动应用", esp_err_to_name(err));
    }

    err = app_everest_start();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "app_everest_start 异常退出: %s", esp_err_to_name(err));
    }
}
