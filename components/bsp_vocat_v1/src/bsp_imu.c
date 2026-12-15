/**
 * @file bsp_imu.c
 * @brief ESP-VoCat V1.0 BMI270 6 轴 IMU 硬件抽象驱动实现
 *
 * 【所属分层】BSP（板级硬件抽象层 — components/bsp_vocat_v1）
 * 【核心职责】
 *   将 Bosch BMI270 芯片挂载至共享 I2C0 总线（地址 0x68），完成 8KB 内部配置固件下载、
 *   200Hz Accel(±2G) + Gyro(±500dps) 硬件配置，并向上层 svc_pose 输出物理量 6 轴数据。
 * 【关键设计原因】
 *   1. 不调用上游组件自带的 i2c_bus 包装层，直接基于共享 i2c_master_bus_handle_t 实现
 *      读写回调，确保与 CST816S 共用唯一总线句柄且绝不混用旧 driver/i2c.h；
 *   2. 固件下载块长设为 64B 并采用栈上缓冲，加载 8KB 固件零 malloc、400kHz 下约 220ms 完成；
 *   3. 自实现微秒级延时回调（<10ms 走 esp_rom_delay_us），修复组件示例 vTaskDelay(0) 丢失
 *      450us/2ms 硬件时序导致偶发初始化失败的隐患；
 *   4. Accel（NORMAL_AVG4）与 Gyro（NORMAL_MODE）均配置为 200Hz ODR + PERF_OPT 低延迟正常滤波模式，
 *      消除 OSR4 过采样带来的高群延迟，匹配上层 svc_pose 200Hz（5ms）极速跟手采样节拍；
 *   5. 针对 ESP32-S3 硬复位/烧录热复位时 BMI270 未断电仍停留在 200Hz 运行态（或 I2C0 事务被截断）
 *      导致首帧偶发 NACK 返回 BMI2_E_COM_FAIL 的场景，初始化内置总线探活恢复 + 3 次软复位重试保护。
 * 【线程模型】
 *   由 bsp_imu_init() 单次初始化；bsp_imu_read_raw() 由 svc_pose 后台任务独占轮询，
 *   共享 I2C0 访问由 ESP-IDF i2c_master 内部锁自动串行化。
 */

#include "bsp_imu.h"
#include "bsp_board_pins.h"
#include "bsp_display_touch.h"

#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c_master.h"
#include "esp_check.h"
#include "esp_log.h"
#include "esp_rom_sys.h"

#include "bmi270.h"

static const char *TAG = "bsp_imu";

/* ============================================================================
 * 硬件通信与量纲换算常量
 * ============================================================================ */
#define BSP_IMU_I2C_TIMEOUT_MS      50
#define BSP_IMU_I2C_MAX_RW_LEN      64  /* 单次 I2C 写突发上限，兼顾栈空间与 8KB 固件下载速度 */
#define BSP_IMU_INIT_MAX_RETRIES    3   /* 热复位窗口 BMI270 初始化最大重试次数 */
#define BSP_IMU_RESET_SETTLE_MS     20  /* 总线复位/芯片软复位后的稳定等待时长（ms） */

/* 16-bit 有符号原始 LSB 到物理量换算系数（Accel ±2G，Gyro ±500dps） */
#define BSP_IMU_ACCEL_G_PER_LSB     (2.0f / 32768.0f)
#define BSP_IMU_GYRO_DPS_PER_LSB    (500.0f / 32768.0f)

/* ============================================================================
 * 模块静态状态
 * ============================================================================ */
static i2c_master_dev_handle_t s_imu_i2c_dev = NULL;
static struct bmi2_dev         s_bmi_dev;
static bool                    s_imu_ready = false;
static esp_err_t               s_last_i2c_err = ESP_OK;

/* ============================================================================
 * Bosch SensorAPI 平台回调（直连 ESP-IDF i2c_master）
 * ============================================================================ */
static BMI2_INTF_RETURN_TYPE bsp_bmi_i2c_read(uint8_t reg_addr, uint8_t *reg_data,
                                              uint32_t len, void *intf_ptr)
{
    i2c_master_dev_handle_t dev = (i2c_master_dev_handle_t)intf_ptr;
    if (dev == NULL || reg_data == NULL || len == 0) {
        return BMI2_E_NULL_PTR;
    }
    esp_err_t err = i2c_master_transmit_receive(dev, &reg_addr, 1, reg_data, len, BSP_IMU_I2C_TIMEOUT_MS);
    s_last_i2c_err = err;
    return (err == ESP_OK) ? BMI2_INTF_RET_SUCCESS : BMI2_E_COM_FAIL;
}

static BMI2_INTF_RETURN_TYPE bsp_bmi_i2c_write(uint8_t reg_addr, const uint8_t *reg_data,
                                               uint32_t len, void *intf_ptr)
{
    i2c_master_dev_handle_t dev = (i2c_master_dev_handle_t)intf_ptr;
    if (dev == NULL || (reg_data == NULL && len > 0)) {
        return BMI2_E_NULL_PTR;
    }

    uint8_t stack_buf[BSP_IMU_I2C_MAX_RW_LEN + 1];
    uint8_t *tx_buf = stack_buf;
    bool heap_alloc = false;

    /* 正常路径均受 read_write_len=64 约束走栈上零分配；保留堆兜底防止未来长写越界 */
    if (len > BSP_IMU_I2C_MAX_RW_LEN) {
        tx_buf = malloc(len + 1);
        if (tx_buf == NULL) {
            return BMI2_E_COM_FAIL;
        }
        heap_alloc = true;
    }

    tx_buf[0] = reg_addr;
    if (len > 0) {
        memcpy(tx_buf + 1, reg_data, len);
    }

    esp_err_t err = i2c_master_transmit(dev, tx_buf, len + 1, BSP_IMU_I2C_TIMEOUT_MS);
    s_last_i2c_err = err;
    if (heap_alloc) {
        free(tx_buf);
    }
    return (err == ESP_OK) ? BMI2_INTF_RET_SUCCESS : BMI2_E_COM_FAIL;
}

static void bsp_bmi_delay_us(uint32_t period, void *intf_ptr)
{
    (void)intf_ptr;
    /* 长延时让出 CPU，短延时使用 ROM 精确忙等以满足 BMI270 微秒级上电与固件加载时序 */
    if (period >= 10000U) {
        vTaskDelay(pdMS_TO_TICKS((period + 999U) / 1000U));
    } else if (period > 0U) {
        esp_rom_delay_us(period);
    }
}

/* ============================================================================
 * 对外 API 实现
 * ============================================================================ */
esp_err_t bsp_imu_init(void)
{
    if (s_imu_ready) {
        return ESP_OK;
    }

    ESP_RETURN_ON_ERROR(bsp_i2c_init(), TAG, "Shared I2C0 init failed before BMI270 init");
    i2c_master_bus_handle_t bus = bsp_i2c_get_bus_handle();
    ESP_RETURN_ON_FALSE(bus != NULL, ESP_ERR_INVALID_STATE, TAG, "Shared I2C0 handle is NULL");

    const i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = BSP_IMU_I2C_ADDR,
        .scl_speed_hz = BSP_I2C_CLK_HZ,
        .scl_wait_us = 0,
        .flags = {
            .disable_ack_check = false,
        },
    };
    ESP_RETURN_ON_ERROR(i2c_master_bus_add_device(bus, &dev_cfg, &s_imu_i2c_dev),
                        TAG, "Add BMI270 (0x%02X) to I2C0 failed", BSP_IMU_I2C_ADDR);

    /*
     * 预探活共享 I2C0 上的 BMI270(0x68)：
     * 当 ESP32-S3 在上一轮 200Hz 读事务中途被硬复位/烧录复位时，共享总线或 BMI270 从机状态机
     * 可能停留在半途导致首笔 NACK；先探活并在异常时发送 9-SCL 总线复位 + 延时恢复干净总线态。
     */
    esp_err_t probe_err = i2c_master_probe(bus, BSP_IMU_I2C_ADDR, BSP_IMU_I2C_TIMEOUT_MS);
    if (probe_err != ESP_OK) {
        ESP_LOGW(TAG, "BMI270 pre-probe failed (%s); resetting shared I2C0 bus before init",
                 esp_err_to_name(probe_err));
        (void)i2c_master_bus_reset(bus);
        vTaskDelay(pdMS_TO_TICKS(BSP_IMU_RESET_SETTLE_MS));
    }

    int8_t rslt = BMI2_E_COM_FAIL;
    for (int attempt = 1; attempt <= BSP_IMU_INIT_MAX_RETRIES; attempt++) {
        memset(&s_bmi_dev, 0, sizeof(s_bmi_dev));
        s_bmi_dev.intf = BMI2_I2C_INTF;
        s_bmi_dev.read = bsp_bmi_i2c_read;
        s_bmi_dev.write = bsp_bmi_i2c_write;
        s_bmi_dev.delay_us = bsp_bmi_delay_us;
        s_bmi_dev.read_write_len = BSP_IMU_I2C_MAX_RW_LEN;
        s_bmi_dev.intf_ptr = (void *)s_imu_i2c_dev;
        s_bmi_dev.config_file_ptr = NULL; /* 使用驱动内置官方 8KB bmi270_config_file */
        s_last_i2c_err = ESP_OK;

        rslt = bmi270_init(&s_bmi_dev);
        if (rslt == BMI2_OK) {
            if (attempt > 1) {
                ESP_LOGI(TAG, "bmi270_init succeeded on retry %d/%d", attempt, BSP_IMU_INIT_MAX_RETRIES);
            }
            break;
        }

        ESP_LOGW(TAG, "bmi270_init attempt %d/%d failed (rslt=%d, i2c=%s)",
                 attempt, BSP_IMU_INIT_MAX_RETRIES, rslt, esp_err_to_name(s_last_i2c_err));

        if (attempt < BSP_IMU_INIT_MAX_RETRIES) {
            /* 释放 I2C 总线并主动发送软复位指令 0x7E=0xB6，将未断电的 BMI270 拉回上电默认态 */
            (void)i2c_master_bus_reset(bus);
            vTaskDelay(pdMS_TO_TICKS(5));
            const uint8_t soft_rst[2] = { BMI2_CMD_REG_ADDR, BMI2_SOFT_RESET_CMD };
            (void)i2c_master_transmit(s_imu_i2c_dev, soft_rst, sizeof(soft_rst), BSP_IMU_I2C_TIMEOUT_MS);
            vTaskDelay(pdMS_TO_TICKS(BSP_IMU_RESET_SETTLE_MS));
        }
    }

    if (rslt != BMI2_OK) {
        ESP_LOGE(TAG, "bmi270_init failed after %d attempts (rslt=%d, last_i2c=%s, chip_id=0x%02X)",
                 BSP_IMU_INIT_MAX_RETRIES, rslt, esp_err_to_name(s_last_i2c_err), s_bmi_dev.chip_id);
        i2c_master_bus_rm_device(s_imu_i2c_dev);
        s_imu_i2c_dev = NULL;
        return ESP_FAIL;
    }

    /* Bosch 协议要求先写入量程/ODR 配置再调用 sensor_enable，否则滤波器参数不生效 */
    struct bmi2_sens_config cfg[2];
    memset(cfg, 0, sizeof(cfg));
    cfg[0].type = BMI2_ACCEL;
    cfg[1].type = BMI2_GYRO;

    rslt = bmi2_get_sensor_config(cfg, 2, &s_bmi_dev);
    if (rslt == BMI2_OK) {
        cfg[0].cfg.acc.odr = BMI2_ACC_ODR_200HZ;
        cfg[0].cfg.acc.range = BMI2_ACC_RANGE_2G;
        cfg[0].cfg.acc.bwp = BMI2_ACC_NORMAL_AVG4;
        cfg[0].cfg.acc.filter_perf = BMI2_PERF_OPT_MODE;

        cfg[1].cfg.gyr.odr = BMI2_GYR_ODR_200HZ;
        cfg[1].cfg.gyr.range = BMI2_GYR_RANGE_500; /* 手持倾斜用 ±500dps，分辨率是 ±2000dps 的 4 倍 */
        cfg[1].cfg.gyr.bwp = BMI2_GYR_NORMAL_MODE;
        cfg[1].cfg.gyr.noise_perf = BMI2_PERF_OPT_MODE;
        cfg[1].cfg.gyr.filter_perf = BMI2_PERF_OPT_MODE;

        rslt = bmi2_set_sensor_config(cfg, 2, &s_bmi_dev);
    }

    if (rslt == BMI2_OK) {
        const uint8_t sens_list[2] = {BMI2_ACCEL, BMI2_GYRO};
        rslt = bmi2_sensor_enable(sens_list, 2, &s_bmi_dev);
    }

    if (rslt != BMI2_OK) {
        ESP_LOGE(TAG, "BMI270 accel/gyro config failed (rslt=%d)", rslt);
        i2c_master_bus_rm_device(s_imu_i2c_dev);
        s_imu_i2c_dev = NULL;
        return ESP_FAIL;
    }

    s_imu_ready = true;
    ESP_LOGI(TAG, "BMI270 ready on I2C0 addr 0x%02X (chip_id=0x%02X, 200Hz Normal-LPF ±2G / ±500dps)",
             BSP_IMU_I2C_ADDR, s_bmi_dev.chip_id);
    return ESP_OK;
}

esp_err_t bsp_imu_read_raw(bsp_imu_raw_sample_t *out)
{
    if (out == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_imu_ready) {
        memset(out, 0, sizeof(*out));
        return ESP_ERR_INVALID_STATE;
    }

    struct bmi2_sens_data data;
    memset(&data, 0, sizeof(data));
    int8_t rslt = bmi2_get_sensor_data(&data, &s_bmi_dev);
    if (rslt != BMI2_OK) {
        return ESP_FAIL;
    }

    out->ax_g       = (float)data.acc.x * BSP_IMU_ACCEL_G_PER_LSB;
    out->ay_g       = (float)data.acc.y * BSP_IMU_ACCEL_G_PER_LSB;
    out->az_g       = (float)data.acc.z * BSP_IMU_ACCEL_G_PER_LSB;
    out->gx_dps     = (float)data.gyr.x * BSP_IMU_GYRO_DPS_PER_LSB;
    out->gy_dps     = (float)data.gyr.y * BSP_IMU_GYRO_DPS_PER_LSB;
    out->gz_dps     = (float)data.gyr.z * BSP_IMU_GYRO_DPS_PER_LSB;
    out->data_ready = ((data.status & (BMI2_DRDY_ACC | BMI2_DRDY_GYR)) != 0);
    return ESP_OK;
}
