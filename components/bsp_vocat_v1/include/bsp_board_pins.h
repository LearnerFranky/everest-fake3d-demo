/**
 * @file bsp_board_pins.h
 * @brief ESP-VoCat (EchoEar 喵伴) V1.0 板级引脚与总线参数定义
 *
 * 【所属分层】BSP（板级硬件抽象层 — components/bsp_vocat_v1）
 * 【核心职责】集中固化 V1.0 实测硬件引脚与外设参数，作为全工程唯一引脚真相源。
 * 【硬件红线】
 *   1. 芯片与存储：ESP32-S3 rev v0.2 @ 240MHz，32MB Octal Flash + 16MB Octal PSRAM (1.8V)。
 *   2. 控制台禁止占用 UART0：GPIO43 连接板载绿灯 LED_G，GPIO44 连接 LCD 背光 PWM，
 *      必须使用原生 USB-Serial/JTAG 作为唯一控制台。
 *   3. LCD 复位引脚为 V1.0 专属 GPIO3（低电平有效），切勿误用 V1.2 的 GPIO47。
 *   4. LCD 供电开关 GPIO9 为低电平有效（0=ON），初始化屏幕前必须先拉低并延时 >=20ms。
 */

#pragma once

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/ledc.h"
#include "driver/spi_master.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---- 共享 I2C0 主总线（挂载 CST816S 触摸 + BMI270 IMU，仅使用新 i2c_master 驱动） ---- */
#define BSP_I2C_NUM                 I2C_NUM_0
#define BSP_I2C_SCL_GPIO            GPIO_NUM_1
#define BSP_I2C_SDA_GPIO            GPIO_NUM_2
#define BSP_I2C_CLK_HZ              400000

/* ---- LCD ST77916（1.85" 360x360 圆形 IPS 屏，QSPI SPI2_HOST @ 80MHz，真机 6 轮实测 9.0ms 推屏稳健） ---- */
#define BSP_LCD_H_RES               360
#define BSP_LCD_V_RES               360
#define BSP_LCD_SPI_HOST            SPI2_HOST
#define BSP_LCD_SPI_CLK_HZ          (80 * 1000 * 1000)

/* 屏供电使能：低电平导通，上电后需等待电源轨稳定 >=20ms 再发复位与初始化命令 */
#define BSP_LCD_PWR_CTRL_GPIO       GPIO_NUM_9
#define BSP_LCD_PWR_ON_LEVEL        0
#define BSP_LCD_PWR_OFF_LEVEL       1

#define BSP_LCD_SCLK_GPIO           GPIO_NUM_18
#define BSP_LCD_DATA0_GPIO          GPIO_NUM_46
#define BSP_LCD_DATA1_GPIO          GPIO_NUM_13
#define BSP_LCD_DATA2_GPIO          GPIO_NUM_11
#define BSP_LCD_DATA3_GPIO          GPIO_NUM_12
#define BSP_LCD_CS_GPIO             GPIO_NUM_14
#define BSP_LCD_DC_GPIO             GPIO_NUM_45  /* QSPI 模式命令走 32-bit opcode，硬件未使用 DC 线 */
#define BSP_LCD_RST_GPIO            GPIO_NUM_3   /* 低电平有效，V1.0 专属（绝非 V1.2 的 GPIO47） */
#define BSP_LCD_TE_GPIO             GPIO_NUM_8   /* Tearing Effect 场同步脉冲输入 */

/* LCD 背光（GPIO44，LEDC 2kHz 10-bit PWM 调光，避开人眼频闪与听觉啸叫） */
#define BSP_LCD_BLK_GPIO            GPIO_NUM_44
#define BSP_LCD_BLK_LEDC_MODE       LEDC_LOW_SPEED_MODE
#define BSP_LCD_BLK_LEDC_TIMER      LEDC_TIMER_0
#define BSP_LCD_BLK_LEDC_CHANNEL    LEDC_CHANNEL_0
#define BSP_LCD_BLK_LEDC_DUTY_RES   LEDC_TIMER_10_BIT
#define BSP_LCD_BLK_PWM_FREQ_HZ     2000

/* ---- 电容触摸 CST816S（共享 I2C0，7-bit 地址 0x15，下降沿中断） ---- */
#define BSP_TOUCH_I2C_ADDR          0x15
#define BSP_TOUCH_INT_GPIO          GPIO_NUM_10
#define BSP_TOUCH_RST_GPIO          GPIO_NUM_NC  /* V1.0 未单独引出触摸复位脚 */

/* ---- 6 轴惯性传感器 BMI270（共享 I2C0，7-bit 地址 0x68） ---- */
#define BSP_IMU_I2C_ADDR            0x68
#define BSP_IMU_INT1_GPIO           GPIO_NUM_21

/* ---- 板载状态灯（保留记录，与 UART0 TX 冲突故严禁启用 UART0） ---- */
#define BSP_LED_G_GPIO              GPIO_NUM_43

#ifdef __cplusplus
}
#endif
