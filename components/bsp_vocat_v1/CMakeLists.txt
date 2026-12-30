# ==============================================================================
# 分层：BSP 板级硬件抽象层（Board Support Package — ESP-VoCat V1.0）
# 职责：封装 V1.0 引脚映射、共享 I2C0 总线、ST77916 QSPI 显示、CST816S 触摸与 BMI270 原始读取。
# 依赖：仅向下依赖 ESP-IDF 原生外设驱动及托管硬件驱动组件（idf_component.yml），零业务依赖。
# ==============================================================================

if(EVEREST_EMU)
    set(board_sources "../../tools/esp-emulator/display.c")
else()
    set(board_sources "src/bsp_display_touch.c" "src/bsp_imu.c")
endif()

idf_component_register(
    SRCS ${board_sources}
    INCLUDE_DIRS
        "include"
    REQUIRES
        esp_driver_gpio
        esp_driver_i2c
        esp_driver_ledc
        esp_driver_spi
        esp_common
    PRIV_REQUIRES
        esp_lcd
        esp_timer
        esp_rom
        log
        freertos
        espressif__i2c_bus  # 补齐上游 bmi2.h #include "i2c_bus.h" 私有编译路径，不向上层泄露
)
