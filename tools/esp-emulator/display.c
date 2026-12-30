#include <stdio.h>
#include "bsp_display_touch.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

esp_err_t bsp_i2c_init(void) { return ESP_OK; }
esp_err_t bsp_display_init(void) { return gpio_set_direction(GPIO_NUM_21, GPIO_MODE_INPUT); }
void bsp_display_set_brightness(uint8_t pct) { (void)pct; }

esp_err_t bsp_display_flush(int y1, int y2, const uint16_t *buf)
{
    // GPIO21 low selects a frame descriptor instead of the complete RGB565 buffer.
    if (y1 != 0 || y2 != 360 || !buf) return ESP_ERR_INVALID_ARG;
    bool accelerated = !gpio_get_level(GPIO_NUM_21);
    printf(accelerated ? "@DRAW:%08lx\n" : "@FRAME:%08lx\n", (unsigned long)buf);
    fflush(stdout);
    vTaskDelay(pdMS_TO_TICKS(accelerated ? 16 : 10));
    return ESP_OK;
}

esp_err_t bsp_touch_init(void)
{
    return gpio_set_direction(GPIO_NUM_10, GPIO_MODE_INPUT);
}

bool bsp_touch_poll_tap(int *x, int *y)
{
    // Toggle the input once per click, so short clicks survive slow frames.
    static int previous = 1;
    int level = gpio_get_level(GPIO_NUM_10);
    if (level == previous) return false;
    previous = level;
    *x = *y = 180;
    return true;
}
