#include "driver/gpio.h"
#include "svc_pose.h"

// Two 5-bit axes, active low. All inputs high selects the renderer's idle motion.
esp_err_t svc_pose_init(void)
{
    for (int i = 11; i <= 20; i++) {
        esp_err_t err = gpio_set_direction(i, GPIO_MODE_INPUT);
        if (err != ESP_OK) return err;
    }
    return ESP_OK;
}

void svc_pose_get(imu_pose_t *out)
{
    unsigned bits = 0;
    for (int i = 11; i <= 20; i++) bits |= (!gpio_get_level(i)) << (i - 11);
    *out = (imu_pose_t){
        .valid = bits != 0,
        .roll_deg = (int)(bits & 31) - 16,
        .pitch_deg = (int)(bits >> 5) - 16,
    };
}

void svc_pose_recenter(void) {}
