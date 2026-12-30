#include <string.h>
#include "app_everest_renderer.h"
#include "driver/gpio.h"
#include "frame.h"

void __real_everest_renderer_render_frame(uint16_t *, const imu_pose_t *,
                                          const everest_weather_t *, float, float);

void __wrap_everest_renderer_render_frame(uint16_t *fb, const imu_pose_t *pose,
                                          const everest_weather_t *weather, float dt, float fps)
{
    if (gpio_get_level(GPIO_NUM_21)) {
        __real_everest_renderer_render_frame(fb, pose, weather, dt, fps);
        return;
    }
    browser_frame_t frame = {
        .pose = *pose, .weather = *weather, .zoom = everest_renderer_is_zoomed(),
    };
    memcpy(fb, &frame, sizeof(frame));
}
