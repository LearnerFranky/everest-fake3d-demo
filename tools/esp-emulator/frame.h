#pragma once
#include "everest_types.h"

// ESP32-S3 and wasm32 both use little-endian floats and 4-byte alignment.
typedef struct {
    imu_pose_t pose;
    everest_weather_t weather;
    uint32_t zoom;
} browser_frame_t;

_Static_assert(sizeof(browser_frame_t) == 80, "Check the frame ABI");
