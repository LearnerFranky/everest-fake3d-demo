cmake_minimum_required(VERSION 3.16)

# Explicitly include only hardware-independent components so bsp_vocat_v1 / app_everest
# (and LCD/touch/IMU managed components) are NOT scanned or pulled into the QEMU smoke test.
set(EXTRA_COMPONENT_DIRS
    "${CMAKE_CURRENT_LIST_DIR}/../../components/everest_common"
    "${CMAKE_CURRENT_LIST_DIR}/../../components/svc_assets"
    "${CMAKE_CURRENT_LIST_DIR}/../../components/svc_weather"
)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(everest_qemu_smoke)
