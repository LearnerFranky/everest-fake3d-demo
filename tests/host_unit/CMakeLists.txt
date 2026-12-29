cmake_minimum_required(VERSION 3.16)
project(everest_host_unit C)

if(NOT DEFINED ENV{IDF_PATH})
    message(FATAL_ERROR "IDF_PATH environment variable is required to locate Unity")
endif()

set(UNITY_DIR "$ENV{IDF_PATH}/components/unity/unity/src")
if(NOT EXISTS "${UNITY_DIR}/unity.c")
    message(FATAL_ERROR "Unity source not found at ${UNITY_DIR}/unity.c")
endif()

add_executable(everest_host_unit
    test_main.c
    "${UNITY_DIR}/unity.c"
)

target_include_directories(everest_host_unit PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/mocks"
    "${CMAKE_CURRENT_SOURCE_DIR}/../../components/everest_common/include"
    "${CMAKE_CURRENT_SOURCE_DIR}/../../components/svc_assets/include"
    "${UNITY_DIR}"
)

target_compile_options(everest_host_unit PRIVATE
    -std=c11
    -Wall
    -Wextra
    -Werror
)

target_link_libraries(everest_host_unit PRIVATE m)

target_compile_definitions(everest_host_unit PRIVATE
    EVEREST_ASSETS_BIN_DEFAULT="${CMAKE_CURRENT_SOURCE_DIR}/../../assets/everest_assets.bin"
    EVEREST_PARTITIONS_CSV_DEFAULT="${CMAKE_CURRENT_SOURCE_DIR}/../../partitions.csv"
)
