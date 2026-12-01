# 主机侧测试,独立于固件工程配置:
#   cmake -S Tests -B build/tests
#   cmake --build build/tests
#   ctest --test-dir build/tests --output-on-failure
#
# 需要支持 C++20 的主机编译器。当前 STM32 工程的 cross build 不包含本目录。
cmake_minimum_required(VERSION 3.20)
project(unimx_tests LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(UNIMX_SUPPORT_DIR ${CMAKE_CURRENT_SOURCE_DIR}/Support)
set(UNIMX_CORE_INC ${CMAKE_CURRENT_SOURCE_DIR}/../Core)
set(UNIMX_ALGO_INC ${CMAKE_CURRENT_SOURCE_DIR}/../Algorithm)

function(unimx_test target)
    target_include_directories(${target} PRIVATE ${UNIMX_SUPPORT_DIR} ${UNIMX_CORE_INC} ${UNIMX_ALGO_INC})
    if (MSVC)
        # 源码含中文注释,按 UTF-8 解析,避免代码页 936 下被误读
        target_compile_options(${target} PRIVATE /utf-8 /W4)
    else()
        target_compile_options(${target} PRIVATE -Wall -Wextra -Werror)
    endif()
    add_test(NAME ${target} COMMAND ${target})
endfunction()

enable_testing()

add_executable(unimx_core_tests
        Core/core_tests.cpp
        Support/assert_stub.cpp
)
unimx_test(unimx_core_tests)

add_executable(unimx_algorithm_tests
        Algorithm/algorithm_tests.cpp
        Support/assert_stub.cpp
)
unimx_test(unimx_algorithm_tests)

add_executable(unimx_system_tests
        System/system_tests.cpp
        Support/assert_stub.cpp
)
target_include_directories(unimx_system_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../System)
unimx_test(unimx_system_tests)

# 使用正式库目标验证设备可独立于 STM32 HAL 构建。
add_subdirectory(.. unimx)
add_executable(unimx_device_tests Device/device_tests.cpp)
target_link_libraries(unimx_device_tests PRIVATE unimx_device)
unimx_test(unimx_device_tests)

add_executable(unimx_hal2_rx_tests Csp/hal2_circular_rx.cpp)
target_link_libraries(unimx_hal2_rx_tests PRIVATE unimx_csp_ports)
unimx_test(unimx_hal2_rx_tests)

# Module 层:用假时钟与脚本化 IMU 单步验证,不依赖 HAL。
add_executable(unimx_module_tests Module/module_tests.cpp)
target_link_libraries(unimx_module_tests PRIVATE unimx_module)
unimx_test(unimx_module_tests)
