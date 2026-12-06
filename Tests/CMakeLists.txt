# 主机侧测试,独立于固件工程配置:
#   cmake -S Tests -B build/tests
#   cmake --build build/tests
#   ctest --test-dir build/tests --output-on-failure
#
# 需要支持 C++20 的主机编译器。当前 STM32 工程的 cross build 不包含本目录。
cmake_minimum_required(VERSION 3.20)
project(unimux_tests LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(UNIMUX_SUPPORT_DIR ${CMAKE_CURRENT_SOURCE_DIR}/Support)
# 库内 include 一律写 "unimux/<层>/...",所以测试只需要 include/ 这一个根。
set(UNIMUX_INCLUDE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../include)

function(unimux_test target)
    target_include_directories(${target} PRIVATE ${UNIMUX_SUPPORT_DIR} ${UNIMUX_INCLUDE_DIR})
    if (MSVC)
        # 源码含中文注释,按 UTF-8 解析,避免代码页 936 下被误读
        target_compile_options(${target} PRIVATE /utf-8 /W4)
    else()
        target_compile_options(${target} PRIVATE -Wall -Wextra -Werror)
    endif()
    add_test(NAME ${target} COMMAND ${target})
endfunction()

# 提供 assert_fail 的替身用强定义:PE/COFF + ld.bfd 不会把 weak 定义链接进可执行文件,
# 保持 weak 会让调用点指向未定义符号。只有定义它的那份翻译单元需要覆盖这个宏。
set_source_files_properties(Support/assert_stub.cpp PROPERTIES
        COMPILE_DEFINITIONS "UNIMUX_ASSERT_WEAK=")
# 链接 unimux_core 的目标用 assert_stub_linked.cpp:它只给 assert_fail 一个强定义,
# 断言处理器仍然来自 unimux_core,不会和 Support/assert_stub.cpp 抢符号。
set_source_files_properties(Support/assert_stub_linked.cpp PROPERTIES
        COMPILE_DEFINITIONS "UNIMUX_ASSERT_WEAK=")

enable_testing()

add_executable(unimux_core_tests
        Core/core_tests.cpp
        Support/assert_stub.cpp
)
unimux_test(unimux_core_tests)

# 断言失败处理链:处理器必须在 assert_fail 终止进程之前被调用。
# 进程由处理器自己结束,所以按输出标记判定通过,不看退出码。
add_executable(unimux_assert_handler_tests
        Core/assert_handler_tests.cpp
        Support/assert_stub.cpp
)
unimux_test(unimux_assert_handler_tests)
set_tests_properties(unimux_assert_handler_tests PROPERTIES
        PASS_REGULAR_EXPRESSION "fatal_handler_called")

add_executable(unimux_algorithm_tests
        Algorithm/algorithm_tests.cpp
        Support/assert_stub.cpp
)
unimux_test(unimux_algorithm_tests)

add_executable(unimux_system_tests
        System/system_tests.cpp
        Support/assert_stub.cpp
)
unimux_test(unimux_system_tests)

# 使用正式库目标验证设备可独立于 STM32 HAL 构建。
add_subdirectory(.. unimux)

# 日志:编译期等级门控与 sink 分发。
add_executable(unimux_log_tests
        Core/log_tests.cpp
        Support/assert_stub_linked.cpp
)
target_link_libraries(unimux_log_tests PRIVATE unimux_core)
unimux_test(unimux_log_tests)

add_executable(unimux_device_tests
        Device/device_tests.cpp
        Support/assert_stub_linked.cpp
)
target_link_libraries(unimux_device_tests PRIVATE unimux_device)
unimux_test(unimux_device_tests)

# Module 层:用假时钟与脚本化 IMU 单步验证,不依赖 HAL。
add_executable(unimux_module_tests
        Module/module_tests.cpp
        Support/assert_stub_linked.cpp
)
target_link_libraries(unimux_module_tests PRIVATE unimux_module)
unimux_test(unimux_module_tests)

# 主机 OS 桩后端:验证 System 的运行时零件能在主机上跑。
# 不编 Support/assert_stub.cpp:本目标已经链接 unimux_core,两者都定义断言处理器会重复。
add_executable(unimux_runtime_tests
        Runtime/runtime_tests.cpp
        Support/assert_stub_linked.cpp
)
target_link_libraries(unimux_runtime_tests PRIVATE unimux_system_host)
unimux_test(unimux_runtime_tests)

# 编译探针:捕获超过内联负载的 Callback 必须编译失败。
# 这个目标不参与常规构建,只有 ctest 会主动拉起来;它构建失败才算通过。
add_executable(unimux_callback_overflow_probe EXCLUDE_FROM_ALL Core/callback_overflow_probe.cpp)
target_include_directories(unimux_callback_overflow_probe PRIVATE ${UNIMUX_INCLUDE_DIR})
if (MSVC)
    target_compile_options(unimux_callback_overflow_probe PRIVATE /utf-8)
else()
    target_compile_options(unimux_callback_overflow_probe PRIVATE -Wall -Wextra)
endif()

add_test(NAME callback_overflow_probe
         COMMAND ${CMAKE_COMMAND} --build ${CMAKE_BINARY_DIR}
                 --target unimux_callback_overflow_probe --config $<CONFIG>)
# 只要编译器报出 static_assert 就算通过;构建成功反而说明约束失效。
set_tests_properties(callback_overflow_probe PROPERTIES
        PASS_REGULAR_EXPRESSION "C2607|static assertion failed|static_assert")
