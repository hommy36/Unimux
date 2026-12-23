# unimux 平台库:Core / Algorithm / Pal。
# 业务无关;HAL 头文件、芯片宏(STM32H723xx)、FreeRTOS 头均由 app 的 stm32cubemx 接口提供。
# 源文件显式列出而不用 GLOB:新增文件必须改这里,IDE 代码模型才能感知变化。
# 单一 include 根:头文件在 include/unimux/<层>/,源文件在 <层>/;库内 include 一律写
# "unimux/<层>/..."。

# 主机与固件工具链都是 GCC/Clang,MSVC 不在支持范围内,不给它留编译选项。

# 框架承诺零异常、零 RTTI。选项挂在 unimux_core 的 PUBLIC 上，随 target 传播到全部层。
# 工具链只有 GCC/Clang(主机与 ARM 侧 chips_hal/verify 矩阵),两者都能硬拦。
option(UNIMUX_NO_EXCEPTIONS "禁用异常与 RTTI(-fno-exceptions -fno-rtti)" ON)

# 版本号以 include/unimux/core/version.hpp 为唯一真相源:CMake 只读不写,不在 build 目录生成头文件。
# 放在所有 target 之前,HAL2 分支的早退 return() 之后仍然拿得到这些变量。
file(STRINGS "${CMAKE_CURRENT_SOURCE_DIR}/include/unimux/core/version.hpp" _unimux_version_lines
     REGEX "#define UNIMUX_VERSION_(MAJOR|MINOR|PATCH) ")
foreach(_line IN LISTS _unimux_version_lines)
    string(REGEX MATCH "[0-9]+" _num "${_line}")
    if(_line MATCHES "MAJOR")
        set(UNIMUX_VERSION_MAJOR ${_num})
    elseif(_line MATCHES "MINOR")
        set(UNIMUX_VERSION_MINOR ${_num})
    else()
        set(UNIMUX_VERSION_PATCH ${_num})
    endif()
endforeach()
set(UNIMUX_VERSION "${UNIMUX_VERSION_MAJOR}.${UNIMUX_VERSION_MINOR}.${UNIMUX_VERSION_PATCH}")

# 安装布局与 Config 包用到的变量必须在 target 之前就位。
include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

# 所有层共用同一个 include 根;CMake 对重复的 include 目录去重,消费方只拿到一个。
# BUILD_INTERFACE 给源码树消费方,INSTALL_INTERFACE 给 find_package 消费方:
# 导出时不能留源码树绝对路径,否则 install(EXPORT) 直接报错。
set(UNIMUX_INCLUDE_ROOT
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)

# 新 core 层:不依赖 HAL/FreeRTOS,也不 link 任何平台 target。
add_library(unimux_core STATIC
        core/assert.cpp
        core/log.cpp
)
target_include_directories(unimux_core PUBLIC ${UNIMUX_INCLUDE_ROOT})
add_library(unimux::core ALIAS unimux_core)

# 编译期日志等级:0=None,1=Error,2=Warn,3=Info,4=Debug,5=Trace。
# 必须 PUBLIC:头文件用 if constexpr 做门控,消费方与库要用同一个等级;
# 等级为 0 时 UNIMUX_LOG 整条被去掉,log_write 也不提供定义。
set(UNIMUX_LOG_LEVEL "3" CACHE STRING "编译期日志等级:0=None 1=Error 2=Warn 3=Info 4=Debug 5=Trace")
target_compile_definitions(unimux_core PUBLIC UNIMUX_LOG_LEVEL=${UNIMUX_LOG_LEVEL})
# ALIAS 不能 install/export;导出名靠 EXPORT_NAME 变成 unimux::core。
set_target_properties(unimux_core PROPERTIES EXPORT_NAME core)
if(UNIMUX_STM32_BACKEND STREQUAL "HAL2" AND CMAKE_CXX_COMPILER_FORCED
   AND NOT CMAKE_CXX_COMPILE_FEATURES AND CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    # CubeMX2 skips CMake's compiler-feature probe. Keep the generated toolchain
    # intact and propagate the language mode to C++ translation units only.
    target_compile_options(unimux_core PUBLIC "$<$<COMPILE_LANGUAGE:CXX>:-std=c++20>")
else()
    target_compile_features(unimux_core PUBLIC cxx_std_20)
endif()
set_target_properties(unimux_core PROPERTIES CXX_EXTENSIONS OFF)
if(UNIMUX_NO_EXCEPTIONS)
    # 只对 C++ 翻译单元生效:HAL 的 C 源文件不该收到 -fno-rtti。
    # 每个标志单独一条生成式,避免 CMake 把带空格的字符串当成一个参数传下去。
    target_compile_options(unimux_core PUBLIC
            $<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions>
            $<$<COMPILE_LANGUAGE:CXX>:-fno-rtti>)
endif()

# 新 algorithm 层:纯计算,只依赖 core。目前全是头文件,用 INTERFACE。
add_library(unimux_algorithm INTERFACE)
target_link_libraries(unimux_algorithm INTERFACE unimux_core)
target_include_directories(unimux_algorithm INTERFACE ${UNIMUX_INCLUDE_ROOT})
add_library(unimux::algorithm ALIAS unimux_algorithm)
set_target_properties(unimux_algorithm PROPERTIES EXPORT_NAME algorithm)

# 新 system 层:快照、队列、采样调度、故障汇总、诊断,只依赖 core 与 algorithm。
# 数据通道不绑定 RTOS,可以在主机上验证;FreeRTOS 适配单独成库。
add_library(unimux_system INTERFACE)
target_link_libraries(unimux_system INTERFACE unimux_core unimux_algorithm)
target_include_directories(unimux_system INTERFACE ${UNIMUX_INCLUDE_ROOT})
add_library(unimux::system ALIAS unimux_system)
set_target_properties(unimux_system PROPERTIES EXPORT_NAME system)

# 只有工程提供 FreeRTOS target 时才构建 RTOS 适配层。
if(TARGET FreeRTOS)
    add_library(unimux_system_freertos STATIC
            system/os/freertos/rtos.cpp
    )
    target_link_libraries(unimux_system_freertos PUBLIC unimux_system FreeRTOS)
    target_compile_definitions(unimux_system_freertos
            PUBLIC
            UNIMUX_OS_FREERTOS
            UNIMUX_OS_SEM_STORAGE=128
            UNIMUX_OS_MUTEX_STORAGE=128
            UNIMUX_OS_TASK_STORAGE=128
    )
    add_library(unimux::system_freertos ALIAS unimux_system_freertos)
    set_target_properties(unimux_system_freertos PROPERTIES EXPORT_NAME system_freertos)

    # 契约外的动态任务:独立 target,不用的人不编。存储尺寸宏从后端 target 继承。
    add_library(unimux_system_freertos_dyn STATIC
            system/os/freertos/task.cpp
    )
    target_link_libraries(unimux_system_freertos_dyn PUBLIC unimux_system_freertos)
    add_library(unimux::system_freertos_dyn ALIAS unimux_system_freertos_dyn)
    set_target_properties(unimux_system_freertos_dyn PROPERTIES EXPORT_NAME system_freertos_dyn)
endif()

# 主机 OS 桩后端:让看门狗、Runtime 这些 System 零件能在主机上验证。
# 只在主机工具链下构建:任务用 std::thread 实现,交叉编译的固件工程不需要。
if(NOT CMAKE_CROSSCOMPILING)
    find_package(Threads REQUIRED)
    add_library(unimux_system_host STATIC
            system/os/host/host_os.cpp
    )
    target_link_libraries(unimux_system_host PUBLIC unimux_system Threads::Threads)
    target_compile_definitions(unimux_system_host
            PUBLIC
            UNIMUX_OS_HOST
            UNIMUX_OS_SEM_STORAGE=128
            UNIMUX_OS_MUTEX_STORAGE=128
            UNIMUX_OS_TASK_STORAGE=128
    )
    add_library(unimux::system_host ALIAS unimux_system_host)
    set_target_properties(unimux_system_host PROPERTIES EXPORT_NAME system_host)

    # 契约外的动态任务:独立 target,不用的人不编。
    add_library(unimux_system_host_dyn STATIC
            system/os/host/task.cpp
    )
    target_link_libraries(unimux_system_host_dyn PUBLIC unimux_system_host)
    add_library(unimux::system_host_dyn ALIAS unimux_system_host_dyn)
    set_target_properties(unimux_system_host_dyn PROPERTIES EXPORT_NAME system_host_dyn)
    # 主机后端也要能装出去:消费方拿它做主机侧的装配验证(见 examples/)。
    # 必须在 if(NOT CMAKE_CROSSCOMPILING) 里装:交叉编译的固件工程不需要它。
    install(TARGETS unimux_system_host unimux_system_host_dyn
            EXPORT unimuxTargets
            ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
            INCLUDES DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
endif()

# 新 Pal 层:Ports 是平台无关契约,STM32 是对应实现。
# Ports 只依赖 Core;STM32 实现允许使用 CMSIS/HAL,但不认识 Device 和业务类型。
add_library(unimux_pal_ports INTERFACE)
target_link_libraries(unimux_pal_ports INTERFACE unimux_core)
target_include_directories(unimux_pal_ports INTERFACE ${UNIMUX_INCLUDE_ROOT})
add_library(unimux::pal_ports ALIAS unimux_pal_ports)
set_target_properties(unimux_pal_ports PROPERTIES EXPORT_NAME pal_ports)

# Device 层:芯片驱动,只依赖 Core、Algorithm 与 Pal 端口,不依赖具体平台实现。
add_library(unimux_device STATIC
        device/sensor/motion/motion_collector.cpp
        device/sensor/motion/bmi088.cpp
        device/sensor/motion/icm45686.cpp
        device/sensor/motion/examen_ahrs.cpp
        device/sensor/distance/tof_sense.cpp
        device/sensor/power/ina226.cpp
        device/sensor/power/xd_power_meter.cpp
        device/power/hkust_power_board.cpp
        device/display/mono_oled.cpp
        device/display/st7789.cpp
        device/display/font_6x12.cpp
        device/display/font_8x16.cpp
        device/display/font_12x24.cpp
        device/display/font_16x32.cpp
        device/display/font_cn_12x12.cpp
        device/display/font_cn_16x16.cpp
        device/sensor/input/rc.cpp
        device/actuator/motor/dji_motor.cpp
        device/actuator/motor/damiao_motor.cpp
        device/actuator/motor/robostride_motor.cpp
        device/actuator/motor/unitree_servo.cpp
        device/bridge/mcp25625.cpp
        device/link/can_router.cpp
        device/link/vofa.cpp
)
target_link_libraries(unimux_device PUBLIC unimux_pal_ports unimux_algorithm)
target_include_directories(unimux_device PUBLIC ${UNIMUX_INCLUDE_ROOT})
add_library(unimux::device ALIAS unimux_device)
set_target_properties(unimux_device PROPERTIES EXPORT_NAME device)

# Module 层:设备与算法的功能组合,不持有设备资源,不建任务。
add_library(unimux_module STATIC
        module/attitude/attitude.cpp
        module/actuator/actuator.cpp
)
target_link_libraries(unimux_module PUBLIC unimux_algorithm unimux_device)
target_include_directories(unimux_module PUBLIC ${UNIMUX_INCLUDE_ROOT})
add_library(unimux::module ALIAS unimux_module)
set_target_properties(unimux_module PROPERTIES EXPORT_NAME module)

# ---- 安装与导出 -------------------------------------------------------
# 只装主机侧 target:unimux_pal_stm32 依赖外部 stm32cubemx target,
# 装进去会让 find_package 的用户拿到一个解析不了的依赖。
# 放在后端分支之前:主机工程(没有 stm32cubemx)会在分支里 return()。
# INTERFACE 库没有 ARCHIVE 产物,所以和 STATIC 库分开两条 install(TARGETS)。
install(TARGETS unimux_core unimux_device unimux_module
        EXPORT unimuxTargets
        ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
        INCLUDES DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(TARGETS unimux_algorithm unimux_system unimux_pal_ports
        EXPORT unimuxTargets
        INCLUDES DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(DIRECTORY include/ DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
install(EXPORT unimuxTargets
        NAMESPACE unimux::
        DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/unimux)

# find_package(unimux) 需要 Config 文件;只有 install(EXPORT) 是不够的。
# 没有 project(),所以 write_basic_package_version_file 的 VERSION 必须显式给。
configure_package_config_file(
        ${CMAKE_CURRENT_SOURCE_DIR}/cmake/unimuxConfig.cmake.in
        ${CMAKE_CURRENT_BINARY_DIR}/unimuxConfig.cmake
        INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/unimux)
write_basic_package_version_file(
        ${CMAKE_CURRENT_BINARY_DIR}/unimuxConfigVersion.cmake
        VERSION ${UNIMUX_VERSION}
        COMPATIBILITY SameMajorVersion)
install(FILES ${CMAKE_CURRENT_BINARY_DIR}/unimuxConfig.cmake
              ${CMAKE_CURRENT_BINARY_DIR}/unimuxConfigVersion.cmake
        DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/unimux)

# ---- API 文档 --------------------------------------------------------
# Doxygen 只在主机侧生成:固件工程是交叉编译,用不到。
# 找不到 doxygen 时静默跳过,不阻塞配置。生成物落在仓库的 docs/api/ 下,便于随仓库发布;
# 警告日志留在构建树,不进发布目录。
# 图形需要 graphviz 的 dot 在 PATH 上;没有时 doxygen 退化成无图,不会报错。
# 必须放在后端分支之前:主机工程没有 stm32cubemx,会在分支里 return()。
if(NOT CMAKE_CROSSCOMPILING)
    find_package(Doxygen QUIET)
    if(DOXYGEN_EXECUTABLE)
        set(UNIMUX_DOC_OUTPUT_DIR ${CMAKE_CURRENT_SOURCE_DIR}/docs/api)
        set(UNIMUX_DOC_WARN_LOG ${CMAKE_CURRENT_BINARY_DIR}/doxygen-warnings.log)
        # 顶栏仓库链接与 dot 路径都是可选的:留空时顶栏不渲染链接、dot 走 PATH。
        set(UNIMUX_DOC_REPO_URL "" CACHE STRING "文档顶栏仓库链接(留空则不显示)")
        set(UNIMUX_DOT_PATH "" CACHE STRING "graphviz dot 所在目录(留空则走 PATH)")
        # Doxyfile.in 的 HTML_EXTRA_FILES 引用这份生成物,所以必须先于 Doxyfile 展开。
        configure_file(${CMAKE_CURRENT_SOURCE_DIR}/docs/doxygen/repo-url.js.in
                       ${CMAKE_CURRENT_BINARY_DIR}/unimux-repo-url.js @ONLY)
        configure_file(${CMAKE_CURRENT_SOURCE_DIR}/Doxyfile.in
                       ${CMAKE_CURRENT_BINARY_DIR}/Doxyfile @ONLY)
        add_custom_target(docs
                COMMAND ${DOXYGEN_EXECUTABLE} ${CMAKE_CURRENT_BINARY_DIR}/Doxyfile
                WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
                COMMENT "生成 API 文档到 ${UNIMUX_DOC_OUTPUT_DIR}"
                VERBATIM)
        # 函数速览数据:doxygen 跑完后从产物里聚合出 docs/api/ux-members.js,
        # 首页与各模块页的速览面板由 topbar.js 按需加载。找不到 Python 时跳过:
        # topbar.js 拿不到这份数据就不渲染面板,页面仍是原生文档,不会报错。
        find_package(Python3 COMPONENTS Interpreter QUIET)
        if(Python3_Interpreter_FOUND)
            add_custom_command(TARGET docs POST_BUILD
                    COMMAND ${Python3_EXECUTABLE}
                            ${CMAKE_CURRENT_SOURCE_DIR}/docs/doxygen/gen-members.py
                            --api-dir ${UNIMUX_DOC_OUTPUT_DIR}
                            --out ${UNIMUX_DOC_OUTPUT_DIR}/ux-members.js
                    COMMENT "生成函数速览数据 ${UNIMUX_DOC_OUTPUT_DIR}/ux-members.js"
                    VERBATIM)
        endif()
    endif()
endif()

# 主机工程可使用平台无关目标，HAL 后端由板卡工程提供。
if(UNIMUX_STM32_BACKEND STREQUAL "HAL2")
    set(UNIMUX_HAL2_SOURCES
            ${CMAKE_CURRENT_SOURCE_DIR}/pal/platform/stm32/stm32_clock.cpp
            ${CMAKE_CURRENT_SOURCE_DIR}/pal/platform/stm32/hal2/stm32_adc.cpp
            ${CMAKE_CURRENT_SOURCE_DIR}/pal/platform/stm32/hal2/stm32_exti.cpp
            ${CMAKE_CURRENT_SOURCE_DIR}/pal/platform/stm32/hal2/stm32_fdcan.cpp
            ${CMAKE_CURRENT_SOURCE_DIR}/pal/platform/stm32/hal2/stm32_flash.cpp
            ${CMAKE_CURRENT_SOURCE_DIR}/pal/platform/stm32/hal2/stm32_gpio.cpp
            ${CMAKE_CURRENT_SOURCE_DIR}/pal/platform/stm32/hal2/stm32_i2c.cpp
            ${CMAKE_CURRENT_SOURCE_DIR}/pal/platform/stm32/hal2/stm32_pwm.cpp
            ${CMAKE_CURRENT_SOURCE_DIR}/pal/platform/stm32/hal2/stm32_spi.cpp
            ${CMAKE_CURRENT_SOURCE_DIR}/pal/platform/stm32/hal2/stm32_uart.cpp
            ${CMAKE_CURRENT_SOURCE_DIR}/pal/platform/stm32/hal2/stm32_watchdog.cpp)
    if(UNIMUX_STM32_USB_CDC)
        list(APPEND UNIMUX_HAL2_SOURCES
                ${CMAKE_CURRENT_SOURCE_DIR}/pal/platform/stm32/hal2/stm32_usb_cdc.cpp)
    endif()
    if(TARGET stm32cubemx)
        # 工程提供 stm32cubemx target:SDK 头文件与芯片宏能挂到后端库上,
        # 源码只编译一次,后端形状与 HAL1 一致。
        add_library(unimux_pal_stm32_hal2 STATIC ${UNIMUX_HAL2_SOURCES})
        target_link_libraries(unimux_pal_stm32_hal2 PUBLIC unimux_pal_ports stm32cubemx)
        target_compile_definitions(unimux_pal_stm32_hal2 PUBLIC UNIMUX_STM32_C5 UNIMUX_HAL2)
        if(UNIMUX_STM32_USB_CDC)
            target_compile_definitions(unimux_pal_stm32_hal2 PUBLIC UNIMUX_STM32_USB_CDC)
        endif()
    else()
        # CubeMX2 把 SDK 头文件、芯片宏与预包含文件挂在固件目标上,且不提供 stm32cubemx target:
        # 源码只能留在消费方上下文里编译,否则找不到 SDK 头文件。
        add_library(unimux_pal_stm32_hal2 INTERFACE)
        target_sources(unimux_pal_stm32_hal2 INTERFACE ${UNIMUX_HAL2_SOURCES})
        target_link_libraries(unimux_pal_stm32_hal2 INTERFACE unimux_pal_ports)
        target_compile_definitions(unimux_pal_stm32_hal2 INTERFACE UNIMUX_STM32_C5 UNIMUX_HAL2)
        if(UNIMUX_STM32_USB_CDC)
            target_compile_definitions(unimux_pal_stm32_hal2 INTERFACE UNIMUX_STM32_USB_CDC)
        endif()
    endif()
    set(UNIMUX_PAL_STM32_BACKEND unimux_pal_stm32_hal2)
    # Standalone libraries must match the firmware floating-point ABI as well.
    target_compile_options(unimux_core PUBLIC ${CPU_FLAGS})
elseif(UNIMUX_STM32_BACKEND AND NOT UNIMUX_STM32_BACKEND STREQUAL "HAL1")
    message(FATAL_ERROR "Unknown UNIMUX_STM32_BACKEND: ${UNIMUX_STM32_BACKEND}")
elseif(NOT TARGET stm32cubemx)
    return()
else()
    add_library(unimux_pal_stm32_hal1 STATIC
            pal/platform/stm32/hal1/stm32_adc.cpp
            pal/platform/stm32/stm32_atomic_shim.cpp
            pal/platform/stm32/hal1/stm32_bxcan.cpp
            pal/platform/stm32/hal1/stm32_fdcan.cpp
            pal/platform/stm32/hal1/stm32_flash.cpp
            pal/platform/stm32/stm32_clock.cpp
            pal/platform/stm32/hal1/stm32_exti.cpp
            pal/platform/stm32/hal1/stm32_gpio.cpp
            pal/platform/stm32/hal1/stm32_i2c.cpp
            pal/platform/stm32/hal1/stm32_pwm.cpp
            pal/platform/stm32/hal1/stm32_spi.cpp
            pal/platform/stm32/hal1/stm32_uart.cpp
            pal/platform/stm32/hal1/stm32_timer.cpp
            pal/platform/stm32/hal1/stm32_watchdog.cpp
    )
    target_link_libraries(unimux_pal_stm32_hal1 PUBLIC unimux_pal_ports stm32cubemx)
    target_compile_features(unimux_pal_stm32_hal1 PUBLIC cxx_std_20)
    # 使用方通过 platform.hpp 选择后端,不需要自己写宏。
    target_compile_definitions(unimux_pal_stm32_hal1 PUBLIC UNIMUX_HAL1)
    # USB CDC 后端依赖工程的 USB 设备栈(usbd_cdc.h),没启用就不编、不暴露别名。
    if(UNIMUX_STM32_USB_CDC)
        target_sources(unimux_pal_stm32_hal1 PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/pal/platform/stm32/hal1/stm32_usb_cdc.cpp)
        target_compile_definitions(unimux_pal_stm32_hal1 PUBLIC UNIMUX_STM32_USB_CDC)
    endif()

    # 从 CubeMX 的设备宏推断芯片系列,实现文件不写死型号。
    get_target_property(UNIMUX_CUBE_DEFINITIONS stm32cubemx INTERFACE_COMPILE_DEFINITIONS)
    if(UNIMUX_CUBE_DEFINITIONS MATCHES "STM32H7")
        set(UNIMUX_STM32_SERIES UNIMUX_STM32_H7)
    elseif(UNIMUX_CUBE_DEFINITIONS MATCHES "STM32H5")
        set(UNIMUX_STM32_SERIES UNIMUX_STM32_H5)
    elseif(UNIMUX_CUBE_DEFINITIONS MATCHES "STM32U5")
        set(UNIMUX_STM32_SERIES UNIMUX_STM32_U5)
    elseif(UNIMUX_CUBE_DEFINITIONS MATCHES "STM32F1")
        set(UNIMUX_STM32_SERIES UNIMUX_STM32_F1)
    elseif(UNIMUX_CUBE_DEFINITIONS MATCHES "STM32F2")
        set(UNIMUX_STM32_SERIES UNIMUX_STM32_F2)
    elseif(UNIMUX_CUBE_DEFINITIONS MATCHES "STM32F3")
        set(UNIMUX_STM32_SERIES UNIMUX_STM32_F3)
    elseif(UNIMUX_CUBE_DEFINITIONS MATCHES "STM32F4")
        set(UNIMUX_STM32_SERIES UNIMUX_STM32_F4)
    elseif(UNIMUX_CUBE_DEFINITIONS MATCHES "STM32F7")
        set(UNIMUX_STM32_SERIES UNIMUX_STM32_F7)
    elseif(UNIMUX_CUBE_DEFINITIONS MATCHES "STM32G4")
        set(UNIMUX_STM32_SERIES UNIMUX_STM32_G4)
    elseif(UNIMUX_CUBE_DEFINITIONS MATCHES "STM32L4")
        set(UNIMUX_STM32_SERIES UNIMUX_STM32_L4)
    elseif(UNIMUX_CUBE_DEFINITIONS MATCHES "STM32L5")
        set(UNIMUX_STM32_SERIES UNIMUX_STM32_L5)
    elseif(UNIMUX_CUBE_DEFINITIONS MATCHES "STM32L1")
        set(UNIMUX_STM32_SERIES UNIMUX_STM32_L1)
    elseif(UNIMUX_CUBE_DEFINITIONS MATCHES "STM32L0")
        set(UNIMUX_STM32_SERIES UNIMUX_STM32_L0)
    elseif(UNIMUX_CUBE_DEFINITIONS MATCHES "STM32G0")
        set(UNIMUX_STM32_SERIES UNIMUX_STM32_G0)
    elseif(UNIMUX_CUBE_DEFINITIONS MATCHES "STM32U0")
        set(UNIMUX_STM32_SERIES UNIMUX_STM32_U0)
    elseif(UNIMUX_CUBE_DEFINITIONS MATCHES "STM32F0")
        set(UNIMUX_STM32_SERIES UNIMUX_STM32_F0)
    else()
        message(FATAL_ERROR "无法从 stm32cubemx 的设备宏推断 STM32 系列: ${UNIMUX_CUBE_DEFINITIONS}")
    endif()
    target_compile_definitions(unimux_pal_stm32_hal1 PUBLIC ${UNIMUX_STM32_SERIES})
    set(UNIMUX_PAL_STM32_BACKEND unimux_pal_stm32_hal1)
endif()

# 公开目标统一为 INTERFACE:消费方只链接 unimux_pal_stm32,
# 不感知后端是 HAL1 静态库、HAL2 静态库,还是 CubeMX2 下的 HAL2 INTERFACE 源文件。
add_library(unimux_pal_stm32 INTERFACE)
target_link_libraries(unimux_pal_stm32 INTERFACE ${UNIMUX_PAL_STM32_BACKEND})
add_library(unimux::pal_stm32 ALIAS unimux_pal_stm32)
