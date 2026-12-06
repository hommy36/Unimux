cmake_minimum_required(VERSION 3.22)
project(Filter_Probe CXX)

# 滤波器横向对比探针:同一份输入喂给四个姿态后端(各构造门控开/关两档),比精度与拒收比例。
# 只用 unimux 里的实现与本目录的桩,不依赖任何外部工程。
#
# 为什么必须用 MSVC:6D ESKF 内核用到 <optional>,仓库自带那份 MinGW 6.3 编不了。
#   cmake -S Tests/Probe -B build/Probe -G "Visual Studio 17 2022" -A x64
#   cmake --build build/Probe --config Release && build/Probe/Release/Filter_Probe.exe

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_executable(Filter_Probe
        Filter_Probe.cpp
        ../tests_host/arm_math.cpp                                   # CMSIS-DSP 的 host 桩
        ../algorithm/ahrs/6D_ESKF/Src/AHRS_6D_ESKF.cpp
        ../algorithm/ahrs/Mahony/Src/AHRS_Mahony.cpp
        ../algorithm/ahrs/QuaternionEKF/Src/AHRS_QuaternionEKF.cpp
        ../algorithm/ahrs/VQF/Src/AHRS_VQF.cpp
        ../algorithm/src/KalmanFilter.cpp
        ../algorithm/src/QuaternionMath.cpp
)

target_include_directories(Filter_Probe PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}
        ../tests_host
        ../algorithm/inc
        ../algorithm/ahrs/Inc
        ../algorithm/ahrs/6D_ESKF/Inc
        ../algorithm/ahrs/Mahony/Inc
        ../algorithm/ahrs/QuaternionEKF/Inc
        ../algorithm/ahrs/VQF/Inc
)

target_compile_definitions(Filter_Probe PRIVATE _USE_MATH_DEFINES)
target_compile_options(Filter_Probe PRIVATE /utf-8)   # 源码是 UTF-8,否则 MSVC 按 GBK 读会截断中文注释
