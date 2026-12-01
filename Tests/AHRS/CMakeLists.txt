cmake_minimum_required(VERSION 3.22)
project(AHRS_Host_Tests LANGUAGES CXX)
enable_testing()

# arm_math 的 host 桩:AHRS 包装层的 include 链会经 AHRS_QuaternionEKF.h -> KalmanFilter.h 拉进 arm_math.h
add_library(ahrs_host_arm_math STATIC ../Host/arm_math.cpp)
target_include_directories(ahrs_host_arm_math PUBLIC ../Host)
target_compile_features(ahrs_host_arm_math PUBLIC cxx_std_17)

add_executable(AHRS_Test
        AHRS_Test.cpp
        ../../Algorithm/AHRS/6D_ESKF/Src/AHRS_6D_ESKF.cpp
        ../../Algorithm/AHRS/Mahony/Src/AHRS_Mahony.cpp
        ../../Algorithm/AHRS/QuaternionEKF/Src/AHRS_QuaternionEKF.cpp
        ../../Algorithm/AHRS/VQF/Src/AHRS_VQF.cpp
        ../../Algorithm/Src/KalmanFilter.cpp
        ../../Algorithm/Src/QuaternionMath.cpp)
target_link_libraries(AHRS_Test PRIVATE ahrs_host_arm_math)
target_include_directories(AHRS_Test PRIVATE
        ../../Algorithm/AHRS/Inc
        ../../Algorithm/AHRS/6D_ESKF/Inc
        ../../Algorithm/AHRS/Mahony/Inc
        ../../Algorithm/AHRS/QuaternionEKF/Inc
        ../../Algorithm/AHRS/VQF/Inc
        ../../Algorithm/Inc)
target_compile_features(AHRS_Test PRIVATE cxx_std_17)
target_compile_options(AHRS_Test PRIVATE -Wall -Wextra -Werror -UNDEBUG)
add_test(NAME AHRS_Test COMMAND AHRS_Test)
