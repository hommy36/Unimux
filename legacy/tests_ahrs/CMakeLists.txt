cmake_minimum_required(VERSION 3.22)
project(AHRS_Host_Tests LANGUAGES CXX)
enable_testing()

# arm_math 的 host 桩:AHRS 包装层的 include 链会经 AHRS_QuaternionEKF.h -> KalmanFilter.h 拉进 arm_math.h
add_library(ahrs_host_arm_math STATIC ../tests_host/arm_math.cpp)
target_include_directories(ahrs_host_arm_math PUBLIC ../tests_host)
target_compile_features(ahrs_host_arm_math PUBLIC cxx_std_17)

add_executable(AHRS_Test
        AHRS_Test.cpp
        ../algorithm/ahrs/6D_ESKF/Src/AHRS_6D_ESKF.cpp
        ../algorithm/ahrs/Mahony/Src/AHRS_Mahony.cpp
        ../algorithm/ahrs/QuaternionEKF/Src/AHRS_QuaternionEKF.cpp
        ../algorithm/ahrs/VQF/Src/AHRS_VQF.cpp
        ../algorithm/src/KalmanFilter.cpp
        ../algorithm/src/QuaternionMath.cpp)
target_link_libraries(AHRS_Test PRIVATE ahrs_host_arm_math)
target_include_directories(AHRS_Test PRIVATE
        ../algorithm/ahrs/Inc
        ../algorithm/ahrs/6D_ESKF/Inc
        ../algorithm/ahrs/Mahony/Inc
        ../algorithm/ahrs/QuaternionEKF/Inc
        ../algorithm/ahrs/VQF/Inc
        ../algorithm/inc)
target_compile_features(AHRS_Test PRIVATE cxx_std_17)
target_compile_options(AHRS_Test PRIVATE -Wall -Wextra -Werror -UNDEBUG)
add_test(NAME AHRS_Test COMMAND AHRS_Test)
