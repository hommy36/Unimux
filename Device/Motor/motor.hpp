#pragma once
#include "time.hpp"
#include <cstdint>

namespace unimux::device
{
// 电机反馈。位置是电机轴单圈角,速度是输出轴,电流是电机电流。
struct MotorFeedback
{
    float position_rad{};
    float velocity_radps{};
    float current_a{};
    float temperature_c{};
    core::TimePoint timestamp{};
    bool is_valid{};
};

// 所有电机驱动提供同一组写命令,装配层不必区分型号:
//
//   bool set_torque(float torque_nm) noexcept;
//   void set_mit(float position_rad, float velocity_radps, float torque_nm,
//                float kp, float kd) noexcept;
//
// 参数顺序固定为 MIT 报文顺序。设备协议没有力矩字段时忽略该参数,
// 没有内部 PD 时用反馈做软件 PD。
// set_torque 返回 false 表示该驱动无法直出力矩,目标保持不变,
// 调用方应在初始化时检查一次而不是每拍检查。
}    // namespace unimux::device
