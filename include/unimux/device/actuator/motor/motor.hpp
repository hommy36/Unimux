/**
================================================================================

          ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
          ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
          ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
          ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
          ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
           ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
last update: 2026-12-06
================================================================================
 * @brief unimux 库文件:include/unimux/device/actuator/motor/motor.hpp
================================================================================
 */
#pragma once
#include "unimux/core/time.hpp"
#include "unimux/core/units.hpp"
#include <cstdint>

namespace unimux::device
{
// 电机反馈。位置是电机轴单圈角,速度是输出轴,电流是电机电流。
// 字段用强类型:装配层与模块层拿到的就是这个结构,rad / deg、rpm / radps 混用
// 在编译期就被挡住。驱动内部仍用裸 float 做协议换算,边界只在这里。
//
// version 是反馈帧序号,每解出一帧新反馈加一。大疆的反馈结构就是 MotorFeedback,
// 驱动自己填;达妙、灵足、宇树的反馈是型号专属结构,装配层转换时用
// feedback_version() 填入。module::Actuator 靠它识别重复帧:控制周期短于反馈
// 周期时同一帧会被喂进控制律两次,积分项按同一段 dt 累加两遍。
// 0 表示装配层没有填版本,此时 Actuator 不做重复帧检查。
// 只判相等不判大小,32 位回绕不影响判重。
struct MotorFeedback
{
    core::Rad position{};
    core::Radps velocity{};
    core::Ampere current{};
    core::Cel temperature{};
    core::TimePoint timestamp{};
    std::uint32_t version{};
    bool is_valid{};
};

// 所有电机驱动提供同一组写命令,装配层不必区分型号:
//
//   bool set_torque(core::Nm torque) noexcept;
//   void set_mit(core::Rad position, core::Radps velocity, core::Nm torque,
//                float kp, float kd) noexcept;
//
// 参数顺序固定为 MIT 报文顺序。设备协议没有力矩字段时忽略该参数,
// 没有内部 PD 时用反馈做软件 PD。
// set_torque 返回 false 表示该驱动无法直出力矩,目标保持不变,
// 调用方应在初始化时检查一次而不是每拍检查。
//
// 参数用强类型而不是裸 float:这两个接口允许被越过 module::Actuator 直接调用
// (调参、标定、临时动作),无法保证没有调用方绕开上层封装。
// 五个位置参数里有三个带单位,`set_mit(velocity, position, ...)` 传反编译器
// 一声不响,只能靠类型在编译期拦住。驱动内部仍用裸 float 做协议换算。
}    // namespace unimux::device
