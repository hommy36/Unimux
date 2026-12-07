// ================================================================================
//
//           ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
//           ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
//           ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
//           ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
//           ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
//            ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
//
// ================================================================================
/**
 * @file motor.hpp
 * @brief 定义统一的电机反馈结构与驱动命令契约。
 * @date 2026-12-06
 * @details 这一层只做协议换算,不做控制律:反馈结构是装配层与模块层看到的唯一形状,
 *          命令接口是各型号驱动对外提供的最小公共集合。
 * @note 所有电机驱动提供同一组写命令,装配层不必区分型号:
 *       bool set_torque(core::Nm torque) noexcept;
 *       void set_mit(core::Rad position, core::Radps velocity, core::Nm torque,
 *                    float kp, float kd) noexcept;
 *       参数顺序固定为 MIT 报文顺序。设备协议没有力矩字段时忽略该参数,
 *       没有内部 PD 时用反馈做软件 PD。
 * @note set_torque 返回 false 表示该驱动无法直出力矩,目标保持不变,
 *       调用方应在初始化时检查一次而不是每拍检查。
 * @note 参数用强类型而不是裸 float:这两个接口允许被越过 module::Actuator 直接调用,
 *       调参、标定、临时动作都无法保证不绕开上层封装。五个位置参数里有三个带单位,
 *       set_mit(velocity, position, ...) 传反编译器一声不响,只能靠类型在编译期拦住。
 *       驱动内部仍用裸 float 做协议换算。
 */
#pragma once
#include "unimux/core/time.hpp"
#include "unimux/core/units.hpp"
#include <cstdint>

/**
 * @namespace unimux::device
 * @brief 芯片驱动与协议:把寄存器与报文转成各层可用的数据。
 * @details 依赖 Core 与 Pal/Ports,不出现平台宏、不 include HAL 头。
 *          按装配图里的角色分组:执行器、传感器、桥接与链路。
 */
namespace unimux::device
{
/**
 * @brief 电机反馈
 * @details 位置是电机轴单圈角,速度是输出轴,电流是电机电流。
 *          字段用强类型:装配层与模块层拿到的就是这个结构,rad 与 deg、rpm 与 radps
 *          混用在编译期就被挡住。
 */
struct MotorFeedback
{
    core::Rad position{};            ///< 电机轴单圈位置
    core::Radps velocity{};          ///< 输出轴速度
    core::Ampere current{};          ///< 电机电流
    core::Cel temperature{};         ///< 驱动或电机温度
    core::TimePoint timestamp{};     ///< 这一帧对应的采样时刻
    std::uint32_t version{};         ///< 反馈帧序号,每解出一帧新反馈加一
    bool is_valid{};                 ///< 本帧是否有效
};
}    // namespace unimux::device
