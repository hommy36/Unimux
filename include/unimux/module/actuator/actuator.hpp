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
 * @brief unimux 库文件:include/unimux/module/actuator/actuator.hpp
================================================================================
 */
#pragma once

#include "unimux/algorithm/controller/pid.hpp"
#include "unimux/device/actuator/motor/motor.hpp"
#include "unimux/core/status.hpp"
#include "unimux/core/time.hpp"

#include <chrono>
#include <cstdint>

// 执行器模块:目标 + 反馈 + dt → 电机命令。
//
// 分层原则是控制律放这里、协议放 Device:
//   只有大疆的反馈是统一的 MotorFeedback(单圈位置、输出端速度、电流)。
//   达妙、灵足、宇树舵机各自有反馈结构体(多出故障字、模式、母线电压等型号专属字段),
//   装配层要把它们转成 MotorFeedback 再喂给 Actuator。
//   命令侧四个驱动归一到同一个五元组:力矩 / 位置 / 速度 / Kp / Kd。
//   驱动侧统一提供 set_torque 与 set_mit:
//     - 大疆没有板载 PD,set_mit 用反馈做软件 PD,set_torque 按力矩常数折算电流
//     - 达妙、宇树舵机原生命中 MIT
//     - 灵足 EL05 / RS 的力矩前馈在运控帧 ID 的 bit23~8,数据区放位置/速度/Kp/Kd
//
// 单圈位置在这里展开成多圈。Device 层只报单圈角,多圈是控制语义,
// 不该让每个驱动各写一遍。
//
// 不持有设备、不建任务、不发 CAN。update 只算,发送由装配层决定。
namespace unimux::module
{
enum class ActuatorMode : std::uint8_t
{
    Coast = 0,    // 不输出,上层应失能或滑行
    Torque,       // 直出力矩
    Velocity,     // 速度环 → 力矩
    Position,     // 位置环 → 速度目标 → 速度环 → 力矩
    MIT,          // 位置/速度/Kp/Kd 透传,力矩由电机内部 PD 计算
};

struct ActuatorGains
{
    float kp{0.0f};
    float ki{0.0f};
    float kd{0.0f};
};

struct ActuatorParams
{
    ActuatorMode mode{ActuatorMode::Coast};
    ActuatorGains velocity_gains{};
    ActuatorGains position_gains{};
    core::Nm torque_limit{10.0f};         // 速度环输出限幅,也是力矩模式的手动限幅
    core::Radps velocity_limit{30.0f};    // 位置环输出限幅
    core::Duration online_timeout{std::chrono::milliseconds{100}};
};

// 目标。只用当前模式需要的字段,其余忽略。
// position 是多圈位置:0 为上电位置,可正可负。
// kp / kd 保持裸 float:MIT 增益没有干净的单位(取决于电机内部 PD 的标度)。
struct ActuatorTarget
{
    core::Nm torque{};
    core::Radps velocity{};
    core::Rad position{};
    float kp{0.0f};
    float kd{0.0f};
};

// 命令。is_active 为 false 时其余字段无意义,上层应视为不输出。
struct ActuatorCommand
{
    core::Nm torque{};
    core::Rad position{};
    core::Radps velocity{};
    float kp{0.0f};
    float kd{0.0f};
    bool is_active{false};
};

class Actuator
{
public:
    explicit Actuator(const ActuatorParams &params);

    // 推进一拍。反馈无效返回 NotReady,超过 online_timeout 返回 Timeout,
    // dt 非法返回 InvalidArgument,计算结果非有限返回 OutOfRange;
    // 这些情况下命令置为不输出。Coast 模式返回 Ok 但 is_active 为 false。
    // 反馈的 version 与上一拍相同(这一拍没有新帧)时返回 NotReady,命令保持
    // 上一拍的值不清空:重复帧不是故障,清零会让力矩在两帧之间掉一拍。
    // version 为 0 表示装配层没填版本,不做这项检查。
    // dt 用 core::Duration 而不是 float:它和 target 里的量并排出现,
    // 裸 float 会让「1 ms 当 1 s 传」这类错误编译器一声不响。
    [[nodiscard]] core::Status update(const ActuatorTarget &target,
                                      const device::MotorFeedback &feedback,
                                      core::TimePoint now, core::Duration dt) noexcept;

    // 切换模式会清积分,避免上一模式积累的积分带进新环路。
    void set_mode(ActuatorMode mode) noexcept;

    [[nodiscard]] ActuatorMode mode() const noexcept
    {
        return params_.mode;
    }

    [[nodiscard]] const ActuatorCommand &command() const noexcept
    {
        return command_;
    }

    // 展开后的多圈位置。
    [[nodiscard]] core::Rad position_multi_turn() const noexcept
    {
        return core::Rad{position_multi_turn_rad_};
    }

    void reset() noexcept;

private:
    ActuatorParams params_;
    algorithm::PID velocity_pid_;
    algorithm::PID position_pid_;

    ActuatorCommand command_{};
    float position_multi_turn_rad_{0.0f};
    float last_single_turn_rad_{0.0f};
    bool has_feedback_{false};
    std::uint32_t last_feedback_version_{0U};
};
}    // namespace unimux::module
