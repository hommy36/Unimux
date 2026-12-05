#pragma once

#include "Controller/pid.hpp"
#include "Motor/motor.hpp"
#include "status.hpp"
#include "time.hpp"

#include <chrono>
#include <cstdint>

// 执行器模块:目标 + 反馈 + dt → 电机命令。
//
// 分层原则是控制律放这里、协议放 Device:
//   大疆、达妙、灵足、宇树舵机的反馈已经是统一的 MotorFeedback
//   (单圈位置、输出端速度、电流),命令也归一到同一个五元组:
//   力矩 / 位置 / 速度 / Kp / Kd。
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
    float torque_limit_nm{10.0f};         // 速度环输出限幅,也是力矩模式的手动限幅
    float velocity_limit_radps{30.0f};    // 位置环输出限幅
    core::Duration online_timeout{std::chrono::milliseconds{100}};
};

// 目标。只用当前模式需要的字段,其余忽略。
// position_rad 是多圈位置:0 为上电位置,可正可负。
struct ActuatorTarget
{
    float torque_nm{0.0f};
    float velocity_radps{0.0f};
    float position_rad{0.0f};
    float kp{0.0f};
    float kd{0.0f};
};

// 命令。is_active 为 false 时其余字段无意义,上层应视为不输出。
struct ActuatorCommand
{
    float torque_nm{0.0f};
    float position_rad{0.0f};
    float velocity_radps{0.0f};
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
    [[nodiscard]] core::Status update(const ActuatorTarget &target,
                                      const device::MotorFeedback &feedback,
                                      core::TimePoint now, float dt) noexcept;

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

    // 展开后的多圈位置,单位 rad。
    [[nodiscard]] float position_multi_turn_rad() const noexcept
    {
        return position_multi_turn_rad_;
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
};
}    // namespace unimux::module
