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
 * @brief unimux 库文件:device/actuator/motor/dji_motor.cpp
================================================================================
 */
#include "unimux/device/actuator/motor/dji_motor.hpp"
#include "unimux/core/units.hpp"

#include <cmath>
#include <cstring>

namespace unimux::device
{
namespace
{
constexpr float ENCODER_SPAN = 8192.0f;    // 13 位编码器
constexpr std::uint8_t SLOTS_PER_FRAME = 4U;
constexpr std::size_t MAX_MOTORS = 8U;
constexpr float TWO_PI = 2.0f * core::PI;

float wrap_pi(float angle) noexcept
{
    while (angle > core::PI)
    {
        angle -= TWO_PI;
    }
    while (angle < -core::PI)
    {
        angle += TWO_PI;
    }
    return angle;
}
}    // namespace

DJIMotor::DJIMotor(const DJIMotorConfig &config) noexcept
    : config_{config}
{
    if (config_.device_id >= 1U && config_.device_id <= config_.type.device_id_max)
    {
        feedback_id_ = static_cast<std::uint16_t>(config_.type.feedback_base + config_.device_id);
        command_id_ = config_.device_id <= SLOTS_PER_FRAME ? config_.type.command_id_low
                                                           : config_.type.command_id_high;
        slot_ = static_cast<std::uint8_t>(((config_.device_id - 1U) % SLOTS_PER_FRAME) + 1U);
    }
}

bool DJIMotor::feed(const pal::CANFrame &frame, core::TimePoint now) noexcept
{
    if (feedback_id_ == 0U || frame.id.is_extended || frame.id.value != feedback_id_ ||
        frame.size < 7U)
    {
        return false;
    }

    const std::uint16_t position_raw =
        static_cast<std::uint16_t>(static_cast<std::uint16_t>(frame.data[0]) << 8U | frame.data[1]);
    const auto velocity_raw = static_cast<std::int16_t>(
        static_cast<std::uint16_t>(static_cast<std::uint16_t>(frame.data[2]) << 8U | frame.data[3]));
    const auto current_raw = static_cast<std::int16_t>(
        static_cast<std::uint16_t>(static_cast<std::uint16_t>(frame.data[4]) << 8U | frame.data[5]));

    const float direction = config_.is_inverted ? -1.0f : 1.0f;

    MotorFeedback sample{};
    const core::Deg position_deg{static_cast<float>(position_raw) * (360.0f / ENCODER_SPAN)};
    const core::Rpm velocity_rpm{static_cast<float>(velocity_raw) / config_.type.reduction_ratio};

    sample.position = core::Rad{core::to_rad(position_deg).rad * direction};
    sample.velocity = core::Radps{core::to_radps(velocity_rpm).radps * direction};
    sample.current = core::Ampere{static_cast<float>(current_raw) * config_.type.current_max_a /
                                  config_.type.current_raw_max * direction};
    // M2006 的 C610 反馈帧 DATA[6] 是空字节,读出来不是温度
    sample.temperature = config_.type.has_temperature
                                                      ? core::Cel{static_cast<float>(frame.data[6])}
                                                      : core::Cel{};
    sample.timestamp = now;
    sample.version = feedback_version_ + 1U;
    sample.is_valid = true;

    // 单圈编码器不会自己跨圈,这里按最短角差累加成多圈
    if (!has_position_)
    {
        position_multi_turn_rad_ = sample.position.rad;
        has_position_ = true;
    }
    else
    {
        position_multi_turn_rad_ += wrap_pi(sample.position.rad - last_position_rad_);
    }
    last_position_rad_ = sample.position.rad;

    ++feedback_version_;
    snapshot_.publish(Snapshot{sample, position_multi_turn_rad_, true});
    return true;
}

bool DJIMotor::enable() noexcept
{
    is_enabled_ = true;
    return true;
}

bool DJIMotor::disable() noexcept
{
    is_enabled_ = false;
    target_current_a_ = 0.0f;
    return true;
}

void DJIMotor::set_current_a(float current_a) noexcept
{
    if (!is_enabled_ || !std::isfinite(current_a))
    {
        target_current_a_ = 0.0f;
        return;
    }

    const float limit = config_.type.current_max_a;
    if (current_a > limit)
    {
        current_a = limit;
    }
    else if (current_a < -limit)
    {
        current_a = -limit;
    }
    target_current_a_ = current_a;
}

bool DJIMotor::set_torque(core::Nm torque) noexcept
{
    if (!(config_.type.torque_constant_nm_per_a > 0.0f))
    {
        return false;
    }

    set_current_a(torque.nm / config_.type.torque_constant_nm_per_a);
    return true;
}

void DJIMotor::set_mit(core::Rad position, core::Radps velocity, core::Nm torque,
                       float kp, float kd) noexcept
{
    if (!(config_.type.torque_constant_nm_per_a > 0.0f) ||
        !(config_.type.reduction_ratio > 0.0f) ||
        !std::isfinite(position.rad) || !std::isfinite(velocity.radps) ||
        !std::isfinite(torque.nm) || !std::isfinite(kp) || !std::isfinite(kd))
    {
        target_current_a_ = 0.0f;
        return;
    }

    const Snapshot snap = snapshot_.read();
    if (!snap.has_position)
    {
        target_current_a_ = 0.0f;
        return;
    }

    // 转子多圈角换算到输出轴,与速度和力矩同一坐标系
    const float position_output_rad =
        snap.position_multi_turn_rad / config_.type.reduction_ratio;
    const float position_error_rad = position.rad - position_output_rad;
    const float velocity_error_radps = velocity.radps - snap.feedback.velocity.radps;
    const float torque_output_nm =
        kp * position_error_rad + kd * velocity_error_radps + torque.nm;

    set_current_a(torque_output_nm / config_.type.torque_constant_nm_per_a);
}

core::Rad DJIMotor::position_multi_turn() const noexcept
{
    return core::Rad{snapshot_.read().position_multi_turn_rad};
}

MotorFeedback DJIMotor::feedback() const noexcept
{
    return snapshot_.read().feedback;
}

std::uint32_t DJIMotor::feedback_version() const noexcept
{
    return static_cast<std::uint32_t>(snapshot_.version());
}

bool DJIMotor::is_online(core::TimePoint now) const noexcept
{
    const MotorFeedback state = snapshot_.read().feedback;
    return state.is_valid && !core::is_stale(state.timestamp, now, config_.online_timeout);
}

bool DJIMotor::is_enabled() const noexcept
{
    return is_enabled_;
}

std::uint8_t DJIMotor::device_id() const noexcept
{
    return config_.device_id;
}

std::uint16_t DJIMotor::feedback_id() const noexcept
{
    return feedback_id_;
}

std::uint16_t DJIMotor::command_id() const noexcept
{
    return command_id_;
}

std::uint8_t DJIMotor::slot() const noexcept
{
    return slot_;
}

std::int16_t DJIMotor::command_raw() const noexcept
{
    if (!is_enabled_ || config_.type.current_max_a <= 0.0f || !std::isfinite(target_current_a_))
    {
        return 0;
    }

    // 用户坐标系到硬件坐标系,与反馈的 direction 对应
    const float direction = config_.is_inverted ? -1.0f : 1.0f;
    const float hardware_current_a = target_current_a_ * direction;
    return static_cast<std::int16_t>(hardware_current_a / config_.type.current_max_a *
                                     config_.type.current_raw_max);
}

float DJIMotor::target_current_a() const noexcept
{
    return target_current_a_;
}

DJIMotorBus::DJIMotorBus(pal::CANPort &can) noexcept
    : can_{can}
{
}

core::Status DJIMotorBus::add(DJIMotor &motor) noexcept
{
    using core::Source;
    using core::StatusCode;

    if (motor.slot() == 0U || motor.command_id() == 0U)
    {
        return {StatusCode::InvalidArgument, Source::Device};
    }
    if (count_ >= MAX_MOTORS)
    {
        return {StatusCode::Overflow, Source::Device};
    }

    for (std::size_t index = 0U; index < count_; ++index)
    {
        if (entries_[index].command_id == motor.command_id() &&
            entries_[index].slot == motor.slot())
        {
            return {StatusCode::Busy, Source::Device};
        }
    }

    entries_[count_] = Entry{&motor, motor.command_id(), motor.slot()};
    ++count_;
    return core::Ok;
}

core::Status DJIMotorBus::send() noexcept
{
    struct Group
    {
        std::uint16_t command_id{0U};
        std::uint8_t data[8]{};
        bool is_used{false};
    };

    Group groups[SLOTS_PER_FRAME]{};
    std::size_t group_count = 0U;

    for (std::size_t index = 0U; index < count_; ++index)
    {
        Entry &entry = entries_[index];
        if (entry.motor == nullptr)
        {
            continue;
        }

        Group *group = nullptr;
        for (std::size_t group_index = 0U; group_index < group_count; ++group_index)
        {
            if (groups[group_index].command_id == entry.command_id)
            {
                group = &groups[group_index];
                break;
            }
        }
        if (group == nullptr)
        {
            if (group_count >= SLOTS_PER_FRAME)
            {
                continue;
            }
            group = &groups[group_count];
            group->command_id = entry.command_id;
            group->is_used = true;
            ++group_count;
        }

        const std::int16_t raw = entry.motor->command_raw();
        const std::size_t offset = static_cast<std::size_t>(entry.slot - 1U) * 2U;
        group->data[offset] = static_cast<std::uint8_t>(static_cast<std::uint16_t>(raw) >> 8U);
        group->data[offset + 1U] = static_cast<std::uint8_t>(static_cast<std::uint16_t>(raw) & 0xFFU);
    }

    core::Status first_error = core::Ok;
    for (std::size_t index = 0U; index < group_count; ++index)
    {
        if (!groups[index].is_used)
        {
            continue;
        }

        pal::CANFrame frame{};
        frame.id = pal::CANId{groups[index].command_id, false};
        frame.size = 8U;
        std::memcpy(frame.data, groups[index].data, sizeof(frame.data));

        const core::Status status = can_.send(frame, core::ms{1});
        if (!status.is_ok() && first_error.is_ok())
        {
            first_error = status;
        }
    }
    return first_error;
}

std::size_t DJIMotorBus::count() const noexcept
{
    return count_;
}
}    // namespace unimux::device
