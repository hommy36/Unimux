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
 * @brief unimux 库文件:device/actuator/motor/damiao_motor.cpp
================================================================================
 */
#include "unimux/device/actuator/motor/damiao_motor.hpp"

#include <cmath>
#include <cstddef>

namespace unimux::device
{
namespace
{
constexpr std::uint8_t CMD_ENABLE = 0xFCU;
constexpr std::uint8_t CMD_DISABLE = 0xFDU;
constexpr std::uint8_t CMD_CLEAR_ERROR = 0xFBU;
constexpr std::uint8_t POSITION_BITS = 16U;
constexpr std::uint8_t VELOCITY_BITS = 12U;
constexpr std::uint8_t TORQUE_BITS = 12U;
constexpr std::uint8_t GAIN_BITS = 12U;

std::uint16_t float_to_uint(float value, float min_value, float max_value,
                            std::uint8_t bits) noexcept
{
    if (value > max_value)
    {
        value = max_value;
    }
    else if (value < min_value)
    {
        value = min_value;
    }
    const float span = max_value - min_value;
    return static_cast<std::uint16_t>(
        std::lround((value - min_value) * static_cast<float>((1UL << bits) - 1U) / span));
}

float uint_to_float(std::uint16_t value, float min_value, float max_value,
                    std::uint8_t bits) noexcept
{
    const float span = max_value - min_value;
    return static_cast<float>(value) * span / static_cast<float>((1UL << bits) - 1U) + min_value;
}
}    // namespace

DaMiaoMotor::DaMiaoMotor(pal::CANPort &can, const DaMiaoMotorConfig &config) noexcept
    : can_{can}, config_{config}
{
}

core::Status DaMiaoMotor::enable() noexcept
{
    const core::Status status = send_special(CMD_ENABLE);
    if (status.is_ok())
    {
        is_enabled_ = true;
    }
    return status;
}

core::Status DaMiaoMotor::disable() noexcept
{
    const core::Status status = send_special(CMD_DISABLE);
    if (status.is_ok())
    {
        is_enabled_ = false;
        target_position_rad_ = 0.0f;
        target_velocity_radps_ = 0.0f;
        target_torque_nm_ = 0.0f;
        target_kp_ = 0.0f;
        target_kd_ = 0.0f;
    }
    return status;
}

core::Status DaMiaoMotor::clear_fault() noexcept
{
    return send_special(CMD_CLEAR_ERROR);
}

void DaMiaoMotor::set_mit(core::Rad position, core::Radps velocity, core::Nm torque,
                          float kp, float kd) noexcept
{
    target_position_rad_ = position.rad;
    target_velocity_radps_ = velocity.radps;
    target_torque_nm_ = torque.nm;
    target_kp_ = kp;
    target_kd_ = kd;
}

bool DaMiaoMotor::set_torque(core::Nm torque) noexcept
{
    set_mit(core::Rad{}, core::Radps{}, torque, 0.0f, 0.0f);
    return true;
}

core::Status DaMiaoMotor::send(core::TimePoint now) noexcept
{
    if (!is_online(now))
    {
        if (has_requested_enable_ && now - last_enable_ < ENABLE_RETRY_INTERVAL)
        {
            return {core::StatusCode::NotReady, core::Source::Device};
        }
        last_enable_ = now;
        has_requested_enable_ = true;
        return enable();
    }

    pal::CANFrame frame{};
    if (!pack_mit(frame))
    {
        return {core::StatusCode::InvalidArgument, core::Source::Device};
    }
    return can_.send(frame, std::chrono::milliseconds{1});
}

bool DaMiaoMotor::feed(const pal::CANFrame &frame, core::TimePoint now) noexcept
{
    if (config_.master_id == 0U || frame.id.is_extended ||
        frame.id.value != config_.master_id || frame.size < 8U)
    {
        return false;
    }

    const std::uint16_t position_raw =
        static_cast<std::uint16_t>(static_cast<std::uint16_t>(frame.data[1]) << 8U |
                                   frame.data[2]);
    const std::uint16_t velocity_raw = static_cast<std::uint16_t>(
        static_cast<std::uint16_t>(frame.data[3]) << 4U | (frame.data[4] >> 4U));
    const std::uint16_t torque_raw = static_cast<std::uint16_t>(
        (static_cast<std::uint16_t>(frame.data[4] & 0x0FU) << 8U) | frame.data[5]);

    const float direction = config_.is_inverted ? -1.0f : 1.0f;

    DaMiaoMotorFeedback sample{};
    sample.position_rad = uint_to_float(position_raw, -config_.type.position_max_rad,
                                        config_.type.position_max_rad, POSITION_BITS) *
                          direction;
    sample.velocity_radps = uint_to_float(velocity_raw, -config_.type.velocity_max_radps,
                                          config_.type.velocity_max_radps, VELOCITY_BITS) *
                            direction;
    sample.torque_nm = uint_to_float(torque_raw, -config_.type.torque_max_nm,
                                     config_.type.torque_max_nm, TORQUE_BITS) *
                       direction;
    sample.fault = static_cast<std::uint8_t>(frame.data[0] >> 4U);
    sample.mos_temperature_c = static_cast<float>(frame.data[6]);
    sample.rotor_temperature_c = static_cast<float>(frame.data[7]);
    sample.timestamp = now;
    sample.is_valid = true;

    state_ = sample;

    ++feedback_version_;
    return true;
}

DaMiaoMotorFeedback DaMiaoMotor::feedback() const noexcept
{
    return state_;
}

std::uint32_t DaMiaoMotor::feedback_version() const noexcept
{
    return feedback_version_;
}

bool DaMiaoMotor::is_online(core::TimePoint now) const noexcept
{
    return state_.is_valid && !core::is_stale(state_.timestamp, now, config_.online_timeout);
}

bool DaMiaoMotor::is_enabled() const noexcept
{
    return is_enabled_;
}

std::uint8_t DaMiaoMotor::device_id() const noexcept
{
    return config_.device_id;
}

std::uint8_t DaMiaoMotor::master_id() const noexcept
{
    return config_.master_id;
}

core::Status DaMiaoMotor::send_special(std::uint8_t command) noexcept
{
    pal::CANFrame frame{};
    frame.id = pal::CANId{config_.device_id, false};
    frame.size = 8U;
    for (std::size_t index = 0U; index < 7U; ++index)
    {
        frame.data[index] = 0xFFU;
    }
    frame.data[7] = command;
    return can_.send(frame, std::chrono::milliseconds{1});
}

bool DaMiaoMotor::pack_mit(pal::CANFrame &frame) const noexcept
{
    if (config_.device_id == 0U || config_.type.position_max_rad <= 0.0f ||
        config_.type.velocity_max_radps <= 0.0f || config_.type.torque_max_nm <= 0.0f)
    {
        return false;
    }

    const float direction = config_.is_inverted ? -1.0f : 1.0f;
    const std::uint16_t position = float_to_uint(
        target_position_rad_ * direction, -config_.type.position_max_rad,
        config_.type.position_max_rad, POSITION_BITS);
    const std::uint16_t velocity = float_to_uint(
        target_velocity_radps_ * direction, -config_.type.velocity_max_radps,
        config_.type.velocity_max_radps, VELOCITY_BITS);
    const std::uint16_t torque = float_to_uint(
        target_torque_nm_ * direction, -config_.type.torque_max_nm,
        config_.type.torque_max_nm, TORQUE_BITS);
    const std::uint16_t kp = float_to_uint(target_kp_, 0.0f, MIT_KP_MAX, GAIN_BITS);
    const std::uint16_t kd = float_to_uint(target_kd_, 0.0f, MIT_KD_MAX, GAIN_BITS);

    frame.id = pal::CANId{config_.device_id, false};
    frame.size = 8U;
    frame.data[0] = static_cast<std::uint8_t>(position >> 8U);
    frame.data[1] = static_cast<std::uint8_t>(position & 0xFFU);
    frame.data[2] = static_cast<std::uint8_t>(velocity >> 4U);
    frame.data[3] = static_cast<std::uint8_t>(
        (static_cast<std::uint16_t>(velocity & 0x0FU) << 4U) | (kp >> 8U));
    frame.data[4] = static_cast<std::uint8_t>(kp & 0xFFU);
    frame.data[5] = static_cast<std::uint8_t>(kd >> 4U);
    frame.data[6] = static_cast<std::uint8_t>(
        (static_cast<std::uint16_t>(kd & 0x0FU) << 4U) | (torque >> 8U));
    frame.data[7] = static_cast<std::uint8_t>(torque & 0xFFU);
    return true;
}
}    // namespace unimux::device
