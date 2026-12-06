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
 * @brief unimux 库文件:device/actuator/motor/robostride_motor.cpp
================================================================================
 */
#include "unimux/device/actuator/motor/robostride_motor.hpp"

#include <cstddef>

namespace unimux::device
{
namespace
{
constexpr std::uint8_t TYPE_GET_ID = 0x00U;
constexpr std::uint8_t TYPE_MIT = 0x01U;
constexpr std::uint8_t TYPE_FEEDBACK = 0x02U;
constexpr std::uint8_t TYPE_ENABLE = 0x03U;
constexpr std::uint8_t TYPE_STOP = 0x04U;
constexpr std::uint8_t TYPE_SET_ZERO = 0x06U;

std::uint32_t build_special_id(std::uint8_t type, std::uint8_t master_id,
                               std::uint8_t device_id) noexcept
{
    return (static_cast<std::uint32_t>(type) << 24U) |
           (static_cast<std::uint32_t>(master_id) << 8U) |
           static_cast<std::uint32_t>(device_id);
}

std::uint16_t float_to_uint(float value, float min_value, float max_value) noexcept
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
    return static_cast<std::uint16_t>((value - min_value) * 65535.0f / span + 0.5f);
}

float uint_to_float(std::uint16_t value, float min_value, float max_value) noexcept
{
    const float span = max_value - min_value;
    return static_cast<float>(value) * span / 65535.0f + min_value;
}

std::uint16_t decode_be16(const std::uint8_t *data) noexcept
{
    return static_cast<std::uint16_t>(static_cast<std::uint16_t>(data[0]) << 8U | data[1]);
}
}    // namespace

RoboStrideMotor::RoboStrideMotor(pal::CANPort &can, const RoboStrideMotorConfig &config) noexcept
    : can_{can}, config_{config}
{
}

core::Status RoboStrideMotor::enable() noexcept
{
    const core::Status status = send_special(TYPE_ENABLE, nullptr);
    if (status.is_ok())
    {
        is_enabled_ = true;
    }
    return status;
}

core::Status RoboStrideMotor::disable() noexcept
{
    const core::Status status = send_special(TYPE_STOP, nullptr);
    if (status.is_ok())
    {
        is_enabled_ = false;
        target_kp_ = 0.0f;
        target_kd_ = 0.0f;
        target_velocity_radps_ = 0.0f;
    }
    return status;
}

core::Status RoboStrideMotor::clear_fault() noexcept
{
    const std::uint8_t data[8] = {0x01U, 0U, 0U, 0U, 0U, 0U, 0U, 0U};
    return send_special(TYPE_STOP, data);
}

core::Status RoboStrideMotor::set_zero() noexcept
{
    const std::uint8_t data[8] = {0x01U, 0U, 0U, 0U, 0U, 0U, 0U, 0U};
    return send_special(TYPE_SET_ZERO, data);
}

void RoboStrideMotor::set_mit(core::Rad position, core::Radps velocity,
                              core::Nm torque, float kp, float kd) noexcept
{
    target_position_rad_ = position.rad;
    target_velocity_radps_ = velocity.radps;
    target_torque_nm_ = torque.nm;
    target_kp_ = kp;
    target_kd_ = kd;
}

bool RoboStrideMotor::set_torque(core::Nm torque) noexcept
{
    set_mit(core::Rad{}, core::Radps{}, torque, 0.0f, 0.0f);
    return true;
}

core::Status RoboStrideMotor::send() noexcept
{
    const float direction = config_.is_inverted ? -1.0f : 1.0f;
    const std::uint16_t position = float_to_uint(target_position_rad_ * direction,
                                                 -POSITION_MAX_RAD, POSITION_MAX_RAD);
    const std::uint16_t velocity = float_to_uint(target_velocity_radps_ * direction,
                                                 -config_.velocity_max_radps,
                                                 config_.velocity_max_radps);
    const std::uint16_t kp = float_to_uint(target_kp_, 0.0f, config_.kp_max);
    const std::uint16_t kd = float_to_uint(target_kd_, 0.0f, config_.kd_max);
    // 力矩前馈在 ID 的 bit23~8,数据区没有力矩
    const std::uint16_t torque = float_to_uint(target_torque_nm_ * direction,
                                               -config_.torque_max_nm, config_.torque_max_nm);

    const std::uint32_t id = static_cast<std::uint32_t>(TYPE_MIT) << 24U |
                             static_cast<std::uint32_t>(torque) << 8U | config_.device_id;

    pal::CANFrame frame{};
    frame.id = pal::CANId{id, true};
    frame.size = 8U;
    frame.data[0] = static_cast<std::uint8_t>(position >> 8U);
    frame.data[1] = static_cast<std::uint8_t>(position & 0xFFU);
    frame.data[2] = static_cast<std::uint8_t>(velocity >> 8U);
    frame.data[3] = static_cast<std::uint8_t>(velocity & 0xFFU);
    frame.data[4] = static_cast<std::uint8_t>(kp >> 8U);
    frame.data[5] = static_cast<std::uint8_t>(kp & 0xFFU);
    frame.data[6] = static_cast<std::uint8_t>(kd >> 8U);
    frame.data[7] = static_cast<std::uint8_t>(kd & 0xFFU);
    return can_.send(frame, std::chrono::milliseconds{1});
}

bool RoboStrideMotor::feed(const pal::CANFrame &frame, core::TimePoint now) noexcept
{
    if (!frame.id.is_extended || frame.size < 8U)
    {
        return false;
    }

    const std::uint32_t id = frame.id.value;
    const auto type = static_cast<std::uint8_t>(id >> 24U);
    const auto source_id = static_cast<std::uint8_t>((id >> 8U) & 0xFFU);
    const auto destination_id = static_cast<std::uint8_t>(id & 0xFFU);

    if (type != TYPE_FEEDBACK || source_id != config_.device_id ||
        destination_id != config_.master_id)
    {
        return false;
    }

    const float direction = config_.is_inverted ? -1.0f : 1.0f;

    RoboStrideMotorFeedback sample{};
    sample.position_rad =
        uint_to_float(decode_be16(&frame.data[0]), -POSITION_MAX_RAD, POSITION_MAX_RAD) *
        direction;
    sample.velocity_radps =
        uint_to_float(decode_be16(&frame.data[2]), -config_.velocity_max_radps,
                      config_.velocity_max_radps) *
        direction;
    sample.torque_nm =
        uint_to_float(decode_be16(&frame.data[4]), -config_.torque_max_nm,
                      config_.torque_max_nm) *
        direction;
    sample.temperature_c = static_cast<float>(decode_be16(&frame.data[6])) * 0.1f;
    sample.fault = static_cast<std::uint8_t>((id >> 16U) & 0x3FU);
    sample.mode = static_cast<std::uint8_t>((id >> 22U) & 0x03U);
    sample.timestamp = now;
    sample.is_valid = true;

    state_ = sample;

    ++feedback_version_;
    return true;
}

RoboStrideMotorFeedback RoboStrideMotor::feedback() const noexcept
{
    return state_;
}

std::uint32_t RoboStrideMotor::feedback_version() const noexcept
{
    return feedback_version_;
}

bool RoboStrideMotor::is_online(core::TimePoint now) const noexcept
{
    return state_.is_valid && !core::is_stale(state_.timestamp, now, config_.online_timeout);
}

bool RoboStrideMotor::is_enabled() const noexcept
{
    return is_enabled_;
}

std::uint8_t RoboStrideMotor::device_id() const noexcept
{
    return config_.device_id;
}

std::uint8_t RoboStrideMotor::master_id() const noexcept
{
    return config_.master_id;
}

core::Status RoboStrideMotor::send_special(std::uint8_t type, const std::uint8_t *data) noexcept
{
    pal::CANFrame frame{};
    frame.id = pal::CANId{build_special_id(type, config_.master_id, config_.device_id), true};
    frame.size = 8U;
    if (data != nullptr)
    {
        for (std::size_t index = 0U; index < 8U; ++index)
        {
            frame.data[index] = data[index];
        }
    }
    return can_.send(frame, std::chrono::milliseconds{1});
}
}    // namespace unimux::device
