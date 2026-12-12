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
#include "unimux/core/codec.hpp"
#include "unimux/device/detail/quantize.hpp"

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

// 位置、速度、Kp、Kd 与力矩前馈都按 16 位量化
constexpr std::uint8_t QUANT_BITS = 16U;

std::uint32_t build_special_id(std::uint8_t type, std::uint8_t master_id,
                               std::uint8_t device_id) noexcept
{
    return (static_cast<std::uint32_t>(type) << 24U) |
           (static_cast<std::uint32_t>(master_id) << 8U) |
           static_cast<std::uint32_t>(device_id);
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
    // 无论 CAN 发送成功与否,先清本地使能和目标,避免总线瞬时满载导致急停失效
    is_enabled_ = false;
    target_position_rad_ = 0.0f;
    target_velocity_radps_ = 0.0f;
    target_torque_nm_ = 0.0f;
    target_kp_ = 0.0f;
    target_kd_ = 0.0f;
    return send_special(TYPE_STOP, nullptr);
}

core::Status RoboStrideMotor::clear_fault() noexcept
{
    // 灵足通信类型 4(TYPE_STOP)带 data[0]=1 清故障同时在硬件侧停机失能,同步清本地 is_enabled_
    is_enabled_ = false;
    target_position_rad_ = 0.0f;
    target_velocity_radps_ = 0.0f;
    target_torque_nm_ = 0.0f;
    target_kp_ = 0.0f;
    target_kd_ = 0.0f;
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
    // 未使能时不发控制帧:disable() 之后 send() 不应把电机重新拉起来
    if (!is_enabled_)
    {
        return {core::StatusCode::NotReady, core::Source::Device};
    }

    // 量程必须为正且非 NaN:span 非正或 NaN 时量化结果非法。
    // 与达妙 pack_mit() 的护栏保持一致。
    if (!(config_.type.velocity_max_radps > 0.0f) || !(config_.type.torque_max_nm > 0.0f) ||
        !(config_.type.kp_max > 0.0f) || !(config_.type.kd_max > 0.0f))
    {
        return {core::StatusCode::InvalidArgument, core::Source::Device};
    }

    const float direction = config_.is_inverted ? -1.0f : 1.0f;
    const std::uint16_t position = detail::float_to_uint(target_position_rad_ * direction,
                                                        -POSITION_MAX_RAD, POSITION_MAX_RAD,
                                                        QUANT_BITS);
    const std::uint16_t velocity = detail::float_to_uint(target_velocity_radps_ * direction,
                                                        -config_.type.velocity_max_radps,
                                                        config_.type.velocity_max_radps, QUANT_BITS);
    const std::uint16_t kp =
        detail::float_to_uint(target_kp_, 0.0f, config_.type.kp_max, QUANT_BITS);
    const std::uint16_t kd =
        detail::float_to_uint(target_kd_, 0.0f, config_.type.kd_max, QUANT_BITS);
    // 力矩前馈在 ID 的 bit23~8,数据区没有力矩
    const std::uint16_t torque = detail::float_to_uint(target_torque_nm_ * direction,
                                                      -config_.type.torque_max_nm,
                                                      config_.type.torque_max_nm, QUANT_BITS);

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
    return can_.send(frame, core::ms{1});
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
    sample.position_rad = detail::uint_to_float(core::decode_u16_be(&frame.data[0]),
                                               -POSITION_MAX_RAD, POSITION_MAX_RAD,
                                               QUANT_BITS) *
                          direction;
    sample.velocity_radps = detail::uint_to_float(core::decode_u16_be(&frame.data[2]),
                                                 -config_.type.velocity_max_radps,
                                                 config_.type.velocity_max_radps, QUANT_BITS) *
                            direction;
    sample.torque_nm = detail::uint_to_float(core::decode_u16_be(&frame.data[4]),
                                            -config_.type.torque_max_nm,
                                            config_.type.torque_max_nm, QUANT_BITS) *
                       direction;
    sample.temperature_c = static_cast<float>(core::decode_u16_be(&frame.data[6])) * 0.1f;
    sample.fault = static_cast<std::uint8_t>((id >> 16U) & 0x3FU);
    sample.mode = static_cast<std::uint8_t>((id >> 22U) & 0x03U);
    sample.timestamp = now;
    sample.is_valid = true;

    state_.publish(sample);
    return true;
}

RoboStrideMotorFeedback RoboStrideMotor::feedback() const noexcept
{
    return state_.read();
}

std::uint32_t RoboStrideMotor::feedback_version() const noexcept
{
    return static_cast<std::uint32_t>(state_.version());
}

bool RoboStrideMotor::is_online(core::TimePoint now) const noexcept
{
    const RoboStrideMotorFeedback current = state_.read();
    return current.is_valid && !core::is_stale(current.timestamp, now, config_.online_timeout);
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
    return can_.send(frame, core::ms{1});
}
}    // namespace unimux::device
