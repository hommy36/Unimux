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
 * @brief unimux 库文件:device/actuator/motor/unitree_servo.cpp
================================================================================
 */
#include "unimux/device/actuator/motor/unitree_servo.hpp"

#include <cstddef>

namespace unimux::device
{
namespace
{
constexpr std::uint8_t HEAD_0 = 0xFEU;
constexpr std::uint8_t HEAD_1 = 0xEEU;
constexpr std::uint8_t FEEDBACK_HEAD_0 = 0xFCU;
constexpr std::uint8_t FEEDBACK_HEAD_1 = 0xEEU;
constexpr std::uint32_t CRC_POLYNOMIAL = 0x04C11DB7U;

// 协议缩放:手册中"xx 表示 1"的倒数,均为转子端量
constexpr float TORQUE_RAW_PER_NM = 256000.0f;
constexpr float SPEED_RAW_PER_RADPS = 2.56f / 6.283185307179586f;
constexpr float POSITION_RAW_PER_RAD = 5215.378f;    // 32768 / 2π
constexpr float KP_RAW_PER_UNIT = 1280000.0f;
constexpr float KD_RAW_PER_UNIT = 128000000.0f;

std::uint32_t crc32_core(const std::uint8_t *data, std::size_t length) noexcept
{
    std::uint32_t crc = 0xFFFFFFFFU;
    for (std::size_t index = 0U; index < length; ++index)
    {
        crc ^= static_cast<std::uint32_t>(data[index]) << 24U;
        for (std::uint8_t bit = 0U; bit < 8U; ++bit)
        {
            crc = (crc & 0x80000000U) != 0U ? (crc << 1U) ^ CRC_POLYNOMIAL : (crc << 1U);
        }
    }
    return crc;
}

std::int16_t to_int16(float value) noexcept
{
    if (value > 32767.0f)
    {
        value = 32767.0f;
    }
    else if (value < -32768.0f)
    {
        value = -32768.0f;
    }
    return static_cast<std::int16_t>(value);
}

std::int32_t to_int32(float value) noexcept
{
    if (value > 2147483000.0f)
    {
        value = 2147483000.0f;
    }
    else if (value < -2147483000.0f)
    {
        value = -2147483000.0f;
    }
    return static_cast<std::int32_t>(value);
}

void put_u16(std::uint8_t *data, std::uint16_t value) noexcept
{
    data[0] = static_cast<std::uint8_t>(value & 0xFFU);
    data[1] = static_cast<std::uint8_t>(value >> 8U);
}

void put_u32(std::uint8_t *data, std::uint32_t value) noexcept
{
    data[0] = static_cast<std::uint8_t>(value & 0xFFU);
    data[1] = static_cast<std::uint8_t>((value >> 8U) & 0xFFU);
    data[2] = static_cast<std::uint8_t>((value >> 16U) & 0xFFU);
    data[3] = static_cast<std::uint8_t>((value >> 24U) & 0xFFU);
}

std::uint16_t decode_u16(const std::uint8_t *data) noexcept
{
    return static_cast<std::uint16_t>(static_cast<std::uint16_t>(data[0]) |
                                      (static_cast<std::uint16_t>(data[1]) << 8U));
}

std::uint32_t decode_u32(const std::uint8_t *data) noexcept
{
    return static_cast<std::uint32_t>(data[0]) |
           (static_cast<std::uint32_t>(data[1]) << 8U) |
           (static_cast<std::uint32_t>(data[2]) << 16U) |
           (static_cast<std::uint32_t>(data[3]) << 24U);
}
}    // namespace

UnitreeServo::UnitreeServo(pal::UARTPort &uart, const UnitreeServoConfig &config) noexcept
    : uart_{uart}, config_{config}
{
}

void UnitreeServo::set_mit(core::Rad position, core::Radps velocity, core::Nm torque,
                           float kp, float kd) noexcept
{
    target_torque_nm_ = torque.nm;
    target_velocity_radps_ = velocity.radps;
    target_position_rad_ = position.rad;
    target_kp_ = kp;
    target_kd_ = kd;
    status_ = 1U;
}

bool UnitreeServo::set_torque(core::Nm torque) noexcept
{
    set_mit(core::Rad{}, core::Radps{}, torque, 0.0f, 0.0f);
    return true;
}

bool UnitreeServo::enable() noexcept
{
    status_ = 1U;
    return true;
}

bool UnitreeServo::disable() noexcept
{
    target_torque_nm_ = 0.0f;
    target_velocity_radps_ = 0.0f;
    target_kp_ = 0.0f;
    target_kd_ = 0.0f;
    status_ = 0U;
    return true;
}

core::Status UnitreeServo::write_command(std::uint8_t status) noexcept
{
    const float direction = config_.is_inverted ? -1.0f : 1.0f;

    std::uint8_t buffer[COMMAND_SIZE]{};
    buffer[0] = HEAD_0;
    buffer[1] = HEAD_1;
    buffer[2] = static_cast<std::uint8_t>((config_.device_id & 0x0FU) |
                                          (static_cast<std::uint8_t>(status & 0x07U) << 4U) |
                                          0x80U);    // 使能 1 s 超时保护

    put_u16(&buffer[4], static_cast<std::uint16_t>(to_int16(
                            target_torque_nm_ * direction * TORQUE_RAW_PER_NM)));
    put_u16(&buffer[6], static_cast<std::uint16_t>(to_int16(
                            target_velocity_radps_ * direction * SPEED_RAW_PER_RADPS)));
    put_u32(&buffer[8], static_cast<std::uint32_t>(to_int32(
                            target_position_rad_ * direction * POSITION_RAW_PER_RAD)));
    put_u16(&buffer[12],
            static_cast<std::uint16_t>(to_int16(target_kp_ * KP_RAW_PER_UNIT)));
    put_u16(&buffer[14],
            static_cast<std::uint16_t>(to_int16(target_kd_ * KD_RAW_PER_UNIT)));

    put_u32(&buffer[16], crc32_core(buffer, 16U));
    // 单总线半双工:必须确认这一帧发完才能转向接收
    return uart_.write_blocking(buffer, sizeof(buffer), core::ms{1});
}

core::Status UnitreeServo::send() noexcept
{
    core::Status first_error = core::Ok;

    // 设备侧 1 s 超时保护锁死输出后不会自己恢复:先补一帧 status = 0 复位,
    // 再按当前目标发正常帧。两帧在同一控制周期内发完,间隙不超过一次串口事务。
    if (state_.is_protect_triggered && status_ != 0U)
    {
        first_error = write_command(0U);
        state_.is_protect_triggered = false;
    }

    const core::Status status = write_command(status_);
    return first_error.is_ok() ? status : first_error;
}

bool UnitreeServo::poll(core::TimePoint now) noexcept
{
    std::uint8_t buffer[FEEDBACK_SIZE]{};
    const std::size_t count = uart_.peek(buffer, sizeof(buffer)).value_or(0U);
    if (count < FEEDBACK_SIZE)
    {
        return false;
    }

    for (std::size_t offset = 0U; offset + FEEDBACK_SIZE <= count; ++offset)
    {
        if (buffer[offset] != FEEDBACK_HEAD_0 || buffer[offset + 1U] != FEEDBACK_HEAD_1)
        {
            continue;
        }

        const std::uint8_t *frame = &buffer[offset];
        const std::uint32_t expected = decode_u32(&frame[22]);
        if (crc32_core(&frame[2], 20U) != expected)
        {
            continue;
        }

        const float direction = config_.is_inverted ? -1.0f : 1.0f;

        UnitreeServoFeedback sample{};
        sample.mode = static_cast<std::uint8_t>(frame[2] >> 4U & 0x07U);
        sample.is_protect_triggered = ((frame[2] >> 7U) & 0x01U) != 0U;
        sample.case_temperature_c = static_cast<std::int8_t>(frame[3]);
        sample.winding_temperature_c = frame[4];
        sample.voltage_v = static_cast<float>(frame[5]) * 0.5f;
        sample.torque_nm = static_cast<float>(static_cast<std::int16_t>(decode_u16(&frame[6]))) /
                           TORQUE_RAW_PER_NM * direction;
        sample.velocity_radps =
            static_cast<float>(static_cast<std::int16_t>(decode_u16(&frame[8]))) /
            SPEED_RAW_PER_RADPS * direction;
        sample.position_rad = static_cast<float>(static_cast<std::int32_t>(decode_u32(&frame[10]))) /
                              POSITION_RAW_PER_RAD * direction;
        sample.fault = decode_u32(&frame[14]);
        const std::uint16_t output = decode_u16(&frame[18]);
        sample.output_encoder = static_cast<std::uint16_t>(output & 0x1FFFU);
        sample.warning = static_cast<std::uint8_t>((output >> 13U) & 0x07U);
        sample.timestamp = now;
        sample.is_valid = true;

        state_ = sample;

        ++feedback_version_;

        uart_.consume(offset + FEEDBACK_SIZE);
        return true;
    }

    uart_.consume(count - (FEEDBACK_SIZE - 1U));
    return false;
}

UnitreeServoFeedback UnitreeServo::feedback() const noexcept
{
    return state_;
}

std::uint32_t UnitreeServo::feedback_version() const noexcept
{
    return feedback_version_;
}

bool UnitreeServo::is_online(core::TimePoint now) const noexcept
{
    return state_.is_valid && !core::is_stale(state_.timestamp, now, config_.online_timeout);
}

bool UnitreeServo::is_enabled() const noexcept
{
    return status_ != 0U;
}

std::uint8_t UnitreeServo::device_id() const noexcept
{
    return config_.device_id;
}
}    // namespace unimux::device
