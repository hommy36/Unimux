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
 * @brief unimux 库文件:device/sensor/input/rc.cpp
================================================================================
 */
#include "unimux/device/sensor/input/rc.hpp"

namespace unimux::device
{
namespace
{
constexpr std::size_t DBUS_LENGTH = 18U;
constexpr std::size_t SBUS_LENGTH = 25U;
constexpr std::uint8_t SBUS_HEADER = 0x0FU;
constexpr std::uint8_t SBUS_TAIL = 0x00U;

constexpr std::uint16_t DBUS_MIN = 364U;
constexpr std::uint16_t DBUS_MID = 1024U;
constexpr std::uint16_t DBUS_MAX = 1684U;

constexpr std::uint16_t SBUS_MIN = 353U;
constexpr std::uint16_t SBUS_MID = 1024U;
constexpr std::uint16_t SBUS_MAX = 1695U;

float normalize(std::uint16_t raw, std::uint16_t min_value, std::uint16_t mid_value,
                std::uint16_t max_value) noexcept
{
    if (raw > max_value)
    {
        raw = max_value;
    }
    else if (raw < min_value)
    {
        raw = min_value;
    }

    if (raw >= mid_value)
    {
        return static_cast<float>(raw - mid_value) /
               static_cast<float>(max_value - mid_value);
    }
    return static_cast<float>(raw - mid_value) /
           static_cast<float>(mid_value - min_value);
}

std::uint16_t decode_channel(std::uint8_t low, std::uint8_t high) noexcept
{
    return static_cast<std::uint16_t>(static_cast<std::uint16_t>(low) |
                                      (static_cast<std::uint16_t>(high) << 8U));
}

std::int16_t decode_int16(std::uint8_t low, std::uint8_t high) noexcept
{
    return static_cast<std::int16_t>(static_cast<std::uint16_t>(low) |
                                     (static_cast<std::uint16_t>(high) << 8U));
}

bool is_valid_dbus_frame(const std::uint8_t *frame) noexcept
{
    // DBUS 没有帧头，同时检查拨杆和摇杆原始范围。
    const std::uint8_t s1 = static_cast<std::uint8_t>((frame[5] >> 4U) & 0x03U);
    const std::uint8_t s2 = static_cast<std::uint8_t>((frame[5] >> 6U) & 0x03U);
    if (s1 == 0U || s2 == 0U || frame[12] > 1U || frame[13] > 1U)
    {
        return false;
    }
    for (unsigned channel = 0U; channel < 4U; ++channel)
    {
        const unsigned bit = channel * 11U;
        const unsigned byte = bit / 8U;
        const unsigned window = static_cast<unsigned>(frame[byte]) |
                                (static_cast<unsigned>(frame[byte + 1U]) << 8U) |
                                (static_cast<unsigned>(frame[byte + 2U]) << 16U);
        const unsigned raw = (window >> (bit % 8U)) & 0x7FFU;
        if (raw < DBUS_MIN - 64U || raw > DBUS_MAX + 64U)
        {
            return false;
        }
    }
    return true;
}
}    // namespace

RC::RC(pal::UARTPort &uart, const RCConfig &config) noexcept
    : uart_{uart}, config_{config}
{
}

bool RC::poll(core::TimePoint now) noexcept
{
    if (config_.protocol == RCProtocol::DBUS)
    {
        return poll_dbus(now);
    }
    return poll_sbus(now);
}

RCState RC::state() const noexcept
{
    return state_.read();
}

bool RC::is_key_pressed(std::uint8_t index) const noexcept
{
    if (index >= 16U)
    {
        return false;
    }
    const RCState current = state_.read();
    return (current.keyboard & static_cast<std::uint16_t>(1U << index)) != 0U;
}

bool RC::is_online(core::TimePoint now) const noexcept
{
    const RCState current = state_.read();
    // SBUS 失控保护(is_fail_safe)下接收机仍继续发帧,但遥控发射机已失联,必须判为离线
    return current.is_valid && !current.is_fail_safe &&
           !core::is_stale(current.timestamp, now, config_.online_timeout);
}

std::uint32_t RC::checksum_errors() const noexcept
{
    return checksum_errors_;
}

bool RC::poll_dbus(core::TimePoint now) noexcept
{
    constexpr std::size_t SYNC_SIZE = DBUS_LENGTH * 2U;
    constexpr std::size_t WINDOW = SYNC_SIZE + DBUS_LENGTH - 1U;

    std::uint8_t buffer[WINDOW]{};
    const std::size_t count = uart_.peek(buffer, sizeof(buffer)).value_or(0U);
    if (count < DBUS_LENGTH)
    {
        return false;
    }

    std::size_t offset = 0U;
    if (!is_synced_)
    {
        if (count < SYNC_SIZE)
        {
            return false;
        }

        bool is_found = false;
        for (std::size_t index = 0U; index + SYNC_SIZE <= count; ++index)
        {
            if (is_valid_dbus_frame(&buffer[index]) &&
                is_valid_dbus_frame(&buffer[index + DBUS_LENGTH]))
            {
                offset = index;
                is_found = true;
                break;
            }
        }

        if (!is_found)
        {
            // 丢掉不可能包含完整帧的前缀,保留验证两帧所需的尾部
            ++checksum_errors_;
            uart_.consume(count - (SYNC_SIZE - 1U));
            return false;
        }

        is_synced_ = true;
    }

    if (!is_valid_dbus_frame(&buffer[offset]))
    {
        ++checksum_errors_;
        is_synced_ = false;
        uart_.consume(offset + 1U);
        return false;
    }

    if (!parse_dbus(&buffer[offset], now))
    {
        is_synced_ = false;
        uart_.consume(offset + 1U);
        return false;
    }

    uart_.consume(offset + DBUS_LENGTH);
    return true;
}

bool RC::poll_sbus(core::TimePoint now) noexcept
{
    std::uint8_t buffer[2U * SBUS_LENGTH - 1U]{};
    const std::size_t count = uart_.peek(buffer, sizeof(buffer)).value_or(0U);
    if (count < SBUS_LENGTH)
    {
        return false;
    }

    bool has_header = false;
    for (std::size_t offset = 0U; offset + SBUS_LENGTH <= count; ++offset)
    {
        if (buffer[offset] == SBUS_HEADER && buffer[offset + SBUS_LENGTH - 1U] == SBUS_TAIL)
        {
            if (!parse_sbus(&buffer[offset], now))
            {
                break;
            }
            uart_.consume(offset + SBUS_LENGTH);
            return true;
        }
        has_header = has_header || buffer[offset] == SBUS_HEADER;
    }

    if (has_header)
    {
        ++checksum_errors_;
    }
    uart_.consume(count - (SBUS_LENGTH - 1U));
    return false;
}

bool RC::parse_dbus(const std::uint8_t *frame, core::TimePoint now) noexcept
{
    RCState sample{};
    sample.channel[0] = normalize(decode_channel(frame[0], frame[1]) & 0x07FFU,
                                  DBUS_MIN, DBUS_MID, DBUS_MAX);
    sample.channel[1] = normalize(static_cast<std::uint16_t>(
                                      (static_cast<std::uint16_t>(frame[1]) >> 3U) |
                                      (static_cast<std::uint16_t>(frame[2]) << 5U)) &
                                      0x07FFU,
                                  DBUS_MIN, DBUS_MID, DBUS_MAX);
    sample.channel[2] = normalize(static_cast<std::uint16_t>(
                                      (static_cast<std::uint16_t>(frame[2]) >> 6U) |
                                      (static_cast<std::uint16_t>(frame[3]) << 2U) |
                                      (static_cast<std::uint16_t>(frame[4]) << 10U)) &
                                      0x07FFU,
                                  DBUS_MIN, DBUS_MID, DBUS_MAX);
    sample.channel[3] = normalize(static_cast<std::uint16_t>(
                                      (static_cast<std::uint16_t>(frame[4]) >> 1U) |
                                      (static_cast<std::uint16_t>(frame[5]) << 7U)) &
                                      0x07FFU,
                                  DBUS_MIN, DBUS_MID, DBUS_MAX);

    sample.s1 = static_cast<float>((frame[5] >> 4U) & 0x03U);
    sample.s2 = static_cast<float>((frame[5] >> 6U) & 0x03U);
    sample.wheel = normalize(decode_channel(frame[16], frame[17]) & 0x07FFU,
                             DBUS_MIN, DBUS_MID, DBUS_MAX);

    sample.mouse_x = decode_int16(frame[6], frame[7]);
    sample.mouse_y = decode_int16(frame[8], frame[9]);
    sample.mouse_z = decode_int16(frame[10], frame[11]);
    sample.is_left_clicked = frame[12] != 0U;
    sample.is_right_clicked = frame[13] != 0U;
    sample.keyboard = decode_channel(frame[14], frame[15]);

    frame_lost_count_ = 0U;
    fail_safe_count_ = 0U;
    sample.is_frame_lost = false;
    sample.is_fail_safe = false;
    sample.timestamp = now;
    sample.is_valid = true;

    state_.publish(sample);
    return true;
}

bool RC::parse_sbus(const std::uint8_t *frame, core::TimePoint now) noexcept
{
    RCState sample{};
    sample.channel[0] = normalize(decode_channel(frame[1], frame[2]) & 0x07FFU,
                                  SBUS_MIN, SBUS_MID, SBUS_MAX);
    sample.channel[1] = normalize(static_cast<std::uint16_t>(
                                      (static_cast<std::uint16_t>(frame[2]) >> 3U) |
                                      (static_cast<std::uint16_t>(frame[3]) << 5U)) &
                                      0x07FFU,
                                  SBUS_MIN, SBUS_MID, SBUS_MAX);
    sample.channel[2] = normalize(static_cast<std::uint16_t>(
                                      (static_cast<std::uint16_t>(frame[3]) >> 6U) |
                                      (static_cast<std::uint16_t>(frame[4]) << 2U) |
                                      (static_cast<std::uint16_t>(frame[5]) << 10U)) &
                                      0x07FFU,
                                  SBUS_MIN, SBUS_MID, SBUS_MAX);
    sample.channel[3] = normalize(static_cast<std::uint16_t>(
                                      (static_cast<std::uint16_t>(frame[5]) >> 1U) |
                                      (static_cast<std::uint16_t>(frame[6]) << 7U)) &
                                      0x07FFU,
                                  SBUS_MIN, SBUS_MID, SBUS_MAX);
    sample.channel[4] = normalize(static_cast<std::uint16_t>(
                                      (static_cast<std::uint16_t>(frame[6]) >> 4U) |
                                      (static_cast<std::uint16_t>(frame[7]) << 4U)) &
                                      0x07FFU,
                                  SBUS_MIN, SBUS_MID, SBUS_MAX);
    sample.channel[5] = normalize(static_cast<std::uint16_t>(
                                      (static_cast<std::uint16_t>(frame[7]) >> 7U) |
                                      (static_cast<std::uint16_t>(frame[8]) << 1U) |
                                      (static_cast<std::uint16_t>(frame[9]) << 9U)) &
                                      0x07FFU,
                                  SBUS_MIN, SBUS_MID, SBUS_MAX);
    sample.channel[6] = normalize(static_cast<std::uint16_t>(
                                      (static_cast<std::uint16_t>(frame[9]) >> 2U) |
                                      (static_cast<std::uint16_t>(frame[10]) << 6U)) &
                                      0x07FFU,
                                  SBUS_MIN, SBUS_MID, SBUS_MAX);
    sample.channel[7] = normalize(static_cast<std::uint16_t>(
                                      (static_cast<std::uint16_t>(frame[10]) >> 5U) |
                                      (static_cast<std::uint16_t>(frame[11]) << 3U)) &
                                      0x07FFU,
                                  SBUS_MIN, SBUS_MID, SBUS_MAX);
    sample.channel[8] = normalize(decode_channel(frame[12], frame[13]) & 0x07FFU,
                                  SBUS_MIN, SBUS_MID, SBUS_MAX);
    sample.channel[9] = normalize(static_cast<std::uint16_t>(
                                      (static_cast<std::uint16_t>(frame[13]) >> 3U) |
                                      (static_cast<std::uint16_t>(frame[14]) << 5U)) &
                                      0x07FFU,
                                  SBUS_MIN, SBUS_MID, SBUS_MAX);
    sample.channel[10] = normalize(static_cast<std::uint16_t>(
                                       (static_cast<std::uint16_t>(frame[14]) >> 6U) |
                                       (static_cast<std::uint16_t>(frame[15]) << 2U) |
                                       (static_cast<std::uint16_t>(frame[16]) << 10U)) &
                                       0x07FFU,
                                   SBUS_MIN, SBUS_MID, SBUS_MAX);
    sample.channel[11] = normalize(static_cast<std::uint16_t>(
                                       (static_cast<std::uint16_t>(frame[16]) >> 1U) |
                                       (static_cast<std::uint16_t>(frame[17]) << 7U)) &
                                       0x07FFU,
                                   SBUS_MIN, SBUS_MID, SBUS_MAX);
    sample.channel[12] = normalize(static_cast<std::uint16_t>(
                                       (static_cast<std::uint16_t>(frame[17]) >> 4U) |
                                       (static_cast<std::uint16_t>(frame[18]) << 4U)) &
                                       0x07FFU,
                                   SBUS_MIN, SBUS_MID, SBUS_MAX);
    sample.channel[13] = normalize(static_cast<std::uint16_t>(
                                       (static_cast<std::uint16_t>(frame[18]) >> 7U) |
                                       (static_cast<std::uint16_t>(frame[19]) << 1U) |
                                       (static_cast<std::uint16_t>(frame[20]) << 9U)) &
                                       0x07FFU,
                                   SBUS_MIN, SBUS_MID, SBUS_MAX);
    sample.channel[14] = normalize(static_cast<std::uint16_t>(
                                       (static_cast<std::uint16_t>(frame[20]) >> 2U) |
                                       (static_cast<std::uint16_t>(frame[21]) << 6U)) &
                                       0x07FFU,
                                   SBUS_MIN, SBUS_MID, SBUS_MAX);
    sample.channel[15] = normalize(static_cast<std::uint16_t>(
                                       (static_cast<std::uint16_t>(frame[21]) >> 5U) |
                                       (static_cast<std::uint16_t>(frame[22]) << 3U)) &
                                       0x07FFU,
                                   SBUS_MIN, SBUS_MID, SBUS_MAX);

    // SBUS 的两个数字通道映射到键盘位图的最低两位
    sample.keyboard = static_cast<std::uint16_t>(frame[23] & 0x03U);

    const bool is_frame_lost = ((frame[23] >> 2U) & 0x01U) != 0U;
    const bool is_fail_safe = ((frame[23] >> 3U) & 0x01U) != 0U;

    frame_lost_count_ = is_frame_lost
                            ? static_cast<std::uint8_t>(frame_lost_count_ + 1U > LOST_FRAMES
                                                            ? LOST_FRAMES
                                                            : frame_lost_count_ + 1U)
                            : 0U;
    fail_safe_count_ = is_fail_safe
                           ? static_cast<std::uint8_t>(fail_safe_count_ + 1U > LOST_FRAMES
                                                           ? LOST_FRAMES
                                                           : fail_safe_count_ + 1U)
                           : 0U;

    sample.is_frame_lost = frame_lost_count_ >= LOST_FRAMES;
    sample.is_fail_safe = fail_safe_count_ >= LOST_FRAMES;
    sample.timestamp = now;
    sample.is_valid = true;

    state_.publish(sample);
    return true;
}
}    // namespace unimux::device
