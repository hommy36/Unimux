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
 * @brief unimux 库文件:device/sensor/distance/tof_sense.cpp
================================================================================
 */
#include "unimux/device/sensor/distance/tof_sense.hpp"
#include "unimux/algorithm/checksum/checksum.hpp"
#include "unimux/core/assert.hpp"
#include "unimux/device/detail/codec.hpp"

#include <cmath>
#include <cstddef>
#include <span>

namespace unimux::device
{
namespace
{
constexpr std::uint8_t UART_HEADER = 0x57U;
constexpr std::uint8_t UART_MARK_DISTANCE = 0x00U;
constexpr std::size_t UART_FRAME_SIZE = 16U;
constexpr std::size_t UART_INDEX_ID = 2U;
constexpr std::size_t UART_INDEX_DISTANCE = 8U;
constexpr std::size_t UART_INDEX_STATUS = 12U;
constexpr std::size_t UART_INDEX_SIGNAL = 13U;
constexpr std::size_t UART_INDEX_CHECKSUM = 15U;

constexpr std::size_t CAN_FRAME_SIZE = 8U;
constexpr std::size_t CAN_INDEX_STATUS = 3U;
constexpr std::size_t CAN_INDEX_SIGNAL = 4U;

constexpr std::uint8_t ID_ANY = 0xFFU;
constexpr std::uint8_t STATUS_VALID = 0x00U;

void validate_config(const TOFSenseConfig &config) noexcept
{
    UNIMUX_ASSERT(std::isfinite(config.min_distance_m) && config.min_distance_m >= 0.0f);
    UNIMUX_ASSERT(std::isfinite(config.max_distance_m) &&
                  config.max_distance_m > config.min_distance_m);
    UNIMUX_ASSERT(config.online_timeout.count() > 0);
}
}    // namespace

TOFSense::TOFSense(pal::UARTPort &uart, const TOFSenseConfig &config) noexcept
    : uart_{&uart}, config_{config}
{
    validate_config(config_);
}

TOFSense::TOFSense(pal::CANPort &can, const TOFSenseConfig &config) noexcept
    : can_{&can}, config_{config}
{
    validate_config(config_);
    // CAN 靠基址 + 模块 ID 区分设备,通配没有意义
    UNIMUX_ASSERT(config_.device_id != ID_ANY);
}

bool TOFSense::poll(core::TimePoint now) noexcept
{
    if (uart_ == nullptr)
    {
        return false;
    }

    std::uint8_t buffer[UART_FRAME_SIZE * 2U]{};
    const std::size_t count = uart_->peek(buffer, sizeof(buffer)).value_or(0U);
    if (count < UART_FRAME_SIZE)
    {
        return false;
    }

    for (std::size_t offset = 0U; offset + UART_FRAME_SIZE <= count; ++offset)
    {
        if (buffer[offset] != UART_HEADER || buffer[offset + 1U] != UART_MARK_DISTANCE)
        {
            continue;
        }

        const core::ByteView payload =
            std::as_bytes(std::span<const std::uint8_t>{&buffer[offset], UART_INDEX_CHECKSUM});
        if (algorithm::sum8(payload) != buffer[offset + UART_INDEX_CHECKSUM])
        {
            ++bad_frame_count_;
            continue;
        }

        if (config_.device_id != ID_ANY && buffer[offset + UART_INDEX_ID] != config_.device_id)
        {
            continue;
        }

        publish(detail::decode_i32_le(&buffer[offset + UART_INDEX_DISTANCE]),
                buffer[offset + UART_INDEX_STATUS],
                detail::decode_u16_le(&buffer[offset + UART_INDEX_SIGNAL]), now);
        uart_->consume(offset + UART_FRAME_SIZE);
        return true;
    }

    // 没有完整帧:只保留最后一个可能的帧头,其余丢掉,避免缓冲积满
    std::size_t keep = count;
    for (std::size_t i = count; i > 0U; --i)
    {
        if (buffer[i - 1U] == UART_HEADER)
        {
            keep = i - 1U;
            break;
        }
    }
    uart_->consume(keep);
    return false;
}

bool TOFSense::feed(const pal::CANFrame &frame, core::TimePoint now) noexcept
{
    if (can_ == nullptr)
    {
        return false;
    }

    if (frame.size < CAN_FRAME_SIZE)
    {
        ++bad_frame_count_;
        return false;
    }

    if (frame.id.is_extended ||
        frame.id.value != config_.can_base_id + static_cast<std::uint32_t>(config_.device_id))
    {
        return false;
    }

    return publish(static_cast<std::int32_t>(detail::decode_u24_le(&frame.data[0])),
                   frame.data[CAN_INDEX_STATUS],
                   detail::decode_u16_le(&frame.data[CAN_INDEX_SIGNAL]), now);
}

bool TOFSense::is_online(core::TimePoint now) const noexcept
{
    return sample_version_ != 0U &&
           !core::is_stale(sample_.timestamp, now, config_.online_timeout);
}

bool TOFSense::publish(std::int32_t distance_mm, std::uint8_t status, std::uint16_t signal,
                       core::TimePoint now) noexcept
{
    sample_.distance_m = distance_mm > 0 ? static_cast<float>(distance_mm) * 0.001f : 0.0f;
    sample_.signal_strength = signal;
    sample_.status = status;
    sample_.timestamp = now;
    sample_.is_valid = status == STATUS_VALID && sample_.distance_m >= config_.min_distance_m &&
                       sample_.distance_m <= config_.max_distance_m;

    ++sample_version_;
    return true;
}
}    // namespace unimux::device
