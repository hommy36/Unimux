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
#include "unimux/core/codec.hpp"

#include <cmath>
#include <cstddef>
#include <span>

namespace unimux::device
{
namespace
{
// Nooploop NLink_TOFSense_Frame0 16 字节 UART 主动输出帧布局:
// [0]=0x57, [1]=0x00, [2]=reserved(0xFF), [3]=id, [4..7]=system_time_ms,
// [8..10]=dis(int24 LE, mm), [11]=dis_status, [12..13]=signal_strength(u16 LE),
// [14]=range_precision, [15]=sum8(0..14)
constexpr std::uint8_t UART_HEADER = 0x57U;
constexpr std::uint8_t UART_MARK_DISTANCE = 0x00U;
constexpr std::size_t UART_FRAME_SIZE = 16U;
constexpr std::size_t UART_INDEX_ID = 3U;
constexpr std::size_t UART_INDEX_DISTANCE = 8U;
constexpr std::size_t UART_INDEX_STATUS = 11U;
constexpr std::size_t UART_INDEX_SIGNAL = 12U;
constexpr std::size_t UART_INDEX_CHECKSUM = 15U;

std::int32_t decode_i24_le(const std::uint8_t *bytes) noexcept
{
    const std::uint32_t raw = core::decode_u24_le(bytes);
    return (raw & 0x0080'0000U) != 0U ? static_cast<std::int32_t>(raw | 0xFF00'0000U)
                                      : static_cast<std::int32_t>(raw);
}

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
            bad_frame_count_.fetch_add(1U, std::memory_order_relaxed);
            continue;
        }

        if (config_.device_id != ID_ANY && buffer[offset + UART_INDEX_ID] != config_.device_id)
        {
            continue;
        }

        publish(decode_i24_le(&buffer[offset + UART_INDEX_DISTANCE]),
                buffer[offset + UART_INDEX_STATUS],
                core::decode_u16_le(&buffer[offset + UART_INDEX_SIGNAL]), now);
        uart_->consume(offset + UART_FRAME_SIZE);
        return true;
    }

    // 没有完整有效帧:只可能存在一个起始于尾部最后 UART_FRAME_SIZE-1 字节内的残帧。
    // 必须从最早可能残帧起点向后正向扫描第一个 0x57(且后续字节若存在须为 0x00),
    // 避免逆序扫描误把残帧载荷内的 0x57 当帧头从而切碎真正帧头,同时保证至少消费 1 字节不活锁。
    const std::size_t scan_start =
        count >= UART_FRAME_SIZE ? (count - (UART_FRAME_SIZE - 1U)) : 1U;
    std::size_t keep = count;
    for (std::size_t i = scan_start; i < count; ++i)
    {
        if (buffer[i] == UART_HEADER &&
            (i + 1U == count || buffer[i + 1U] == UART_MARK_DISTANCE))
        {
            keep = i;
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

    // 先按 ID 过滤归属本传感器的帧,再检查帧长并记 bad_frame_count_
    if (frame.id.is_extended ||
        frame.id.value != config_.can_base_id + static_cast<std::uint32_t>(config_.device_id))
    {
        return false;
    }

    if (frame.size < CAN_FRAME_SIZE)
    {
        bad_frame_count_.fetch_add(1U, std::memory_order_relaxed);
        return false;
    }

    return publish(decode_i24_le(&frame.data[0]),
                   frame.data[CAN_INDEX_STATUS],
                   core::decode_u16_le(&frame.data[CAN_INDEX_SIGNAL]), now);
}

bool TOFSense::is_online(core::TimePoint now) const noexcept
{
    const auto reading = sample_.read_with_version();
    return reading.version != 0U &&
           !core::is_stale(reading.value.timestamp, now, config_.online_timeout);
}

bool TOFSense::publish(std::int32_t distance_mm, std::uint8_t status, std::uint16_t signal,
                       core::TimePoint now) noexcept
{
    TOFSenseSample next{};
    next.distance_m = distance_mm > 0 ? static_cast<float>(distance_mm) * 0.001f : 0.0f;
    next.signal_strength = signal;
    next.status = status;
    next.timestamp = now;
    next.is_valid = status == STATUS_VALID && next.distance_m >= config_.min_distance_m &&
                    next.distance_m <= config_.max_distance_m;

    sample_.publish(next);
    sample_version_.fetch_add(1U, std::memory_order_release);
    return true;
}
}    // namespace unimux::device
