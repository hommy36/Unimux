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
 * @brief unimux 库文件:device/sensor/power/xd_power_meter.cpp
================================================================================
 */
#include "unimux/device/sensor/power/xd_power_meter.hpp"

namespace unimux::device
{
namespace
{
constexpr float RAW_TO_UNIT = 0.01f;    // 报文放大 100 倍
}    // namespace

XDPowerMeter::XDPowerMeter(const XDPowerMeterConfig &config) noexcept
    : config_{config}
{
}

bool XDPowerMeter::feed(const pal::CANFrame &frame, core::TimePoint now) noexcept
{
    if (frame.id.is_extended || frame.id.value != config_.rx_id || frame.size < 8U)
    {
        return false;
    }

    const std::uint16_t voltage_raw =
        static_cast<std::uint16_t>(static_cast<std::uint16_t>(frame.data[1]) << 8U |
                                   frame.data[0]);
    const std::uint16_t current_raw =
        static_cast<std::uint16_t>(static_cast<std::uint16_t>(frame.data[3]) << 8U |
                                   frame.data[2]);

    PowerMeterState sample{};
    sample.voltage_v = static_cast<float>(voltage_raw) * RAW_TO_UNIT;
    sample.current_a = static_cast<float>(current_raw) * RAW_TO_UNIT;
    sample.power_w = sample.voltage_v * sample.current_a;
    sample.timestamp = now;
    sample.is_valid = true;

    state_.publish(sample);
    frame_count_.fetch_add(1U, std::memory_order_relaxed);
    return true;
}

PowerMeterState XDPowerMeter::state() const noexcept
{
    return state_.read();
}

bool XDPowerMeter::is_online(core::TimePoint now) const noexcept
{
    const PowerMeterState current = state_.read();
    return current.is_valid && !core::is_stale(current.timestamp, now, config_.online_timeout);
}

std::uint32_t XDPowerMeter::frame_count() const noexcept
{
    return frame_count_.load(std::memory_order_relaxed);
}
}    // namespace unimux::device
