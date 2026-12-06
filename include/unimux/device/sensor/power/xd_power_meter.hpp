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
 * @brief unimux 库文件:include/unimux/device/sensor/power/xd_power_meter.hpp
================================================================================
 */
#pragma once
#include "unimux/core/time.hpp"
#include "unimux/pal/ports/can.hpp"
#include <cstdint>

namespace unimux::device
{
struct PowerMeterState
{
    float voltage_v{};
    float current_a{};
    float power_w{};
    core::TimePoint timestamp{};
    bool is_valid{};
};

struct XDPowerMeterConfig
{
    std::uint32_t rx_id{0x212U};
    core::Duration online_timeout{std::chrono::milliseconds{100}};
};

// 溪地创新功率计。标准帧,电压和电流都是放大 100 倍的 uint16。
class XDPowerMeter
{
public:
    explicit XDPowerMeter(const XDPowerMeterConfig &config) noexcept;

    bool feed(const pal::CANFrame &frame, core::TimePoint now) noexcept;

    [[nodiscard]] PowerMeterState state() const noexcept;
    [[nodiscard]] bool is_online(core::TimePoint now) const noexcept;
    [[nodiscard]] std::uint32_t frame_count() const noexcept;

private:
    XDPowerMeterConfig config_;
    PowerMeterState state_{};
    std::uint32_t frame_count_{0U};
};
}    // namespace unimux::device
