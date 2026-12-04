#pragma once
#include "time.hpp"
#include "Ports/can.hpp"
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

struct XdPowerMeterConfig
{
    std::uint32_t rx_id{0x212U};
    core::Duration online_timeout{std::chrono::milliseconds{100}};
};

// 溪地创新功率计。标准帧,电压和电流都是放大 100 倍的 uint16。
class XdPowerMeter
{
public:
    explicit XdPowerMeter(const XdPowerMeterConfig &config) noexcept;

    bool feed(const pal::CanFrame &frame, core::TimePoint now) noexcept;

    [[nodiscard]] PowerMeterState state() const noexcept;
    [[nodiscard]] bool is_online(core::TimePoint now) const noexcept;
    [[nodiscard]] std::uint32_t frame_count() const noexcept;

private:
    XdPowerMeterConfig config_;
    PowerMeterState state_{};
    std::uint32_t frame_count_{0U};
};
}    // namespace unimux::device
