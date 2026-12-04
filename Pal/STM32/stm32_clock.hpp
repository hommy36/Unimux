#pragma once
#include "Ports/clock.hpp"
#include <cstdint>

namespace unimux::pal::stm32
{
// 基于 DWT CYCCNT 的单调时钟。
// 时间原点为计数器开始计数的时刻;init() 不清零 CYCCNT,避免破坏运行时间统计。
// 每次 now() 会短暂关中断完成回绕扩展,不要在超高频循环里调用。
class Stm32Clock final : public Clock
{
public:
    Stm32Clock() = default;
    Stm32Clock(const Stm32Clock &) = delete;
    Stm32Clock &operator=(const Stm32Clock &) = delete;

    // 启用 DWT 周期计数器。core_clock_hz 为 0 时使用 SystemCoreClock。
    // 返回 false 表示内核没有周期计数器或频率非法。
    bool init(std::uint32_t core_clock_hz = 0U) noexcept;

    [[nodiscard]] bool is_ready() const noexcept;

    [[nodiscard]] std::uint32_t frequency_hz() const noexcept
    {
        return frequency_hz_;
    }

    core::TimePoint now() noexcept override;

    void delay_us(std::uint32_t microseconds) noexcept override;

private:
    std::uint32_t frequency_hz_{0U};
    std::uint32_t last_cycles_{0U};
    std::uint32_t wrap_count_{0U};
};
}    // namespace unimux::pal::stm32
