/**
================================================================================

          ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
          ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
          ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
          ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
          ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
           ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
last update: 2026-12-04
================================================================================
 * @brief 提供 HAL2 循环 DMA 接收位置合并工具。
================================================================================
 */
#pragma once
#include "ring_buffer.hpp"
#include <array>

namespace unimux::pal::stm32
{
// HAL2 can report multiple events for one DMA position. The half/full DMA
// interrupts must be serviced before the writer completes an entire lap.
template <std::size_t Capacity>
class CircularRx
{
public:
    std::array<std::uint8_t, Capacity> bytes{};
    void reset() noexcept
    {
        cursor_ = 0;
    }
    template <std::size_t QueueSize>
    void collect(std::size_t remaining, core::RingBuffer<std::uint8_t, QueueSize> &queue) noexcept
    {
        if (remaining > Capacity)
            return;
        const auto end = (Capacity - remaining) % Capacity;
        while (cursor_ != end)
        {
            (void)queue.push(bytes[cursor_]);
            cursor_ = (cursor_ + 1U) % Capacity;
        }
    }

private:
    std::size_t cursor_{};
};
}    // namespace unimux::pal::stm32
