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
 * @brief unimux 库文件:include/unimux/system/communication/sample_queue.hpp
================================================================================
 */
#pragma once
#include "unimux/core/ring_buffer.hpp"
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace unimux::system
{
// 连续样本队列:每个样本都重要,容量固定,满时覆盖最旧。
// 典型用途是 IMU 采样:少一个样本,积分就少一段。
// Guard 串行化会访问覆盖缓冲区的操作。
template <typename T, std::size_t Capacity, typename Guard>
class SampleQueue
{
    static_assert(std::is_nothrow_default_constructible_v<Guard>);
    static_assert(std::is_nothrow_destructible_v<Guard>);

public:
    // 返回 false 表示覆盖了最旧的一条,dropped() 加一。
    bool push(const T &value) noexcept
    {
        const Guard guard;
        if (queue_.push(value))
        {
            return true;
        }
        dropped_.fetch_add(1U, std::memory_order_relaxed);
        return false;
    }

    bool pop(T &value) noexcept
    {
        const Guard guard;
        return queue_.pop(value);
    }

    [[nodiscard]] core::RingView peek(T *destination, std::size_t capacity) const noexcept
    {
        const Guard guard;
        return queue_.peek(destination, capacity);
    }

    void consume_to(std::uint32_t position) noexcept
    {
        const Guard guard;
        queue_.consume_to(position);
    }

    [[nodiscard]] std::size_t size() const noexcept
    {
        const Guard guard;
        return queue_.size();
    }

    [[nodiscard]] bool is_empty() const noexcept
    {
        const Guard guard;
        return queue_.is_empty();
    }

    [[nodiscard]] bool is_full() const noexcept
    {
        const Guard guard;
        return queue_.is_full();
    }

    // 累计被覆盖的样本数。
    [[nodiscard]] std::uint32_t dropped() const noexcept
    {
        return dropped_.load(std::memory_order_relaxed);
    }

    void clear() noexcept
    {
        const Guard guard;
        queue_.clear();
    }

    void reset_dropped() noexcept
    {
        dropped_.store(0U, std::memory_order_relaxed);
    }

    static constexpr std::size_t capacity() noexcept
    {
        return core::RingBuffer<T, Capacity>::capacity();
    }

private:
    core::RingBuffer<T, Capacity> queue_{};
    std::atomic<std::uint32_t> dropped_{0U};
};
}    // namespace unimux::system
