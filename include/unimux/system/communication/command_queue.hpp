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
 * @brief unimux 库文件:include/unimux/system/communication/command_queue.hpp
================================================================================
 */
#pragma once
#include "unimux/core/ring_buffer.hpp"
#include "unimux/core/status.hpp"
#include <atomic>
#include <cstddef>
#include <cstdint>

namespace unimux::system
{
// 一次性命令/事件队列:顺序和“不丢”优先,满时拒绝新消息。
// 典型用途是模式切换、校准请求这类动作,丢掉一条可能意味着事故。
// 单生产者、单消费者。pop 和 clear 均由消费者执行。
template <typename T, std::size_t Capacity>
class CommandQueue
{
public:
    // 队列已满时返回 Overflow,消息被拒绝,rejected() 加一。
    [[nodiscard]] core::Status push(const T &value) noexcept
    {
        if (!queue_.try_push(value))
        {
            rejected_.fetch_add(1U, std::memory_order_relaxed);
            return {core::StatusCode::Overflow, core::Source::System};
        }
        return core::Ok;
    }

    bool pop(T &value) noexcept
    {
        return queue_.pop(value);
    }

    [[nodiscard]] std::size_t size() const noexcept
    {
        return queue_.size();
    }

    [[nodiscard]] bool is_empty() const noexcept
    {
        return queue_.is_empty();
    }

    [[nodiscard]] bool is_full() const noexcept
    {
        return queue_.is_full();
    }

    // 累计被拒绝的消息数。
    [[nodiscard]] std::uint32_t rejected() const noexcept
    {
        return rejected_.load(std::memory_order_relaxed);
    }

    void clear() noexcept
    {
        queue_.clear();
    }

    void reset_rejected() noexcept
    {
        rejected_.store(0U, std::memory_order_relaxed);
    }

    static constexpr std::size_t capacity() noexcept
    {
        return core::RingBuffer<T, Capacity>::capacity();
    }

private:
    core::RingBuffer<T, Capacity> queue_{};
    std::atomic<std::uint32_t> rejected_{0U};
};
}    // namespace unimux::system
