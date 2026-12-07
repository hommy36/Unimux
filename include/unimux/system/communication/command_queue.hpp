// ================================================================================
//
//           ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
//           ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
//           ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
//           ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
//           ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
//            ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
//
// ================================================================================
/**
 * @file command_queue.hpp
 * @brief 一次性命令队列:顺序与不丢失优先,满时拒绝新消息。
 * @date 2026-12-06
 * @details 典型用途是模式切换、校准请求这类动作,丢掉一条可能意味着事故,所以满时
 *          宁可拒绝新命令也不覆盖旧命令。拒绝次数由 rejected() 累计,
 *          调用方据此决定重试还是上报。
 * @note 单生产者单消费者,pop 与 clear 均由消费者执行。
 */
#pragma once
#include "unimux/core/ring_buffer.hpp"
#include "unimux/core/status.hpp"
#include <atomic>
#include <cstddef>
#include <cstdint>

namespace unimux::system
{
/**
 * @brief 一次性命令队列
 * @tparam T 命令类型
 * @tparam Capacity 容量,由底层环形缓冲给出
 */
template <typename T, std::size_t Capacity>
class CommandQueue
{
public:
    /**
     * @brief 写入一条命令
     * @param value 命令
     * @return 成功返回 Ok;队列已满返回 Overflow,消息被拒绝
     * @note 返回 Overflow 时 rejected() 加一。
     */
    [[nodiscard]] core::Status push(const T &value) noexcept
    {
        if (!queue_.try_push(value))
        {
            rejected_.fetch_add(1U, std::memory_order_relaxed);
            return {core::StatusCode::Overflow, core::Source::System};
        }
        return core::Ok;
    }

    /**
     * @brief 取出一条命令
     * @param value 输出参数,取出的命令写入这里
     * @return true 表示取到;false 表示队列为空
     */
    bool pop(T &value) noexcept
    {
        return queue_.pop(value);
    }

    /**
     * @brief 当前命令数
     * @return 队列中的命令数
     */
    [[nodiscard]] std::size_t size() const noexcept
    {
        return queue_.size();
    }

    /**
     * @brief 判断队列是否为空
     * @return true 表示没有命令
     */
    [[nodiscard]] bool is_empty() const noexcept
    {
        return queue_.is_empty();
    }

    /**
     * @brief 判断队列是否已满
     * @return true 表示已满,下一次 push 会被拒绝
     */
    [[nodiscard]] bool is_full() const noexcept
    {
        return queue_.is_full();
    }

    /**
     * @brief 累计被拒绝的命令数
     * @return 自上次 reset_rejected() 起被拒绝的命令数
     */
    [[nodiscard]] std::uint32_t rejected() const noexcept
    {
        return rejected_.load(std::memory_order_relaxed);
    }

    /**
     * @brief 清空队列
     */
    void clear() noexcept
    {
        queue_.clear();
    }

    /**
     * @brief 把拒绝计数归零
     */
    void reset_rejected() noexcept
    {
        rejected_.store(0U, std::memory_order_relaxed);
    }

    /**
     * @brief 队列容量
     * @return 可容纳的命令数
     */
    static constexpr std::size_t capacity() noexcept
    {
        return core::RingBuffer<T, Capacity>::capacity();
    }

private:
    core::RingBuffer<T, Capacity> queue_{};       ///< 底层环形缓冲
    std::atomic<std::uint32_t> rejected_{0U};     ///< 被拒绝的命令计数
};
}    // namespace unimux::system
