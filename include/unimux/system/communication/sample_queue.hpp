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
 * @file sample_queue.hpp
 * @brief 连续样本队列:容量固定,写满时覆盖最旧的一条。
 * @date 2026-12-06
 * @details 每个样本都重要,典型用途是 IMU 采样:少一个样本,积分就少一段。
 *          因此满时不阻塞也不拒绝,而是覆盖最旧的一条并累加 dropped(),
 *          让调用方事后知道丢了多少,而不是在采集路径上等待。
 * @note Guard 串行化所有会访问覆盖缓冲区的操作。
 */
#pragma once
#include "unimux/core/ring_buffer.hpp"
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace unimux::system
{
/**
 * @brief 连续样本队列
 * @tparam T 样本类型
 * @tparam Capacity 容量,由底层环形缓冲给出
 * @tparam Guard 守卫类型,构造与析构必须不抛异常
 */
template <typename T, std::size_t Capacity, typename Guard>
class SampleQueue
{
    static_assert(std::is_nothrow_default_constructible_v<Guard>);
    static_assert(std::is_nothrow_destructible_v<Guard>);

public:
    /**
     * @brief 写入一个样本
     * @param value 样本
     * @return true 表示正常入队;false 表示队列已满,最旧的一条被覆盖
     * @note 返回 false 时 dropped() 加一。
     */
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

    /**
     * @brief 取出一个样本
     * @param value 输出参数,取出的样本写入这里
     * @return true 表示取到;false 表示队列为空
     */
    bool pop(T &value) noexcept
    {
        const Guard guard;
        return queue_.pop(value);
    }

    /**
     * @brief 拷贝出不消费的一段连续样本
     * @param destination 目标缓冲区
     * @param capacity 目标缓冲区能容纳的样本数
     * @return 实际拷贝的范围,含绝对序号,供 consume_to() 使用
     */
    [[nodiscard]] core::RingView peek(T *destination, std::size_t capacity) const noexcept
    {
        const Guard guard;
        return queue_.peek(destination, capacity);
    }

    /**
     * @brief 丢弃到指定绝对序号为止的样本
     * @param position 已消费到的绝对序号
     * @note 配合 peek() 使用:拷贝后再按序号确认消费。缓冲区在两次调用之间可能前进,
     *       过期的序号会被忽略。
     */
    void consume_to(std::uint32_t position) noexcept
    {
        const Guard guard;
        queue_.consume_to(position);
    }

    /**
     * @brief 当前样本数
     * @return 队列中的样本数
     */
    [[nodiscard]] std::size_t size() const noexcept
    {
        const Guard guard;
        return queue_.size();
    }

    /**
     * @brief 判断队列是否为空
     * @return true 表示没有样本
     */
    [[nodiscard]] bool is_empty() const noexcept
    {
        const Guard guard;
        return queue_.is_empty();
    }

    /**
     * @brief 判断队列是否已满
     * @return true 表示已满,下一次 push 会覆盖最旧样本
     */
    [[nodiscard]] bool is_full() const noexcept
    {
        const Guard guard;
        return queue_.is_full();
    }

    /**
     * @brief 累计被覆盖的样本数
     * @return 自上次 reset_dropped() 起被覆盖的样本数
     */
    [[nodiscard]] std::uint32_t dropped() const noexcept
    {
        return dropped_.load(std::memory_order_relaxed);
    }

    /**
     * @brief 清空队列
     */
    void clear() noexcept
    {
        const Guard guard;
        queue_.clear();
    }

    /**
     * @brief 把覆盖计数归零
     */
    void reset_dropped() noexcept
    {
        dropped_.store(0U, std::memory_order_relaxed);
    }

    /**
     * @brief 队列容量
     * @return 可容纳的样本数
     */
    static constexpr std::size_t capacity() noexcept
    {
        return core::RingBuffer<T, Capacity>::capacity();
    }

private:
    core::RingBuffer<T, Capacity> queue_{};      ///< 底层环形缓冲
    std::atomic<std::uint32_t> dropped_{0U};     ///< 被覆盖的样本计数
};
}    // namespace unimux::system
