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
 * @file ring_buffer.hpp
 * @brief 提供统一的环形缓冲区 RingBuffer。
 * @date 2026-11-28
 * @note 使用 try_push 推送元素时允许 SPSC 并发使用。
 * @note 使用时如果未自行实现并发控制，需要确保只允许一个写入方和一个消费方。
 */
#pragma once
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>

namespace unimux::core
{
/**
 * @brief 环形视图范围，begin 表明该段数据的起始位置，size 表明该段数据的长度
 */
struct RingView
{
    std::uint32_t begin{0U};    ///< 起始位置
    std::size_t size{0U};       ///< 长度
};

/**
 * @brief 环形缓冲区，容量编译期固定
 * @note 在确保可靠性的前提下如果未自行实现并发控制，需要确保只有一个写入方和一个消费方
 * @note 使用 try_push 推送元素时允许 SPSC 并发使用
 * @note 元素类型必须可平凡复制
 * @tparam T 元素类型
 * @tparam Capacity 缓冲区容量
 */
template <typename T, std::size_t Capacity>
class RingBuffer
{
    static_assert(Capacity >= 2U, "容量至少为 2");
    static_assert((Capacity & (Capacity - 1U)) == 0U, "容量必须是 2 的幂以保证 32 位索引回绕连续");
    static_assert(std::is_trivially_copyable_v<T>, "元素必须可平凡复制");
    static_assert(std::is_default_constructible_v<T>, "元素必须可默认构造");
    // M0/M0+ 没有 LDREX/STREX，is_always_lock_free 为假，于是使用原子量是否与 32 位整数同宽为判断标准；
    static_assert(sizeof(std::atomic<std::uint32_t>) == 4, "原子量必须与 32 位整数同宽");

public:
    /**
     * @brief 尝试推送一个元素到缓冲区
     * @note 非覆盖模式，当缓冲区不足以容纳新元素时，推送失败，返回 false
     * @param value 元素
     * @return true 成功
     * @return false 失败
     */
    bool try_push(const T &value) noexcept
    {
        // 原子读取 tail 和 head
        const std::uint32_t tail = tail_.load(std::memory_order_relaxed);
        const std::uint32_t head = head_.load(std::memory_order_acquire);
        // 检查缓冲区是否已满
        if (tail - head >= Capacity)
        {
            return false;
        }
        // 写入新元素
        buffer_[slot_index(tail)] = value;
        tail_.store(tail + 1U, std::memory_order_release);
        return true;
    }

    /**
     * @brief 强制推送一个元素到缓冲区
     * @note 覆盖模式，当缓冲区已满时，覆盖最旧的元素
     * @note 返回 false 时，不代表推送失败而是因为缓冲区已满，导致本次推送覆盖了旧元素
     * @param value 元素
     * @return true 本次推送成功且未覆盖旧元素
     * @return false 本次推送覆盖了旧元素
     */
    bool push(const T &value) noexcept
    {
        // 原子读取 tail 和 head
        const std::uint32_t tail = tail_.load(std::memory_order_relaxed);
        const std::uint32_t head = head_.load(std::memory_order_acquire);

        // 检查缓冲区是否已满
        bool is_overwritten = false;
        if ((tail - head) >= Capacity)
        {
            // 移动头索引，放弃对最旧元素的管理
            head_.store(head + 1U, std::memory_order_release);
            is_overwritten = true;
        }
        // 写入新元素
        buffer_[slot_index(tail)] = value;
        tail_.store(tail + 1U, std::memory_order_release);
        return !is_overwritten;
    }

    /**
     * @brief 从缓冲区取出一个最旧的元素
     * @note 读取并删除被读取的元素，当缓冲区为空时，取出失败，返回 false
     * @param value 取出的元素
     * @return true 成功
     * @return false 失败
     */
    bool pop(T &value) noexcept
    {
        // 查找头索引
        const std::uint32_t head = head_.load(std::memory_order_relaxed);
        // 检查缓冲区是否为空
        if (head == tail_.load(std::memory_order_acquire))
        {
            return false;
        }
        value = buffer_[slot_index(head)];
        head_.store(head + 1U, std::memory_order_release);
        return true;
    }

    /**
     * @brief 查看缓冲区中最多 capacity 个最旧元素
     * @note 不修改缓冲区的任何数据，仅将元素复制到目标数组
     * @warning 因为数据拷贝可能是分段的，所以调用时需确保写入方和消费方没有并发操作
     * @param destination 用于存放读到的元素的缓冲区数组
     * @param capacity 最大查看元素数量
     * @return RingView 视图范围
     */
    RingView peek(T *destination, std::size_t capacity) const noexcept
    {
        if (destination == nullptr || capacity == 0U)
        {
            return RingView{};
        }

        // 计算可查看元素数量
        const std::uint32_t head = head_.load(std::memory_order_acquire);
        const std::uint32_t tail = tail_.load(std::memory_order_acquire);
        std::size_t count = static_cast<std::size_t>(tail - head);
        if (count > capacity)
        {
            count = capacity;
        }
        if (count > Capacity)
        {
            count = Capacity;
        }

        // 分成连续段和回绕段，执行两次内存拷贝
        const std::size_t offset = slot_index(head);
        std::size_t first_count = Capacity - offset;    // 第一段连续段元素数量
        if (first_count > count)
        {
            first_count = count;
        }
        std::memcpy(destination, &buffer_[offset], first_count * sizeof(T));
        // 判断是否有回绕段元素需要拷贝
        if (count > first_count)
        {
            std::size_t second_count = count - first_count;
            std::memcpy(destination + first_count, &buffer_[0], second_count * sizeof(T));
        }
        return RingView{head, count};
    }

    /**
     * @brief 把读位置推进到指定绝对序号,删除掉它之前的全部元素
     * @param position 目标位置
     */
    void consume_to(std::uint32_t position) noexcept
    {
        // 计算需要推进的元素数量
        const std::uint32_t head = head_.load(std::memory_order_relaxed);
        const std::int32_t delta = static_cast<std::int32_t>(position - head);
        if (delta <= 0)
        {
            return;
        }
        // 计算推进目标位置
        const std::uint32_t tail = tail_.load(std::memory_order_acquire);
        const std::uint32_t pending = tail - head;          // 可读元素数量
        if (delta >= static_cast<std::int32_t>(pending))    // 需要消费数量超过可读元素数量,直接推进到写位置
        {
            head_.store(tail, std::memory_order_release);
            return;
        }
        head_.store(position, std::memory_order_release);
    }

    /**
     * @brief 获取缓冲区内最旧元素的绝对序号，即下一个 pop 会取到的位置
     * @return std::uint32_t 最旧元素的绝对序号
     */
    [[nodiscard]] std::uint32_t front_position() const noexcept
    {
        return head_.load(std::memory_order_acquire);
    }

    /**
     * @brief 获取缓冲区内最新元素的绝对序号，下一个 push 会写入的位置需在此基础上 +1
     * @return std::uint32_t 最新元素的绝对序号,缓冲区为空时返回 front_position()
     */
    [[nodiscard]] std::uint32_t back_position() const noexcept
    {
        const std::uint32_t head = head_.load(std::memory_order_acquire);
        const std::uint32_t tail = tail_.load(std::memory_order_acquire);

        return tail == head ? head : tail - 1U;
    }

    /**
     * @brief 获取缓冲区内当前元素数量
     * @return std::size_t 当前元素数量
     */
    [[nodiscard]] std::size_t size() const noexcept
    {
        // 必须先读 head_ 再读 tail_:并发消费推进 head_ 不会影响已读快照,
        // 从而避免 tail - head 无符号下溢导致空队列被钳位误报为满。
        const std::uint32_t head = head_.load(std::memory_order_acquire);
        const std::uint32_t tail = tail_.load(std::memory_order_acquire);
        const auto pending = static_cast<std::size_t>(tail - head);
        return pending > Capacity ? Capacity : pending;
    }

    /**
     * @brief 判断缓冲区是否为空
     * @return true 空
     * @return false 非空
     */
    [[nodiscard]] bool is_empty() const noexcept
    {
        return size() == 0U;
    }

    /**
     * @brief 判断缓冲区是否已满
     * @return true 已满
     * @return false 未满
     */
    [[nodiscard]] bool is_full() const noexcept
    {
        return size() >= Capacity;
    }

    /**
     * @brief 获取缓冲区容量
     * @return std::size_t 缓冲区容量
     */
    [[nodiscard]] static constexpr std::size_t capacity() noexcept
    {
        return Capacity;
    }

    /**
     * @brief 清空缓冲区,删除所有元素
     */
    void clear() noexcept
    {
        const std::uint32_t tail = tail_.load(std::memory_order_acquire);
        head_.store(tail, std::memory_order_release);
    }

private:
    /**
     * @brief 将序号映射到数组槽位索引
     * @param position 绝对序号
     * @return std::size_t 数组槽位索引
     */
    [[nodiscard]] static constexpr std::size_t slot_index(std::uint32_t position) noexcept
    {
        return static_cast<std::size_t>(position) % Capacity;
    }

    T buffer_[Capacity]{};
    std::atomic<std::uint32_t> head_{0U};    // 缓冲区头位置
    std::atomic<std::uint32_t> tail_{0U};    // 缓冲区尾位置,下一个写入位置
};
}    // namespace unimux::core
