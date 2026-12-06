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
 * @brief 单写者(中断) / 单读者(任务) 的「最新值」发布器。
================================================================================
 */
/**
 * @file latest_value.hpp
 * @brief 单写者(中断) / 单读者(任务) 的「最新值」发布器。
 * @note 为什么需要它:异步采集的驱动要把「最近一帧原始字节 + 时间戳」交给任务,
 *       写者是中断、读者是任务。Device 层既不能用平台临界区(会反向依赖 Pal),
 *       也不能用 System::Snapshot(会反向依赖 System),所以同步机制必须落在 Core。
 * @note 用 seqlock:写者在写前后各推进一次序号,读者在读前后比对序号,
 *       不一致就重读。读者不需要关中断,写者也不需要等待。
 * @note 只保证「读到的是某一帧的完整副本」,不保证「读到的是最新的那帧」。
 *       需要判断是否新帧时用 version()。
 */
#pragma once
#include <atomic>
#include <cstdint>
#include <type_traits>

namespace unimux::core
{
/**
 * @brief 单写者 / 单读者最新值发布器
 * @tparam T 必须是可平凡复制的类型,保证拷贝过程中没有构造/析构副作用
 */
template <class T>
class LatestValue
{
    static_assert(std::is_trivially_copyable_v<T>,
                  "LatestValue 只支持可平凡复制的类型:seqlock 的拷贝不能有副作用");

public:
    constexpr LatestValue() noexcept = default;

    LatestValue(const LatestValue &) = delete;
    LatestValue &operator=(const LatestValue &) = delete;

    /**
     * @brief 发布一帧。通常在中断里调用。
     * @note 只允许一个写者。多个中断同时发布会让序号交错,读者永远读不到稳定帧。
     * @param value 新值
     */
    void publish(const T &value) noexcept
    {
        const std::uint32_t seq = seq_.load(std::memory_order_relaxed);
        // 奇数表示「正在写」。先推序号再写数据,读者看到奇数就直接重试。
        seq_.store(seq + 1U, std::memory_order_relaxed);
        std::atomic_thread_fence(std::memory_order_release);
        value_ = value;
        std::atomic_thread_fence(std::memory_order_release);
        // 偶数表示「写完了、内容稳定」。
        seq_.store(seq + 2U, std::memory_order_release);
    }

    /**
     * @brief 取一份完整副本。通常在任务里调用。
     * @note 不关中断。写入期间被抢占时,序号会变,循环重读到拿到一致副本为止。
     * @return T 某一帧的完整内容(初始化后到首次 publish 之间是默认值)
     */
    [[nodiscard]] T read() const noexcept
    {
        for (;;)
        {
            const std::uint32_t before = seq_.load(std::memory_order_acquire);
            if ((before & 1U) != 0U)
            {
                continue;    // 正在写,这一轮没有可用的稳定帧
            }
            const T snapshot = value_;
            std::atomic_thread_fence(std::memory_order_acquire);
            if (seq_.load(std::memory_order_relaxed) == before)
            {
                return snapshot;
            }
            // 拷贝期间被写过,重读
        }
    }

    /**
     * @brief 发布计数,每次 publish 加 1
     * @note 用来判断「这次读到的是不是新的一帧」,避免把同一帧重复喂给滤波器
     *       (重复喂会让积分随调用次数虚增)。
     * @return std::uint32_t 已发布帧数
     */
    [[nodiscard]] std::uint32_t version() const noexcept
    {
        return seq_.load(std::memory_order_acquire) / 2U;
    }

private:
    mutable std::atomic<std::uint32_t> seq_{0U};
    T value_{};
};
}    // namespace unimux::core
