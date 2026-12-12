// ================================================================================
//
//           ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
//           ██║   ██║  ████╗  ████║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
//           ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ███╔╝
//           ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
//           ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
//            ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
//
// ================================================================================

/**
 * @file latest_value.hpp
 * @brief 单写者 / 多读者最新值发布器。
 * @date 2026-12-06
 * @details 异步采集的驱动可把最近一帧原始数据与时间戳发布给任务。载荷按字节存入
 *          lock-free 原子对象,序号用于检测读写重叠,避免普通对象的并发读写数据竞争。
 * @note 只允许一个写者。读取返回一帧一致副本,不保证该副本是读取完成时的最新帧。
 */
#pragma once
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>

namespace unimux::core
{
/**
 * @brief 单写者最新值发布器
 * @tparam T 必须是可平凡复制的类型
 */
template <class T>
class LatestValue
{
    static_assert(std::is_trivially_copyable_v<T>,
                  "LatestValue 只支持可平凡复制的类型");
#if !(defined(__ARM_ARCH) && (__ARM_ARCH == 6) && defined(__ARM_ARCH_PROFILE) && \
      (__ARM_ARCH_PROFILE == 'M'))
    static_assert(std::atomic<std::uint32_t>::is_always_lock_free,
                  "LatestValue 需要 lock-free 的 32 位原子操作");
#else
    // ARMv6-M (Cortex-M0/M0+) 无 LDREX/STREX, GCC 把 is_always_lock_free 置 false;
    // 单核 M0/M0+ 的对齐 32 位读写硬件天然原子,并由 stm32_atomic_shim.cpp 提供 __atomic_load/store_4。
    static_assert(sizeof(std::atomic<std::uint32_t>) == sizeof(std::uint32_t),
                  "ARMv6-M 32 位原子对象不得含内嵌锁");
#endif

public:
    /**
     * @brief 一次读取的载荷与发布版本
     */
    struct Reading
    {
        T value{};                    ///< 读取到的值
        std::uint64_t version{0U};    ///< 该值的发布版本
    };

    static_assert(std::is_trivially_copyable_v<Reading>);

    /// 默认值为 T{},版本为 0
    LatestValue() noexcept
    {
        store_words(slots_[0U], Reading{});
        store_words(slots_[1U], Reading{});
    }

    LatestValue(const LatestValue &) = delete;
    LatestValue &operator=(const LatestValue &) = delete;

    /**
     * @brief 发布一帧。通常在中断或低优先级任务里调用。
     * @note 总是写入非活跃槽再原子切换 latest_,单核 RTOS 上即使写到一半被高优先级读者抢占,
     *       读者仍直接拿到另一槽的完整历史帧,绝不发生优先级反转死锁。
     * @note 多写者必须由调用方串行化。
     * @param value 新值
     */
    void publish(const T &value) noexcept
    {
        const std::uint32_t next = latest_.load(std::memory_order_relaxed) ^ 1U;
        const std::uint32_t seq = seq_[next].load(std::memory_order_relaxed);
        seq_[next].store(seq + 1U, std::memory_order_relaxed);
        std::atomic_thread_fence(std::memory_order_release);

        const Reading next_reading{value, ++version_};
        store_words(slots_[next], next_reading);

        seq_[next].store(seq + 2U, std::memory_order_release);
        latest_.store(next, std::memory_order_release);
    }

    /**
     * @brief 读取一份稳定副本,多核并发时重试直到拿到一致帧
     * @return 载荷与对应版本。首次 publish 前载荷为默认值,版本为 0
     */
    [[nodiscard]] Reading read_with_version() const noexcept
    {
        Reading snapshot{};
        while (!try_read_with_version(snapshot, 3U))
        {
        }
        return snapshot;
    }

    /**
     * @brief 有限次尝试读取一份一致副本
     * @param snapshot 成功时接收载荷与版本
     * @param attempts 最大读取次数
     * @return 成功取得一致副本时返回 true
     */
    [[nodiscard]] bool try_read_with_version(Reading &snapshot,
                                             std::size_t attempts) const noexcept
    {
        for (std::size_t attempt = 0U; attempt < attempts; ++attempt)
        {
            const std::uint32_t idx = latest_.load(std::memory_order_acquire);
            const std::uint32_t before = seq_[idx].load(std::memory_order_acquire);
            if ((before & 1U) != 0U)
            {
                continue;
            }

            const Reading candidate = load_words(slots_[idx]);
            std::atomic_thread_fence(std::memory_order_acquire);
            const std::uint32_t after = seq_[idx].load(std::memory_order_relaxed);
            if (before == after)
            {
                std::memcpy(&snapshot, &candidate, sizeof(snapshot));
                return true;
            }
        }
        return false;
    }

    /**
     * @brief 读取最新载荷
     * @return 某一帧的完整值
     */
    [[nodiscard]] T read() const noexcept
    {
        return read_with_version().value;
    }

    /**
     * @brief 读取最近发布版本
     * @return 版本号
     */
    [[nodiscard]] std::uint64_t version() const noexcept
    {
        return read_with_version().version;
    }

private:
    static constexpr std::size_t PAYLOAD_BYTES = sizeof(Reading);
    static constexpr std::size_t WORD_COUNT =
        (PAYLOAD_BYTES + sizeof(std::uint32_t) - 1U) / sizeof(std::uint32_t);

    using WordBuffer = std::array<std::atomic<std::uint32_t>, WORD_COUNT>;

    static void store_words(WordBuffer &dst, const Reading &reading) noexcept
    {
        std::array<std::uint32_t, WORD_COUNT> words{};
        std::memcpy(words.data(), &reading, PAYLOAD_BYTES);
        for (std::size_t index = 0U; index < WORD_COUNT; ++index)
        {
            dst[index].store(words[index], std::memory_order_relaxed);
        }
    }

    [[nodiscard]] static Reading load_words(const WordBuffer &src) noexcept
    {
        std::array<std::uint32_t, WORD_COUNT> words{};
        for (std::size_t index = 0U; index < WORD_COUNT; ++index)
        {
            words[index] = src[index].load(std::memory_order_relaxed);
        }

        Reading reading{};
        std::memcpy(static_cast<void *>(&reading), static_cast<const void *>(words.data()),
                    PAYLOAD_BYTES);
        return reading;
    }

    std::atomic<std::uint32_t> latest_{0U};
    std::atomic<std::uint32_t> seq_[2U]{};
    WordBuffer slots_[2U]{};
    std::uint64_t version_{0U};    ///< 只由唯一写者递增
};
}    // namespace unimux::core
