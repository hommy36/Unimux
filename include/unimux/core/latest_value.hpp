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
    static_assert(std::atomic<std::uint8_t>::is_always_lock_free,
                  "LatestValue 需要 lock-free 的字节原子操作");
    static_assert(std::atomic<std::uint32_t>::is_always_lock_free,
                  "LatestValue 需要 lock-free 的序号原子操作");
#else
    // ARMv6-M (Cortex-M0/M0+) 无 LDREX/STREX, GCC 把 is_always_lock_free 置 false;
    // 实际上单核 M0/M0+ 的 1/4 字节读写由硬件天然原子并由 stm32_atomic_shim.cpp 提供 __atomic_load/store。
    static_assert(sizeof(std::atomic<std::uint8_t>) == sizeof(std::uint8_t),
                  "ARMv6-M 字节原子对象不得含内嵌锁");
    static_assert(sizeof(std::atomic<std::uint32_t>) == sizeof(std::uint32_t),
                  "ARMv6-M 序号原子对象不得含内嵌锁");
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
        store_payload(Reading{});
    }

    LatestValue(const LatestValue &) = delete;
    LatestValue &operator=(const LatestValue &) = delete;

    /**
     * @brief 发布一帧。通常在中断里调用。
     * @note 多写者必须由调用方串行化。
     * @param value 新值
     */
    void publish(const T &value) noexcept
    {
        const std::uint32_t sequence = sequence_.load(std::memory_order_seq_cst);
        sequence_.store(sequence + 1U, std::memory_order_seq_cst);

        const Reading next{value, ++version_};
        store_payload(next);

        sequence_.store(sequence + 2U, std::memory_order_seq_cst);
    }

    /**
     * @brief 读取一份稳定副本,需要时持续重试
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
            const std::uint32_t before = sequence_.load(std::memory_order_seq_cst);
            if ((before & 1U) != 0U)
            {
                continue;
            }

            const Reading candidate = load_payload();
            const std::uint32_t after = sequence_.load(std::memory_order_seq_cst);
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

    void store_payload(const Reading &reading) noexcept
    {
        std::array<std::uint8_t, PAYLOAD_BYTES> bytes{};
        std::memcpy(bytes.data(), &reading, sizeof(reading));
        for (std::size_t index = 0U; index < PAYLOAD_BYTES; ++index)
        {
            payload_[index].store(bytes[index], std::memory_order_seq_cst);
        }
    }

    [[nodiscard]] Reading load_payload() const noexcept
    {
        std::array<std::uint8_t, PAYLOAD_BYTES> bytes{};
        for (std::size_t index = 0U; index < PAYLOAD_BYTES; ++index)
        {
            bytes[index] = payload_[index].load(std::memory_order_seq_cst);
        }

        Reading reading{};
        std::memcpy(&reading, bytes.data(), sizeof(reading));
        return reading;
    }

    mutable std::atomic<std::uint32_t> sequence_{0U};
    std::array<std::atomic<std::uint8_t>, PAYLOAD_BYTES> payload_{};
    std::uint64_t version_{0U};    ///< 只由唯一写者递增
};
}    // namespace unimux::core
