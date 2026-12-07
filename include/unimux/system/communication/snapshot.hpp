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
 * @file snapshot.hpp
 * @brief 单值快照:写入整体替换,读取拿到一份一致的副本。
 * @date 2026-12-06
 * @details 与覆盖队列的区别是只保留最新一份,适合姿态、遥控状态这类只关心当前值的数据。
 *          读取返回值与版本号的组合,版本号每次写入递增,调用方可据此判断值是否变过。
 * @note Guard 的作用域必须覆盖写者和所有读者。单核任务与中断之间可用保存并恢复
 *       中断屏蔽的 Guard,任务之间也可以用互斥锁。
 */
#pragma once
#include <cstdint>
#include <type_traits>

namespace unimux::system
{
/**
 * @brief 单值快照
 * @tparam T 值类型,必须可平凡复制
 * @tparam Guard 守卫类型,构造与析构必须不抛异常
 */
template <typename T, typename Guard>
class Snapshot
{
    static_assert(std::is_trivially_copyable_v<T>);
    static_assert(std::is_nothrow_default_constructible_v<Guard>);
    static_assert(std::is_nothrow_destructible_v<Guard>);

public:
    /**
     * @brief 一次读取的结果
     */
    struct Reading
    {
        T value{};                    ///< 读取到的值
        std::uint32_t version{0U};    ///< 该值的写入版本号,每次写入递增
    };

    /// 构造空快照,值为 T{},版本为 0
    Snapshot() noexcept = default;

    /**
     * @brief 用初值构造
     * @param initial 初始值,版本置为 1
     */
    explicit Snapshot(const T &initial) noexcept
        : reading_{initial, 1U}
    {
    }

    /// 不可拷贝:快照内部持有同步状态
    Snapshot(const Snapshot &) = delete;
    Snapshot &operator=(const Snapshot &) = delete;

    /**
     * @brief 写入新值,整体替换旧值
     * @param value 新值
     * @note 整个写入在 Guard 作用域内完成,版本号自增。
     */
    void write(const T &value) noexcept
    {
        const Guard guard;
        reading_.value = value;
        ++reading_.version;
    }

    /**
     * @brief 读取当前值与版本号
     * @return 值和版本号的一致副本
     */
    [[nodiscard]] Reading read() const noexcept
    {
        const Guard guard;
        return reading_;
    }

private:
    Reading reading_{};    ///< 当前值与版本号
};
}    // namespace unimux::system
