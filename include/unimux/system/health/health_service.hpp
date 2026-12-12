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
 * @file health_service.hpp
 * @brief 故障汇总:把不同设备的故障条件收集成统一故障字。
 * @date 2026-12-06
 * @details 只认识当前是否故障的回调,不认识设备类型;去抖与锁存在这里统一做,
 *          避免每个调用点各写一遍时间戳状态机。典型故障源是 IMU 离线、姿态失效、
 *          执行器反馈超时、遥控失联、队列持续丢帧。
 * @note 下列约定对所有故障源一致:update 只在同一个任务里调用;
 *       回调返回 true 表示当前处于故障状态;第 i 个注册源对应故障字的 bit i。
 * @note 去抖是连续故障达到 debounce 才置位,期间恢复则重新计时。
 * @note 锁存是置位后保持到 clear_latched(),适合通信错误、越限这类需要确认的故障。
 * @note 不负责恢复流程,恢复步骤由设备本身和固件编排。
 * @note 跨任务读取时使用 snapshot(),它按值返回状态并限制重试次数。
 */
#pragma once

#include "unimux/core/callback.hpp"
#include "unimux/core/latest_value.hpp"
#include "unimux/core/result.hpp"
#include "unimux/core/status.hpp"
#include "unimux/core/time.hpp"

#include <cstddef>
#include <cstdint>

namespace unimux::system
{
/**
 * @brief 单个故障源的配置
 */
struct HealthSourceConfig
{
    const char *name{nullptr};    ///< 故障源名,生命周期需覆盖登记期
    core::Duration debounce{};    ///< 连续故障多久才置位,0 表示立即
    bool latch{false};            ///< 置位后是否保持到 clear_latched()
};

/**
 * @brief 单个故障源的状态
 */
struct HealthState
{
    const char *name{nullptr};      ///< 故障源名
    core::TimePoint since{};        ///< 当前状态的起始时刻
    std::uint32_t triggers{0U};     ///< 累计置位次数
    bool is_faulty{false};          ///< 当前是否处于故障
};

/**
 * @brief 故障汇总服务
 * @details 所有故障源并成 32 位故障字,由上层安全任务按位取用。
 */
class HealthService
{
public:
    /// 故障检查回调,返回 true 表示当前处于故障状态
    using CheckFunction = core::Callback<bool(core::TimePoint)>;

    /// 故障回调,在故障字出现新增位的那一次 update 调用,收到整幅故障字
    /// @note 目标必须 noexcept,因为 update() 本身是 noexcept。
    using FaultHandler = core::Callback<void(std::uint32_t) noexcept>;

    /// 故障字是 32 位;当前注册上限 8,余量留给后续扩容
    static constexpr std::size_t MAX_SOURCES = 8U;

    /**
     * @brief 跨任务读取用的按值快照
     */
    struct Snapshot
    {
        std::uint32_t fault_bits{0U};
        std::size_t source_count{0U};
        HealthState states[MAX_SOURCES]{};

        [[nodiscard]] std::uint32_t faults() const noexcept
        {
            return fault_bits;
        }

        [[nodiscard]] bool is_ok() const noexcept
        {
            return fault_bits == 0U;
        }

        [[nodiscard]] std::size_t count() const noexcept
        {
            return source_count;
        }

        [[nodiscard]] core::Result<HealthState> state(std::size_t index) const noexcept
        {
            if (index >= source_count)
            {
                return {core::StatusCode::OutOfRange, core::Source::System};
            }
            return states[index];
        }
    };

    /**
     * @brief 登记一个故障源
     * @param config 故障源配置
     * @param check 检查回调
     * @return 故障源下标;空回调、空名字或负去抖时间返回 InvalidArgument,
     *         表已满返回 Overflow
     */
    [[nodiscard]] core::Result<std::size_t> add(const HealthSourceConfig &config,
                                                CheckFunction check) noexcept
    {
        using core::Source;
        using core::StatusCode;

        if (!check.is_valid() || config.name == nullptr || config.debounce.count() < 0)
        {
            return {StatusCode::InvalidArgument, Source::System};
        }
        if (count_ >= MAX_SOURCES)
        {
            return {StatusCode::Overflow, Source::System};
        }

        Slot &slot = slots_[count_];
        slot = Slot{};
        slot.config = config;
        slot.check = check;
        slot.state.name = config.name;
        const std::size_t index = count_++;
        publish_snapshot();
        return index;
    }

    /**
     * @brief 绑定故障回调
     * @param handler 回调,传空回调即解绑
     */
    void set_on_fault(FaultHandler handler) noexcept
    {
        on_fault_ = handler;
    }

    /**
     * @brief 推进一拍,刷新所有故障源
     * @param now 当前时刻
     * @note 采集任务或安全任务每拍调用。只在故障字出现新增位时触发一次回调,
     *       回调仍收到整幅故障字,调用方按位取用。
     */
    void update(core::TimePoint now) noexcept
    {
        const std::uint32_t faults_before = faults_;
        for (std::size_t index = 0U; index < count_; ++index)
        {
            Slot &slot = slots_[index];
            if (slot.check(now))
            {
                if (slot.state.is_faulty)
                {
                    continue;
                }
                if (!slot.is_pending)
                {
                    slot.is_pending = true;
                    slot.pending_since = now;
                }
                if (now - slot.pending_since >= slot.config.debounce)
                {
                    slot.is_pending = false;
                    slot.state.is_faulty = true;
                    slot.state.since = now;
                    ++slot.state.triggers;
                    faults_ |= bit(index);
                }
                continue;
            }

            // 条件恢复:未锁存的故障立即撤掉,锁存的保持到人工清除
            slot.is_pending = false;
            if (slot.state.is_faulty && !slot.config.latch)
            {
                slot.state.is_faulty = false;
                slot.state.since = now;
                faults_ &= ~bit(index);
            }
        }

        // 有新增位就通知:只看「0 变成非 0」会让已有故障时的新故障位悄悄丢掉,
        // 上层的安全任务收不到。回调仍收到整幅故障字,调用方按位取用。
        if (faults_ != faults_before)
        {
            publish_snapshot();
        }
        if ((faults_ & ~faults_before) != 0U && on_fault_.is_valid())
        {
            on_fault_(faults_);
        }
    }

    /**
     * @brief 当前故障字
     * @return 32 位故障字,第 i 位对应第 i 个注册源
     */
    [[nodiscard]] std::uint32_t faults() const noexcept
    {
        return faults_;
    }

    /**
     * @brief 判断当前是否没有故障
     * @return true 表示故障字为 0
     */
    [[nodiscard]] bool is_ok() const noexcept
    {
        return faults_ == 0U;
    }

    /**
     * @brief 读取某个故障源的状态
     * @param index 故障源下标
     * @return 状态的只读指针;下标越界返回 nullptr
     */
    [[nodiscard]] const HealthState *state(std::size_t index) const noexcept
    {
        return index < count_ ? &slots_[index].state : nullptr;
    }

    /**
     * @brief 已登记的故障源数
     * @return 故障源数
     */
    [[nodiscard]] std::size_t count() const noexcept
    {
        return count_;
    }

    /**
     * @brief 读取跨任务安全的故障与源状态快照
     * @return 故障字、源数量与每个源的状态副本
     */
    [[nodiscard]] core::Result<Snapshot> snapshot() const noexcept
    {
        core::LatestValue<Snapshot>::Reading reading{};
        if (!published_.try_read_with_version(reading, 3U))
        {
            return {core::StatusCode::Busy, core::Source::System};
        }
        return reading.value;
    }

    /**
     * @brief 清除所有锁存故障并重新开始去抖
     * @param now 当前时刻
     * @note 未锁存的故障不受影响。
     */
    void clear_latched(core::TimePoint now) noexcept
    {
        for (std::size_t index = 0U; index < count_; ++index)
        {
            Slot &slot = slots_[index];
            if (slot.config.latch)
            {
                slot.is_pending = false;
                if (slot.state.is_faulty)
                {
                    slot.state.is_faulty = false;
                    slot.state.since = now;
                    faults_ &= ~bit(index);
                }
            }
        }
        publish_snapshot();
    }

    /**
     * @brief 清空全部登记与故障字
     */
    void reset() noexcept
    {
        for (std::size_t index = 0U; index < MAX_SOURCES; ++index)
        {
            slots_[index] = Slot{};
        }
        count_ = 0U;
        faults_ = 0U;
        publish_snapshot();
    }

private:
    /**
     * @brief 一个故障源的运行时状态
     */
    struct Slot
    {
        HealthSourceConfig config{};     ///< 故障源配置
        CheckFunction check{};           ///< 检查回调
        HealthState state{};             ///< 对外状态
        core::TimePoint pending_since{}; ///< 本轮连续故障的起始时刻
        bool is_pending{false};          ///< 是否处在去抖等待中
    };

    /**
     * @brief 下标转故障字的位
     * @param index 故障源下标
     * @return 对应位的掩码
     */
    static constexpr std::uint32_t bit(std::size_t index) noexcept
    {
        return std::uint32_t{1U} << index;
    }

    void publish_snapshot() noexcept
    {
        Snapshot snapshot{};
        snapshot.fault_bits = faults_;
        snapshot.source_count = count_;
        for (std::size_t index = 0U; index < count_; ++index)
        {
            snapshot.states[index] = slots_[index].state;
        }
        published_.publish(snapshot);
    }

    Slot slots_[MAX_SOURCES]{};      ///< 故障源表
    FaultHandler on_fault_{};        ///< 故障回调
    std::uint32_t faults_{0U};       ///< 当前故障字
    std::size_t count_{0U};          ///< 已登记故障源数
    core::LatestValue<Snapshot> published_{};    ///< 跨任务读取的按值快照
};
}    // namespace unimux::system
