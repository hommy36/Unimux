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
 * @brief unimux 库文件:include/unimux/system/health/health_service.hpp
================================================================================
 */
#pragma once

#include "unimux/core/callback.hpp"
#include "unimux/core/result.hpp"
#include "unimux/core/status.hpp"
#include "unimux/core/time.hpp"

#include <cstddef>
#include <cstdint>

// 故障汇总:把不同设备的故障条件收集成统一故障字。
//
// 只认识"当前是否故障"的回调,不认识设备类型;去抖与锁存由这里统一做,
// 避免每个调用点各写一遍时间戳状态机。典型故障源:IMU 离线、姿态失效、
// 执行器反馈超时、遥控失联、队列持续丢帧。
//
// 约定:
//   - update 只在同一个任务里调用
//   - 回调返回 true 表示当前处于故障状态
//   - 第 i 个注册源对应故障字的 bit i
//   - 去抖:连续故障达到 debounce 才置位,期间恢复则重新计时
//   - 锁存:置位后保持到 clear_latched(),适合通信错误、越限等需要确认的故障
//   - 不负责恢复流程;恢复步骤由设备本身和固件编排
//   - 故障字每次出现新增位的那一次 update 调用 set_on_fault 绑定的回调(默认空),回调收到整幅故障字
namespace unimux::system
{
struct HealthSourceConfig
{
    const char *name{nullptr};
    core::Duration debounce{};    // 连续故障多久才置位;0 表示立即
    bool latch{false};            // 置位后是否保持到 clear_latched()
};

struct HealthState
{
    const char *name{nullptr};
    core::TimePoint since{};      // 当前状态的起始时刻
    std::uint32_t triggers{0U};   // 累计置位次数
    bool is_faulty{false};
};

class HealthService
{
public:
    // 返回 true 表示当前故障。
    using CheckFunction = core::Callback<bool(core::TimePoint)>;

    // 故障字出现新增位的那一次 update 调用,收到整幅故障字。
    // 目标必须 noexcept:update() 本身是 noexcept。
    using FaultHandler = core::Callback<void(std::uint32_t) noexcept>;

    // 故障字是 32 位;当前注册上限 8,余量留给后续扩容。
    static constexpr std::size_t MAX_SOURCES = 8U;

    // 返回故障源下标。空回调、空名字或负去抖时间返回 InvalidArgument,表已满返回 Overflow。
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
        return count_++;
    }

    // 绑定故障回调;传空回调即解绑。
    void set_on_fault(FaultHandler handler) noexcept
    {
        on_fault_ = handler;
    }

    // 采集任务或安全任务每拍调用。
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
        if ((faults_ & ~faults_before) != 0U && on_fault_.is_valid())
        {
            on_fault_(faults_);
        }
    }

    [[nodiscard]] std::uint32_t faults() const noexcept
    {
        return faults_;
    }

    [[nodiscard]] bool is_ok() const noexcept
    {
        return faults_ == 0U;
    }

    [[nodiscard]] const HealthState *state(std::size_t index) const noexcept
    {
        return index < count_ ? &slots_[index].state : nullptr;
    }

    [[nodiscard]] std::size_t count() const noexcept
    {
        return count_;
    }

    // 清除所有锁存故障,重新开始去抖。未锁存的故障不受影响。
    void clear_latched(core::TimePoint now) noexcept
    {
        for (std::size_t index = 0U; index < count_; ++index)
        {
            Slot &slot = slots_[index];
            slot.is_pending = false;
            if (slot.config.latch && slot.state.is_faulty)
            {
                slot.state.is_faulty = false;
                slot.state.since = now;
                faults_ &= ~bit(index);
            }
        }
    }

    void reset() noexcept
    {
        for (std::size_t index = 0U; index < MAX_SOURCES; ++index)
        {
            slots_[index] = Slot{};
        }
        count_ = 0U;
        faults_ = 0U;
    }

private:
    struct Slot
    {
        HealthSourceConfig config{};
        CheckFunction check{};
        HealthState state{};
        core::TimePoint pending_since{};
        bool is_pending{false};
    };

    static constexpr std::uint32_t bit(std::size_t index) noexcept
    {
        return std::uint32_t{1U} << index;
    }

    Slot slots_[MAX_SOURCES]{};
    FaultHandler on_fault_{};
    std::uint32_t faults_{0U};
    std::size_t count_{0U};
};
}    // namespace unimux::system
