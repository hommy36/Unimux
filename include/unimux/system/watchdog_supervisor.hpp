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
 * @file watchdog_supervisor.hpp
 * @brief 看门狗监督:所有登记任务都在期限内才喂狗。
 * @date 2026-12-06
 * @details add() 登记任务与期限,heartbeat() 由任务自己在每轮开头调用。
 *          Runtime 在主循环里检查任务期限,可选择在全部按时时再 kick()。
 *          有人超期时把超期位图交给 on_miss。
 * @note 不持有看门狗,WatchdogPort 由调用方传入。
 * @note 不建第二张期限表:期限与最后报到时刻都读 TaskMonitor 的状态。
 * @note 从未报到过的任务视为超期,注册之后必须先 heartbeat() 一次。
 * @note kick() 失败会让 update() 返回 false:喂狗失败必须向上传播,
 *       不能继续装作健康。
 */
#pragma once
#include "unimux/core/callback.hpp"
#include "unimux/core/result.hpp"
#include "unimux/core/status.hpp"
#include "unimux/core/time.hpp"
#include "unimux/pal/ports/watchdog.hpp"
#include "unimux/system/diagnostics/task_monitor.hpp"

#include <atomic>
#include <cstddef>
#include <cstdint>

namespace unimux::system
{
/**
 * @brief 看门狗监督
 * @details 把 TaskMonitor 的期限信息汇总成一次喂狗决策,避免每个任务各自判断。
 */
class WatchdogSupervisor
{
public:
    /// 超期回调,目标必须 noexcept;位图按注册顺序占位
    using FaultHandler = core::Callback<void(std::uint32_t) noexcept>;

    static constexpr std::size_t MAX_TASKS = TaskMonitor::MAX_TASKS;    ///< 可登记任务数上限

    /**
     * @brief 登记任务与期限
     * @param name 任务名
     * @param deadline 期限,必须为正
     * @return 任务下标;空名字或非正期限返回 InvalidArgument,表已满返回 Overflow
     */
    [[nodiscard]] core::Result<std::size_t> add(const char *name, core::Duration deadline) noexcept
    {
        return add(name, deadline, deadline);
    }

    /**
     * @brief 登记任务周期与看门狗期限
     * @param name 任务名
     * @param period 期望执行周期
     * @param deadline 多久没有报到判为超期
     * @return 任务下标
     */
    [[nodiscard]] core::Result<std::size_t> add(const char *name, core::Duration period,
                                                core::Duration deadline) noexcept
    {
        if (name == nullptr || period <= core::Duration::zero() ||
            deadline <= core::Duration::zero())
        {
            return {core::StatusCode::InvalidArgument, core::Source::System};
        }
        const core::Result<std::size_t> added = monitor_.add(name, period, deadline);
        if (added.is_ok())
        {
            const std::size_t idx = added.value();
            deadlines_[idx] = deadline;
            has_seen_[idx].store(false, std::memory_order_relaxed);
            last_seen_start_[idx].publish(core::TimePoint{});
        }
        return added;
    }

    /**
     * @brief 任务报到,刷新最后报到时刻
     * @param index 任务下标
     * @param now 当前时刻
     */
    void heartbeat(std::size_t index, core::TimePoint now) noexcept
    {
        monitor_.begin(index, now);
    }

    /**
     * @brief 任务本轮结束,统计耗时
     * @param index 任务下标
     * @param now 当前时刻
     */
    void finish(std::size_t index, core::TimePoint now) noexcept
    {
        monitor_.end(index, now);
    }

    /**
     * @brief 记录监督起始基线时刻
     * @param baseline 监督启动时刻
     * @note 仅由监督任务在启动首拍调用;未完成首次报到的任务以该基线起算期限,
     *       避免监督任务直接写业务任务的 TaskMonitor 槽位造成多写者竞争。
     */
    void set_baseline(core::TimePoint baseline) noexcept
    {
        baseline_ = baseline;
        has_baseline_ = true;
    }

    /**
     * @brief 检查期限并在全部按时的情况下喂狗
     * @param now 当前时刻
     * @param watchdog 看门狗端口
     * @param on_miss 超期回调,收到超期位图
     * @param kick_status 非空时写入本次 feed 的状态
     * @return true 表示全部任务都在期限内且 kick() 成功;false 表示有人超期
     *         (此时没有喂狗)或 kick() 失败
     * @note 有人超期时 kick_status 保持 Ok,调用方据此区分「有人超期」与「喂狗失败」。
     */
    bool update(core::TimePoint now, pal::WatchdogPort &watchdog, FaultHandler on_miss,
                core::Status *kick_status = nullptr) noexcept
    {
        if (!check(now, on_miss))
        {
            if (kick_status != nullptr)
            {
                *kick_status = core::Ok;
            }
            return false;
        }
        const core::Status kicked = watchdog.kick();
        if (kick_status != nullptr)
        {
            *kick_status = kicked;
        }
        return kicked.is_ok();
    }

    /**
     * @brief 当前时刻的超期位图
     * @param now 当前时刻
     * @return 位图,第 i 位对应第 i 个登记任务
     * @note 只读,不喂狗也不触发回调。写者正在发布某一帧时该任务视为按时。
     */
    [[nodiscard]] std::uint32_t missed_at(core::TimePoint now) const noexcept
    {
        std::uint32_t missed = 0U;
        for (std::size_t index = 0U; index < monitor_.count(); ++index)
        {
            const core::Result<TaskHealth> health = monitor_.health(index);
            if (!health.is_ok())
            {
                const bool seen = has_seen_[index].load(std::memory_order_acquire);
                const core::TimePoint ref = seen ? last_seen_start_[index].read() : baseline_;
                if ((!seen && !has_baseline_) || (now - ref > deadlines_[index]))
                {
                    missed |= std::uint32_t{1U} << index;
                }
                continue;
            }
            const TaskHealth &task = health.value();
            if (task.runs == 0U)
            {
                if (!has_baseline_ || (now - baseline_ > task.deadline))
                {
                    missed |= std::uint32_t{1U} << index;
                }
                continue;
            }
            if (now - task.last_start > task.deadline)
            {
                missed |= std::uint32_t{1U} << index;
            }
        }
        return missed;
    }

    /**
     * @brief 检查任务期限,不操作硬件看门狗
     * @param now 当前时刻
     * @param on_miss 超期回调,收到超期位图
     * @return true 表示所有登记任务都在期限内
     */
    bool check(core::TimePoint now, FaultHandler on_miss) noexcept
    {
        const std::uint32_t missed = evaluate_and_record(now);
        last_missed_.store(missed);
        if (missed != 0U && on_miss.is_valid())
        {
            on_miss(missed);
        }
        return missed == 0U;
    }

    /**
     * @brief 最近一次 update() 判定的超期位图
     * @return 位图
     */
    [[nodiscard]] std::uint32_t last_missed() const noexcept
    {
        return last_missed_.load();
    }

    /**
     * @brief 读取内部的执行统计
     * @return TaskMonitor 的只读引用
     */
    [[nodiscard]] const TaskMonitor &monitor() const noexcept
    {
        return monitor_;
    }

    /**
     * @brief 已登记的任务数
     * @return 任务数
     */
    [[nodiscard]] std::size_t count() const noexcept
    {
        return monitor_.count();
    }

    /**
     * @brief 清空登记与超期位图
     */
    void reset() noexcept
    {
        monitor_.reset();
        last_missed_.store(0U);
        has_baseline_ = false;
        baseline_ = core::TimePoint{};
        for (std::size_t index = 0U; index < MAX_TASKS; ++index)
        {
            deadlines_[index] = core::Duration{};
            last_seen_start_[index].publish(core::TimePoint{});
            has_seen_[index].store(false, std::memory_order_relaxed);
        }
    }

private:
    [[nodiscard]] std::uint32_t evaluate_and_record(core::TimePoint now) noexcept
    {
        std::uint32_t missed = 0U;
        for (std::size_t index = 0U; index < monitor_.count(); ++index)
        {
            const core::Result<TaskHealth> health = monitor_.health(index);
            if (!health.is_ok())
            {
                const bool seen = has_seen_[index].load(std::memory_order_acquire);
                const core::TimePoint ref = seen ? last_seen_start_[index].read() : baseline_;
                if ((!seen && !has_baseline_) || (now - ref > deadlines_[index]))
                {
                    missed |= std::uint32_t{1U} << index;
                }
                continue;
            }
            const TaskHealth &task = health.value();
            if (task.runs == 0U)
            {
                if (!has_baseline_ || (now - baseline_ > task.deadline))
                {
                    missed |= std::uint32_t{1U} << index;
                }
                continue;
            }
            last_seen_start_[index].publish(task.last_start);
            has_seen_[index].store(true, std::memory_order_release);
            if (now - task.last_start > task.deadline)
            {
                missed |= std::uint32_t{1U} << index;
            }
        }
        return missed;
    }

    TaskMonitor monitor_{};                                      ///< 期限与执行统计的唯一来源
    std::atomic<std::uint32_t> last_missed_{0U};                 ///< 最近一次判定的超期位图
    core::Duration deadlines_[MAX_TASKS]{};                            ///< 登记期限副本(供 Busy 回退判定)
    core::LatestValue<core::TimePoint> last_seen_start_[MAX_TASKS]{};  ///< 最近一次确认的报到时刻
    std::atomic<bool> has_seen_[MAX_TASKS]{};                          ///< 是否成功读到过合法报到
    core::TimePoint baseline_{};                                 ///< 监督起始基线时刻
    bool has_baseline_{false};                                   ///< 是否已设置启动基线
};
}    // namespace unimux::system
