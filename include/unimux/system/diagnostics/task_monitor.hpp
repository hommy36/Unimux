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
 * @brief unimux 库文件:include/unimux/system/diagnostics/task_monitor.hpp
================================================================================
 */
#pragma once
#include "unimux/core/result.hpp"
#include "unimux/core/status.hpp"
#include "unimux/core/time.hpp"
#include <cstddef>
#include <cstdint>

namespace unimux::system
{
// 单个任务最近的执行情况。时间由调用方提供,统一是 core::TimePoint(微秒)。
struct TaskHealth
{
    const char *name{nullptr};
    core::Duration period{};
    core::TimePoint start{};
    core::TimePoint last_start{};
    core::Duration last_interval{};
    core::Duration max_interval{};
    core::Duration last_duration{};
    core::Duration max_duration{};
    std::uint32_t runs{0U};
    std::uint32_t overruns{0U};
};

// 固定容量执行统计,不做动态分配。
// 约定:begin/end 由被统计的任务自己调用,时间戳来自同一个单调时钟。
class TaskMonitor
{
public:
    static constexpr std::size_t MAX_TASKS = 8U;

    // 超过周期的 1.5 倍记一次超时,过滤单个 tick 的抖动。
    static constexpr std::int64_t OVERRUN_RATIO_NUM = 3;
    static constexpr std::int64_t OVERRUN_RATIO_DEN = 2;

    // 返回任务下标,表已满返回 Overflow。
    [[nodiscard]] core::Result<std::size_t> add(const char *name, core::Duration period) noexcept
    {
        if (count_ >= MAX_TASKS)
        {
            return {core::StatusCode::Overflow, core::Source::System};
        }
        TaskHealth &task = tasks_[count_];
        task = TaskHealth{};
        task.name = name;
        task.period = period;
        return count_++;
    }

    // 在任务循环开头调用。
    void begin(std::size_t index, core::TimePoint now) noexcept
    {
        if (index >= count_)
        {
            return;
        }
        TaskHealth &task = tasks_[index];
        if (task.runs > 0U)
        {
            const core::Duration interval = now - task.last_start;
            task.last_interval = interval;
            if (interval > task.max_interval)
            {
                task.max_interval = interval;
            }
            if (task.period > core::Duration::zero() &&
                interval * OVERRUN_RATIO_DEN > task.period * OVERRUN_RATIO_NUM)
            {
                ++task.overruns;
            }
        }
        task.last_start = now;
        task.start = now;
        ++task.runs;
    }

    // 在任务循环结尾调用,统计本次执行耗时。
    void end(std::size_t index, core::TimePoint now) noexcept
    {
        if (index >= count_)
        {
            return;
        }
        TaskHealth &task = tasks_[index];
        const core::Duration duration = now - task.start;
        task.last_duration = duration;
        if (duration > task.max_duration)
        {
            task.max_duration = duration;
        }
    }

    [[nodiscard]] const TaskHealth *health(std::size_t index) const noexcept
    {
        return index < count_ ? &tasks_[index] : nullptr;
    }

    [[nodiscard]] std::size_t count() const noexcept
    {
        return count_;
    }

    void reset() noexcept
    {
        for (std::size_t index = 0U; index < MAX_TASKS; ++index)
        {
            tasks_[index] = TaskHealth{};
        }
        count_ = 0U;
    }

private:
    TaskHealth tasks_[MAX_TASKS]{};
    std::size_t count_{0U};
};
}    // namespace unimux::system
