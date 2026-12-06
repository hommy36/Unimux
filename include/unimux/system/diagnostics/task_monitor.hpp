#pragma once
#include "unimux/core/result.hpp"
#include "unimux/core/status.hpp"
#include <cstddef>
#include <cstdint>

namespace unimux::system
{
// 单个任务最近的执行情况。时间由调用方提供,单位微秒。
struct TaskHealth
{
    const char *name{nullptr};
    std::uint32_t period_us{0U};
    std::uint32_t start_us{0U};
    std::uint32_t last_start_us{0U};
    std::uint32_t last_interval_us{0U};
    std::uint32_t max_interval_us{0U};
    std::uint32_t last_duration_us{0U};
    std::uint32_t max_duration_us{0U};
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
    static constexpr std::uint32_t OVERRUN_RATIO_NUM = 3U;
    static constexpr std::uint32_t OVERRUN_RATIO_DEN = 2U;

    // 返回任务下标,表已满返回 Overflow。
    [[nodiscard]] core::Result<std::size_t> add(const char *name, std::uint32_t period_us) noexcept
    {
        if (count_ >= MAX_TASKS)
        {
            return {core::StatusCode::Overflow, core::Source::System};
        }
        TaskHealth &task = tasks_[count_];
        task = TaskHealth{};
        task.name = name;
        task.period_us = period_us;
        return count_++;
    }

    // 在任务循环开头调用。
    void begin(std::size_t index, std::uint32_t now_us) noexcept
    {
        if (index >= count_)
        {
            return;
        }
        TaskHealth &task = tasks_[index];
        if (task.runs > 0U)
        {
            const std::uint32_t interval = now_us - task.last_start_us;
            task.last_interval_us = interval;
            if (interval > task.max_interval_us)
            {
                task.max_interval_us = interval;
            }
            if (task.period_us > 0U &&
                static_cast<std::uint64_t>(interval) * OVERRUN_RATIO_DEN >
                    static_cast<std::uint64_t>(task.period_us) * OVERRUN_RATIO_NUM)
            {
                ++task.overruns;
            }
        }
        task.last_start_us = now_us;
        task.start_us = now_us;
        ++task.runs;
    }

    // 在任务循环结尾调用,统计本次执行耗时。
    void end(std::size_t index, std::uint32_t now_us) noexcept
    {
        if (index >= count_)
        {
            return;
        }
        TaskHealth &task = tasks_[index];
        const std::uint32_t duration = now_us - task.start_us;
        task.last_duration_us = duration;
        if (duration > task.max_duration_us)
        {
            task.max_duration_us = duration;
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
