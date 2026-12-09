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
 * @file task_monitor.hpp
 * @brief 固定容量的任务执行统计,不做动态分配。
 * @date 2026-12-06
 * @details 约定:begin 与 end 由被统计的任务自己调用,时间戳来自同一个单调时钟;
 *          同一个下标只有一个写者,读侧可以在别的任务里随时取快照。
 * @details 写者独占 staging_ 中的一个下标,公开副本由 core::LatestValue 发布。
 *          载荷按字节使用 lock-free 原子对象,避免普通对象的并发读写数据竞争。
 *          区别只在读侧:最多重试 MAX_READ_ATTEMPTS 次,仍不一致就返回 Busy,
 *          不阻塞也不自旋。
 */
#pragma once
#include "unimux/core/latest_value.hpp"
#include "unimux/core/result.hpp"
#include "unimux/core/status.hpp"
#include "unimux/core/time.hpp"
#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace unimux::system
{
/**
 * @brief 单个任务最近的执行情况
 * @note 时间由调用方提供,统一是 core::TimePoint,单位微秒。
 */
struct TaskHealth
{
    const char *name{nullptr};              ///< 任务名,生命周期需覆盖统计期
    core::Duration period{};                ///< 任务期望周期,用于执行间隔统计
    core::Duration deadline{};              ///< 看门狗期限,用于超期判断
    core::TimePoint start{};                ///< 本轮开始时刻
    core::TimePoint last_start{};           ///< 上一轮开始时刻
    core::Duration last_interval{};         ///< 上一轮与上一轮的间隔
    core::Duration max_interval{};          ///< 历史最大间隔
    core::Duration last_duration{};         ///< 上一轮执行耗时
    core::Duration max_duration{};          ///< 历史最大执行耗时
    std::uint32_t runs{0U};                 ///< 累计执行轮数
    std::uint32_t overruns{0U};             ///< 累计超时次数
};

/**
 * @brief 固定容量的任务执行统计
 * @note 写者独占 staging_ 中的一个下标,读者通过 published_ 取一致快照。
 */
class TaskMonitor
{
    static_assert(std::is_trivially_copyable_v<TaskHealth>,
                  "TaskHealth 必须可平凡复制:原子快照需要按对象表示复制");

public:
    static constexpr std::size_t MAX_TASKS = 8U;    ///< 可登记的任务数上限

    /// 超时判定的分子:超过周期的 1.5 倍才记一次,过滤单个 tick 的抖动
    static constexpr std::int64_t OVERRUN_RATIO_NUM = 3;
    /// 超时判定的分母,与 OVERRUN_RATIO_NUM 构成 1.5 倍
    static constexpr std::int64_t OVERRUN_RATIO_DEN = 2;

    /// 读侧最多尝试几次拿稳定快照,超过就返回 Busy
    static constexpr int MAX_READ_ATTEMPTS = 3;

    /**
     * @brief 登记一个任务
     * @param name 任务名
     * @param period 期望周期,用于执行间隔统计
     * @return 任务下标;表已满返回 Overflow
     */
    [[nodiscard]] core::Result<std::size_t> add(const char *name, core::Duration period) noexcept
    {
        return add(name, period, period);
    }

    /**
     * @brief 登记任务周期与看门狗期限
     * @param name 任务名
     * @param period 期望周期,用于执行间隔统计
     * @param deadline 多久没有报到判为超期
     * @return 任务下标;表已满返回 Overflow
     */
    [[nodiscard]] core::Result<std::size_t> add(const char *name, core::Duration period,
                                                core::Duration deadline) noexcept
    {
        if (count_ >= MAX_TASKS)
        {
            return {core::StatusCode::Overflow, core::Source::System};
        }
        TaskHealth task{};
        task.name = name;
        task.period = period;
        task.deadline = deadline;
        staging_[count_] = task;
        publish(count_, task);
        return count_++;
    }

    /**
     * @brief 标记本轮开始,在任务循环开头调用
     * @param index 任务下标
     * @param now 当前时刻
     * @note 同时结算上一轮的间隔,并按 1.5 倍周期判定是否计入超时。
     */
    void begin(std::size_t index, core::TimePoint now) noexcept
    {
        if (index >= count_)
        {
            return;
        }
        TaskHealth &task = staging_[index];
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
        publish(index, task);
    }

    /**
     * @brief 标记本轮结束,在任务循环结尾调用
     * @param index 任务下标
     * @param now 当前时刻
     * @note 统计本次执行耗时。
     */
    void end(std::size_t index, core::TimePoint now) noexcept
    {
        if (index >= count_)
        {
            return;
        }
        TaskHealth &task = staging_[index];
        const core::Duration duration = now - task.start;
        task.last_duration = duration;
        if (duration > task.max_duration)
        {
            task.max_duration = duration;
        }
        publish(index, task);
    }

    /**
     * @brief 取一份一致快照
     * @param index 任务下标
     * @return 按值返回的执行情况;下标越界返回 OutOfRange,
     *         写者正在发布且三次都没拿到稳定帧时返回 Busy
     * @note 按值返回,读者手里的副本不会再被写者改掉。
     */
    [[nodiscard]] core::Result<TaskHealth> health(std::size_t index) const noexcept
    {
        if (index >= count_)
        {
            return {core::StatusCode::OutOfRange, core::Source::System};
        }
        core::LatestValue<TaskHealth>::Reading snapshot{};
        if (published_[index].try_read_with_version(snapshot, MAX_READ_ATTEMPTS))
        {
            return snapshot.value;
        }
        return {core::StatusCode::Busy, core::Source::System};
    }

    /**
     * @brief 已登记的任务数
     * @return 任务数
     */
    [[nodiscard]] std::size_t count() const noexcept
    {
        return count_;
    }

    /**
     * @brief 清空全部登记
     * @note 只在注册阶段调用,与 begin、end、health 并发时没有保护。
     */
    void reset() noexcept
    {
        for (std::size_t index = 0U; index < MAX_TASKS; ++index)
        {
            staging_[index] = TaskHealth{};
            publish(index, TaskHealth{});
        }
        count_ = 0U;
    }

private:
    /**
     * @brief 整份发布一帧
     * @param index 任务下标
     * @param value 要发布的内容
     * @note 载荷按字节使用 lock-free 原子对象发布。
     */
    void publish(std::size_t index, const TaskHealth &value) noexcept
    {
        published_[index].publish(value);
    }

    TaskHealth staging_[MAX_TASKS]{};       ///< 写者独占,只有被统计的那个任务改
    core::LatestValue<TaskHealth> published_[MAX_TASKS]{};    ///< 读者可见的原子快照
    std::size_t count_{0U};                          ///< 已登记任务数
};
}    // namespace unimux::system
