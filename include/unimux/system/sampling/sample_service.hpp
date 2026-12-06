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
 * @brief unimux 库文件:include/unimux/system/sampling/sample_service.hpp
================================================================================
 */
#pragma once

#include "unimux/core/callback.hpp"
#include "unimux/core/result.hpp"
#include "unimux/core/status.hpp"
#include "unimux/core/time.hpp"

#include <cstddef>
#include <cstdint>

// 采样调度:按各自周期触发不同设备的采样,并记录在线情况。
//
// 不认识任何设备类型:每个通道只登记"什么时候读"和"怎么读",
// 读到的数据放队列还是快照由回调决定。可复用的数据通道在 Communication。
//
// 约定:
//   - step 只在同一个任务里调用,调用间隔不大于最小采样周期
//   - 周期按绝对节拍推进,错过就跳过,不补发、不累积漂移
//   - 回调返回 false 表示这一拍没有有效样本(例如设备没出新帧),不单独计错误
//   - 健康查询默认与 step 同任务;跨任务读取时由项目用 Snapshot 发布
//   - 全部静态分配,不建任务
namespace unimux::system
{
struct SampleChannelConfig
{
    const char *name{nullptr};
    core::Duration period{};     // 采样周期,必须大于 0
    core::Duration timeout{};    // 多久没有有效样本判为离线,必须大于 0
};

struct SampleHealth
{
    const char *name{nullptr};
    core::TimePoint last_sample{};    // 最后一次拿到有效样本的时刻
    std::uint32_t samples{0U};        // 累计有效样本数
    bool has_data{false};
};

class SampleService
{
public:
    // 返回 true 表示这一拍拿到了有效样本并已发布。
    using SampleFunction = core::Callback<bool(core::TimePoint)>;

    static constexpr std::size_t MAX_CHANNELS = 8U;

    // 返回通道下标。空回调、空名字或周期/超时非正返回 InvalidArgument,表已满返回 Overflow。
    [[nodiscard]] core::Result<std::size_t> add(const SampleChannelConfig &config,
                                                SampleFunction function) noexcept
    {
        using core::Source;
        using core::StatusCode;

        if (!function.is_valid() || config.name == nullptr ||
            config.period.count() <= 0 || config.timeout.count() <= 0)
        {
            return {StatusCode::InvalidArgument, Source::System};
        }
        if (count_ >= MAX_CHANNELS)
        {
            return {StatusCode::Overflow, Source::System};
        }

        Slot &slot = slots_[count_];
        slot = Slot{};
        slot.config = config;
        slot.function = function;
        slot.health.name = config.name;
        return count_++;
    }

    // 登记完成后调用。之后的第一拍就会采样。
    void start(core::TimePoint now) noexcept
    {
        for (std::size_t index = 0U; index < count_; ++index)
        {
            // 回退一个周期,使第一拍立即到期
            slots_[index].last_call = now - slots_[index].config.period;
        }
        is_started_ = true;
    }

    // 采集任务每拍调用;start 之前不动作。
    void step(core::TimePoint now) noexcept
    {
        if (!is_started_)
        {
            return;
        }

        for (std::size_t index = 0U; index < count_; ++index)
        {
            Slot &slot = slots_[index];
            const core::Duration elapsed = now - slot.last_call;
            if (elapsed < slot.config.period)
            {
                continue;
            }

            // 跳到最近的节拍边界:错过多次也不补发
            slot.last_call += (elapsed / slot.config.period) * slot.config.period;
            if (slot.function(now))
            {
                slot.health.last_sample = now;
                slot.health.has_data = true;
                ++slot.health.samples;
            }
        }
    }

    [[nodiscard]] bool is_online(std::size_t index, core::TimePoint now) const noexcept
    {
        if (index >= count_)
        {
            return false;
        }
        const Slot &slot = slots_[index];
        return slot.health.has_data &&
               !core::is_stale(slot.health.last_sample, now, slot.config.timeout);
    }

    // 至少登记了一个通道且全部在线。
    [[nodiscard]] bool all_online(core::TimePoint now) const noexcept
    {
        if (count_ == 0U)
        {
            return false;
        }
        for (std::size_t index = 0U; index < count_; ++index)
        {
            if (!is_online(index, now))
            {
                return false;
            }
        }
        return true;
    }

    [[nodiscard]] const SampleHealth *health(std::size_t index) const noexcept
    {
        return index < count_ ? &slots_[index].health : nullptr;
    }

    [[nodiscard]] std::size_t count() const noexcept
    {
        return count_;
    }

    void reset() noexcept
    {
        for (std::size_t index = 0U; index < MAX_CHANNELS; ++index)
        {
            slots_[index] = Slot{};
        }
        count_ = 0U;
        is_started_ = false;
    }

private:
    struct Slot
    {
        SampleChannelConfig config{};
        SampleFunction function{};
        SampleHealth health{};
        core::TimePoint last_call{};
    };

    Slot slots_[MAX_CHANNELS]{};
    std::size_t count_{0U};
    bool is_started_{false};
};
}    // namespace unimux::system
