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
 * @brief unimux 库文件:include/unimux/algorithm/statistics/fade.hpp
================================================================================
 */
#pragma once

#include "unimux/core/assert.hpp"

#include <cmath>
#include <cstdint>
#include <limits>

// 指数遗忘在线均值/方差:历史权重按 exp(-dt/tau) 衰减。
// 给出的是指数加权总体方差,不做 n-1 校正。时间常数固定为物理时间,随 dt 自适应。
namespace unimux::algorithm
{
struct FadeStatistics
{
    // 时间常数单位秒,必须为正的有限值。
    explicit FadeStatistics(float time_constant_s)
        : time_constant_s_{time_constant_s}
    {
        UNIMUX_ASSERT(std::isfinite(time_constant_s) && time_constant_s > 0.0f);
    }

    // 加入一个样本,dt_s 为距上一样本的时间。
    // 非有限样本拒绝,返回 false 且不改状态。
    // dt_s 非法(非有限或非正)同样返回 false 且不改状态;时间源有效性由调用方判断。
    bool update(float sample, float dt_s)
    {
        if (!(std::isfinite(dt_s) && dt_s > 0.0f))
        {
            return false;
        }
        if (!std::isfinite(sample))
        {
            return false;
        }

        // 首个样本直接作为初始均值,避免启动阶段被默认零值污染
        if (sample_count_ == 0U)
        {
            average_ = sample;
            variance_ = 0.0f;
            sample_count_ = 1U;
            return true;
        }

        // 可变 dt 下保持固定物理时间常数:1-alpha = exp(-dt/tau)
        const float retained_weight = std::exp(-dt_s / time_constant_s_);
        const float alpha = 1.0f - retained_weight;
        const float deviation = sample - average_;
        const float next_average = average_ + alpha * deviation;
        // 指数加权中心二阶矩的稳定递推式
        const float next_variance =
            retained_weight * (variance_ + alpha * deviation * deviation);

        if (!std::isfinite(retained_weight) || !std::isfinite(next_average) ||
            !std::isfinite(next_variance))
        {
            return false;
        }

        average_ = next_average;
        variance_ = next_variance > 0.0f ? next_variance : 0.0f;
        // 计数饱和而非回绕:触顶后仍判定为"样本充足"
        if (sample_count_ < MAX_SAMPLE_COUNT)
        {
            ++sample_count_;
        }
        return true;
    }

    void reset()
    {
        sample_count_ = 0U;
        average_ = 0.0f;
        variance_ = 0.0f;
    }

    std::uint32_t sample_count() const
    {
        return sample_count_;
    }

    float time_constant_s() const
    {
        return time_constant_s_;
    }

    float average() const
    {
        return average_;
    }

    // 指数加权总体方差,不校正。无样本时返回 0。
    float variance() const
    {
        return variance_;
    }

    float standard_deviation() const
    {
        return std::sqrt(variance_);
    }

private:
    static constexpr std::uint32_t MAX_SAMPLE_COUNT =
        std::numeric_limits<std::uint32_t>::max();

    std::uint32_t sample_count_{0U};
    float average_{0.0f};
    float variance_{0.0f};
    float time_constant_s_;
};
}    // namespace unimux::algorithm
