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
 * @brief unimux 库文件:include/unimux/algorithm/statistics/full.hpp
================================================================================
 */
#pragma once

#include <cmath>
#include <cstdint>
#include <limits>

// Welford 在线均值/方差:全历史等权,样本方差带 n-1 校正。
// O(1) 内存,不保存历史样本,适合高频传感器流的持续统计。
namespace unimux::algorithm
{
struct FullStatistics
{
    // 加入一个样本。非有限值或计数到顶时拒绝,返回 false 且不改状态。
    bool update(float sample)
    {
        if (!std::isfinite(sample) || sample_count_ == MAX_SAMPLE_COUNT)
        {
            return false;
        }

        const std::uint32_t next_count = sample_count_ + 1U;
        const float next_count_float = static_cast<float>(next_count);
        const float deviation = sample - average_;
        const float next_average = average_ + deviation / next_count_float;
        // 用新均值算校正后的偏差,避免"平方和减均值平方"的灾难性抵消
        const float next_squared_deviation =
            squared_deviation_sum_ + deviation * (sample - next_average);
        const float next_minimum =
            sample_count_ == 0U ? sample : (sample < minimum_ ? sample : minimum_);
        const float next_maximum =
            sample_count_ == 0U ? sample : (sample > maximum_ ? sample : maximum_);

        // 中间量异常时保留上一次有效状态
        if (!std::isfinite(next_average) || !std::isfinite(next_squared_deviation))
        {
            return false;
        }

        sample_count_ = next_count;
        average_ = next_average;
        squared_deviation_sum_ = next_squared_deviation;
        minimum_ = next_minimum;
        maximum_ = next_maximum;
        return true;
    }

    void reset()
    {
        sample_count_ = 0U;
        average_ = 0.0f;
        squared_deviation_sum_ = 0.0f;
        minimum_ = 0.0f;
        maximum_ = 0.0f;
    }

    std::uint32_t sample_count() const
    {
        return sample_count_;
    }

    float average() const
    {
        return average_;
    }

    // 最小/最大值。无样本时返回 NaN:0 可能是合法样本值,不能当作"无样本"。
    float minimum() const
    {
        return sample_count_ == 0U ? std::numeric_limits<float>::quiet_NaN() : minimum_;
    }

    float maximum() const
    {
        return sample_count_ == 0U ? std::numeric_limits<float>::quiet_NaN() : maximum_;
    }

    // 峰峰值 max - min。无样本时返回 NaN。
    float peak_to_peak() const
    {
        return sample_count_ == 0U ? std::numeric_limits<float>::quiet_NaN()
                                   : maximum_ - minimum_;
    }

    // 样本方差,分母 n-1。不足两个样本时无定义,返回 0。
    float variance() const
    {
        if (sample_count_ < 2U)
        {
            return 0.0f;
        }
        return nonnegative(squared_deviation_sum_ /
                           static_cast<float>(sample_count_ - 1U));
    }

    // 总体方差,分母 n。无样本时返回 0。
    float population_variance() const
    {
        if (sample_count_ == 0U)
        {
            return 0.0f;
        }
        return nonnegative(squared_deviation_sum_ /
                           static_cast<float>(sample_count_));
    }

    float standard_deviation() const
    {
        return std::sqrt(variance());
    }

    // 平均值标准误差 std/sqrt(n)。不足两个样本时返回 0。
    float average_standard_error() const
    {
        if (sample_count_ < 2U)
        {
            return 0.0f;
        }
        return standard_deviation() / std::sqrt(static_cast<float>(sample_count_));
    }

private:
    // 浮点舍入可能把理论上为零的方差算成极小负值
    static float nonnegative(float value)
    {
        return value > 0.0f ? value : 0.0f;
    }

    // 计数触顶后拒绝:n 回绕会让方差分母错乱、均值步长失真
    static constexpr std::uint32_t MAX_SAMPLE_COUNT =
        std::numeric_limits<std::uint32_t>::max();

    std::uint32_t sample_count_{0U};
    float average_{0.0f};
    float squared_deviation_sum_{0.0f};
    float minimum_{0.0f};
    float maximum_{0.0f};
};
}    // namespace unimux::algorithm
