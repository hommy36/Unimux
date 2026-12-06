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
 * @brief unimux 库文件:include/unimux/algorithm/statistics/window.hpp
================================================================================
 */
#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <limits>

// 固定长度滑动窗口统计:最近 Capacity 个样本,老样本到期后完全移除。
// 环形缓冲 O(Capacity) 内存;均值/方差增量维护,min/max 查询时遍历。
namespace unimux::algorithm
{
template <std::size_t Capacity>
struct WindowStatistics
{
    static_assert(Capacity > 0U, "窗口容量必须大于 0");

    // 加入一个样本。非有限值拒绝,返回 false 且不改状态。
    bool update(float sample)
    {
        if (!std::isfinite(sample))
        {
            return false;
        }

        if (count_ < Capacity)
        {
            ++count_;
            buffer_[write_index_] = sample;
            accumulate(sample);
        }
        else
        {
            // 写位置在窗口满时就是最老样本的位置
            remove(buffer_[write_index_]);
            buffer_[write_index_] = sample;
            ++count_;
            accumulate(sample);
        }
        write_index_ = (write_index_ + 1U) % Capacity;
        return true;
    }

    void reset()
    {
        count_ = 0U;
        write_index_ = 0U;
        average_ = 0.0f;
        squared_deviation_sum_ = 0.0f;
    }

    std::size_t count() const
    {
        return count_;
    }

    bool is_full() const
    {
        return count_ == Capacity;
    }

    float average() const
    {
        return count_ == 0U ? 0.0f : average_;
    }

    // 窗口内总体方差,分母为当前样本数。
    float variance() const
    {
        if (count_ == 0U)
        {
            return 0.0f;
        }
        const float value = squared_deviation_sum_ / static_cast<float>(count_);
        return value > 0.0f ? value : 0.0f;
    }

    float standard_deviation() const
    {
        return std::sqrt(variance());
    }

    // 最小/最大值。无样本时返回 NaN。
    float minimum() const
    {
        return count_ == 0U ? NaN : extremum(true);
    }

    float maximum() const
    {
        return count_ == 0U ? NaN : extremum(false);
    }

    float peak_to_peak() const
    {
        return count_ == 0U ? NaN : maximum() - minimum();
    }

private:
    // 最老样本的下标。窗口未满时它总是 0。
    std::size_t oldest_index() const
    {
        return (write_index_ + Capacity - count_) % Capacity;
    }

    float extremum(bool want_minimum) const
    {
        const std::size_t oldest = oldest_index();
        float value = buffer_[oldest];
        for (std::size_t i = 1U; i < count_; ++i)
        {
            const float candidate = buffer_[(oldest + i) % Capacity];
            if (want_minimum ? candidate < value : candidate > value)
            {
                value = candidate;
            }
        }
        return value;
    }

    // 标准 Welford 加入,调用前 count_ 必须已经加 1
    void accumulate(float sample)
    {
        const float deviation = sample - average_;
        average_ += deviation / static_cast<float>(count_);
        squared_deviation_sum_ += deviation * (sample - average_);
    }

    // 反向 Welford 移除,调用后 count_ 减 1
    void remove(float removed)
    {
        if (count_ == 1U)
        {
            average_ = 0.0f;
            squared_deviation_sum_ = 0.0f;
            --count_;
            return;
        }
        const float n = static_cast<float>(count_);
        const float next_average = (n * average_ - removed) / (n - 1.0f);
        squared_deviation_sum_ -= (removed - average_) * (removed - next_average);
        average_ = next_average;
        --count_;
        // 浮点舍入可能让理论上非负的离差平方和变成极小负值
        if (squared_deviation_sum_ < 0.0f)
        {
            squared_deviation_sum_ = 0.0f;
        }
    }

    static constexpr float NaN = std::numeric_limits<float>::quiet_NaN();

    std::array<float, Capacity> buffer_{};
    std::size_t count_{0U};
    std::size_t write_index_{0U};
    float average_{0.0f};
    float squared_deviation_sum_{0.0f};
};
}    // namespace unimux::algorithm
