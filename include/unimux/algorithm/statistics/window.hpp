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
 * @file window.hpp
 * @brief 提供固定长度滑窗统计。
 * @date 2026-12-06
 * @details 只统计最近 Capacity 个样本,老样本到期后完全移除。
 *          环形缓冲占 O(Capacity) 内存;均值与方差增量维护,极值查询时遍历。
 */
#pragma once

#include <array>
#include <cmath>
#include <cstddef>
#include <limits>

namespace unimux::algorithm
{
/**
 * @brief 固定长度滑窗统计
 * @tparam Capacity 窗口容量,必须大于 0
 */
template <std::size_t Capacity>
struct WindowStatistics
{
    static_assert(Capacity > 0U, "窗口容量必须大于 0");

    /**
     * @brief 加入一个样本
     * @param sample 样本值
     * @return true 表示已加入;false 表示非有限值,状态不变
     * @note 窗口已满时最老的样本被移出,不参与后续统计。
     */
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
            const float removed = buffer_[write_index_];
            buffer_[write_index_] = sample;
            remove(removed);
            ++count_;
            accumulate(sample);
        }
        write_index_ = (write_index_ + 1U) % Capacity;
        // 反向 Welford 在大脉冲离开或溢出时可能产生不可逆漂移/NaN:定期或在非有限时从 buffer_ 精确重算
        ++ops_since_recompute_;
        if (!std::isfinite(average_) || !std::isfinite(squared_deviation_sum_) ||
            ops_since_recompute_ >= Capacity)
        {
            recompute();
        }
        return std::isfinite(average_) && std::isfinite(squared_deviation_sum_);
    }

    /**
     * @brief 清空窗口
     */
    void reset()
    {
        count_ = 0U;
        write_index_ = 0U;
        ops_since_recompute_ = 0U;
        average_ = 0.0f;
        squared_deviation_sum_ = 0.0f;
    }

    /**
     * @brief 当前窗口内的样本数
     * @return 样本数,不超过 Capacity
     */
    std::size_t count() const
    {
        return count_;
    }

    /**
     * @brief 判断窗口是否已满
     * @return true 表示样本数已达到 Capacity
     */
    bool is_full() const
    {
        return count_ == Capacity;
    }

    /**
     * @brief 读取窗口均值
     * @return 均值,无样本时为 0
     */
    float average() const
    {
        return count_ == 0U ? 0.0f : average_;
    }

    /**
     * @brief 读取窗口方差
     * @return 分母为当前样本数的总体方差,无样本时为 0
     */
    float variance() const
    {
        if (count_ == 0U)
        {
            return 0.0f;
        }
        const float value = squared_deviation_sum_ / static_cast<float>(count_);
        return value > 0.0f ? value : 0.0f;
    }

    /**
     * @brief 读取标准差
     * @return 方差的平方根
     */
    float standard_deviation() const
    {
        return std::sqrt(variance());
    }

    /**
     * @brief 读取窗口内的最小值
     * @return 最小值;无样本时返回 NaN
     */
    float minimum() const
    {
        return count_ == 0U ? NaN : extremum(true);
    }

    /**
     * @brief 读取窗口内的最大值
     * @return 最大值;无样本时返回 NaN
     */
    float maximum() const
    {
        return count_ == 0U ? NaN : extremum(false);
    }

    /**
     * @brief 读取窗口内的峰峰值
     * @return 最大值减最小值;无样本时返回 NaN
     */
    float peak_to_peak() const
    {
        return count_ == 0U ? NaN : maximum() - minimum();
    }

private:
    /**
     * @brief 计算最老样本在环形缓冲中的下标
     * @return 下标;窗口未满时它总是 0
     */
    std::size_t oldest_index() const
    {
        return (write_index_ + Capacity - count_) % Capacity;
    }

    /**
     * @brief 遍历窗口求极值
     * @param want_minimum true 求最小值,false 求最大值
     * @return 极值
     */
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

    /**
     * @brief Welford 加入一段贡献
     * @param sample 新样本
     * @note 调用前 count_ 必须已经加 1。
     */
    void accumulate(float sample)
    {
        const float deviation = sample - average_;
        average_ += deviation / static_cast<float>(count_);
        squared_deviation_sum_ += deviation * (sample - average_);
    }

    /**
     * @brief 反向 Welford 移除一段贡献
     * @param removed 被移除的样本
     * @note 调用后 count_ 减 1。
     */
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

    void recompute()
    {
        ops_since_recompute_ = 0U;
        if (count_ == 0U)
        {
            average_ = 0.0f;
            squared_deviation_sum_ = 0.0f;
            return;
        }
        // 使用 double 累加精确重算,彻底消除单精度反向 Welford 漂移和大脉冲残留误差
        double mean = 0.0;
        double m2 = 0.0;
        for (std::size_t i = 0U; i < count_; ++i)
        {
            const double x = static_cast<double>(buffer_[i]);
            const double delta = x - mean;
            mean += delta / static_cast<double>(i + 1U);
            m2 += delta * (x - mean);
        }
        average_ = static_cast<float>(mean);
        squared_deviation_sum_ = static_cast<float>(m2 > 0.0 ? m2 : 0.0);
    }

    static constexpr float NaN = std::numeric_limits<float>::quiet_NaN();    ///< 无样本时的返回值

    std::array<float, Capacity> buffer_{};    ///< 环形缓冲
    std::size_t ops_since_recompute_{0U};     ///< 距上次精确重算经过的更新步数
    std::size_t count_{0U};                   ///< 当前窗口内的样本数
    std::size_t write_index_{0U};             ///< 下一个写入位置
    float average_{0.0f};                     ///< 窗口均值
    float squared_deviation_sum_{0.0f};       ///< 离差平方和
};
}    // namespace unimux::algorithm
