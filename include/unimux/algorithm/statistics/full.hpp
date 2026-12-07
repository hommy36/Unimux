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
 * @file full.hpp
 * @brief 提供 Welford 方法的全历历史统计。
 * @date 2026-12-06
 * @details 全历史等权,样本方差带 n-1 校正。O(1) 内存,不保存历史样本,
 *          适合高频传感器流的持续统计。
 */
#pragma once

#include <cmath>
#include <cstdint>
#include <limits>

namespace unimux::algorithm
{
/**
 * @brief 全历历史统计
 */
struct FullStatistics
{
    /**
     * @brief 加入一个样本
     * @param sample 样本值
     * @return true 表示已更新;false 表示非有限值或计数已到顶,状态不变
     */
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

    /**
     * @brief 回到无样本状态
     */
    void reset()
    {
        sample_count_ = 0U;
        average_ = 0.0f;
        squared_deviation_sum_ = 0.0f;
        minimum_ = 0.0f;
        maximum_ = 0.0f;
    }

    /**
     * @brief 累计样本数
     * @return 样本数
     */
    std::uint32_t sample_count() const
    {
        return sample_count_;
    }

    /**
     * @brief 读取当前均值
     * @return 均值,无样本时为 0
     */
    float average() const
    {
        return average_;
    }

    /**
     * @brief 读取最小值
     * @return 最小值;无样本时返回 NaN,因为 0 可能是合法样本值
     */
    float minimum() const
    {
        return sample_count_ == 0U ? std::numeric_limits<float>::quiet_NaN() : minimum_;
    }

    /**
     * @brief 读取最大值
     * @return 最大值;无样本时返回 NaN
     */
    float maximum() const
    {
        return sample_count_ == 0U ? std::numeric_limits<float>::quiet_NaN() : maximum_;
    }

    /**
     * @brief 读取峰峰值
     * @return 最大值减最小值;无样本时返回 NaN
     */
    float peak_to_peak() const
    {
        return sample_count_ == 0U ? std::numeric_limits<float>::quiet_NaN()
                                   : maximum_ - minimum_;
    }

    /**
     * @brief 读取样本方差
     * @return 分母为 n-1 的方差;不足两个样本时返回 0
     */
    float variance() const
    {
        if (sample_count_ < 2U)
        {
            return 0.0f;
        }
        return nonnegative(squared_deviation_sum_ /
                           static_cast<float>(sample_count_ - 1U));
    }

    /**
     * @brief 读取总体方差
     * @return 分母为 n 的方差;无样本时返回 0
     */
    float population_variance() const
    {
        if (sample_count_ == 0U)
        {
            return 0.0f;
        }
        return nonnegative(squared_deviation_sum_ /
                           static_cast<float>(sample_count_));
    }

    /**
     * @brief 读取标准差
     * @return 样本方差的平方根
     */
    float standard_deviation() const
    {
        return std::sqrt(variance());
    }

    /**
     * @brief 读取平均值标准误差
     * @return 标准差除以样本数的平方根;不足两个样本时返回 0
     */
    float average_standard_error() const
    {
        if (sample_count_ < 2U)
        {
            return 0.0f;
        }
        return standard_deviation() / std::sqrt(static_cast<float>(sample_count_));
    }

private:
    /**
     * @brief 把可能为负的极小值抬到 0
     * @param value 原值
     * @return 非负值
     * @note 浮点舍入可能把理论上为零的方差算成极小负值。
     */
    static float nonnegative(float value)
    {
        return value > 0.0f ? value : 0.0f;
    }

    /// 计数的饱和上限;触顶后拒绝新样本,避免回绕让方差分母错乱
    static constexpr std::uint32_t MAX_SAMPLE_COUNT =
        std::numeric_limits<std::uint32_t>::max();

    std::uint32_t sample_count_{0U};       ///< 已加入的样本数
    float average_{0.0f};                  ///< 全历史均值
    float squared_deviation_sum_{0.0f};    ///< 离差平方和
    float minimum_{0.0f};                  ///< 历史最小值
    float maximum_{0.0f};                  ///< 历史最大值
};
}    // namespace unimux::algorithm
