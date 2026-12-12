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
 * @file fade.hpp
 * @brief 提供指数遗忘统计。
 * @date 2026-12-06
 * @details 历史权重按 exp(-dt/tau) 衰减,给出的是指数加权总体方差,不做 n-1 校正。
 *          时间常数固定为物理时间,随 dt 自适应,所以采样率变化时衰减速度不变。
 */
#pragma once

#include "unimux/core/assert.hpp"

#include <cmath>
#include <cstdint>
#include <limits>

namespace unimux::algorithm
{
/**
 * @brief 指数遗忘的在线均值与方差
 */
struct FadeStatistics
{
    /**
     * @brief 用时间常数构造
     * @param time_constant_s 时间常数,单位秒,必须为正的有限值
     */
    explicit FadeStatistics(float time_constant_s)
        : time_constant_s_{time_constant_s}
    {
        UNIMUX_ASSERT(std::isfinite(time_constant_s) && time_constant_s > 0.0f);
    }

    /**
     * @brief 加入一个样本
     * @param sample 样本值
     * @param dt_s 距上一样本的时间,单位秒
     * @return true 表示已更新;false 表示样本或 dt 非法,状态不变
     * @note dt 非有限或非正时返回 false,时间源的有效性由调用方判断。
     */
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

        // 可变 dt 下保持固定物理时间常数:用 -expm1(-dt/tau) 避免小步长下 1 - exp 舍入为 0
        const float ratio = dt_s / time_constant_s_;
        const float alpha = -std::expm1(-ratio);
        const float retained_weight = std::exp(-ratio);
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

    /**
     * @brief 回到无样本状态
     */
    void reset()
    {
        sample_count_ = 0U;
        average_ = 0.0f;
        variance_ = 0.0f;
    }

    /**
     * @brief 累计样本数
     * @return 样本数,触顶后保持不变
     */
    std::uint32_t sample_count() const
    {
        return sample_count_;
    }

    /**
     * @brief 读取时间常数
     * @return 时间常数,单位秒
     */
    float time_constant_s() const
    {
        return time_constant_s_;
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
     * @brief 读取当前方差
     * @return 指数加权总体方差,不做校正;无样本时为 0
     */
    float variance() const
    {
        return variance_;
    }

    /**
     * @brief 读取标准差
     * @return 方差的平方根
     */
    float standard_deviation() const
    {
        return std::sqrt(variance_);
    }

private:
    static constexpr std::uint32_t MAX_SAMPLE_COUNT =    ///< 计数的饱和上限
        std::numeric_limits<std::uint32_t>::max();

    std::uint32_t sample_count_{0U};    ///< 已加入的样本数
    float average_{0.0f};               ///< 指数加权均值
    float variance_{0.0f};              ///< 指数加权总体方差
    float time_constant_s_;             ///< 遗忘时间常数,单位秒
};
}    // namespace unimux::algorithm
