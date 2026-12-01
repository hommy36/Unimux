#include "Statistics.h"

#include <cmath>
#include <limits>

namespace
{
// 浮点舍入可能产生极小负值,方差理论值不能小于零
float Clamp_Variance(float variance)
{
    return variance > 0.0f ? variance : 0.0f;
}
}

//========================== FullStatistics ============================

void FullStatistics::reset()
{
    sample_count_ = 0U;
    average_ = 0.0f;
    squared_deviation_sum_ = 0.0f;
}

// Welford 递推:average(n) = average(n-1) + deviation / n
// 任何一条返回 false 的路径都不改动已有统计结果
bool FullStatistics::update(float sample)
{
    // 计数触顶后必须拒绝:n 回绕会让方差分母错乱、平均值步长失真
    if (!std::isfinite(sample) ||
        sample_count_ == std::numeric_limits<uint32_t>::max())
    {
        return false;
    }

    const uint32_t next_sample_count = sample_count_ + 1U;
    const float next_sample_count_float = static_cast<float>(next_sample_count);
    const float deviation = sample - average_;
    const float next_average = average_ + deviation / next_sample_count_float;

    // 离差平方和,方差由此除以 n-1 或 n 得到
    const float deviation_after_average = sample - next_average;
    const float next_squared_deviation_sum =
        squared_deviation_sum_ + deviation * deviation_after_average;

    // 中间量异常时保留上一次有效状态
    if (!std::isfinite(next_average) ||
        !std::isfinite(next_squared_deviation_sum))
    {
        return false;
    }

    sample_count_ = next_sample_count;
    average_ = next_average;
    squared_deviation_sum_ = next_squared_deviation_sum;
    return true;
}

uint32_t FullStatistics::get_sample_count() const
{
    return sample_count_;
}

float FullStatistics::get_average() const
{
    return average_;
}

float FullStatistics::get_sample_variance() const
{
    if (sample_count_ < 2U)
        return 0.0f;    // 少于两个样本时样本方差无定义

    return Clamp_Variance(
        squared_deviation_sum_ / static_cast<float>(sample_count_ - 1U));
}

float FullStatistics::get_population_variance() const
{
    if (sample_count_ == 0U)
        return 0.0f;

    return Clamp_Variance(
        squared_deviation_sum_ / static_cast<float>(sample_count_));
}

float FullStatistics::get_standard_deviation() const
{
    return std::sqrt(get_sample_variance());
}

float FullStatistics::get_average_standard_error() const
{
    if (sample_count_ < 2U)
        return 0.0f;

    return get_standard_deviation() /
           std::sqrt(static_cast<float>(sample_count_));
}

//========================== FadeStatistics ============================

bool FadeStatistics::init(float time_constant_s)
{
    if (!std::isfinite(time_constant_s) || time_constant_s <= 0.0f)
        return false;

    time_constant_s_ = time_constant_s;
    configured_ = true;
    reset();
    return true;
}

void FadeStatistics::reset()
{
    average_ = 0.0f;
    variance_ = 0.0f;
    sample_count_ = 0U;
    has_value_ = false;
}

// 可变 dt 下保持固定物理时间常数:1-alpha = exp(-dt/tau)
// 任何一条返回 false 的路径都不改动已有统计结果
bool FadeStatistics::update(float sample, float dt_s)
{
    if (!configured_ || !std::isfinite(sample) ||
        !std::isfinite(dt_s) || dt_s <= 0.0f)
    {
        return false;
    }

    // 首个有效样本直接作为初始均值,避免启动阶段被默认零值污染
    if (!has_value_)
    {
        average_ = sample;
        variance_ = 0.0f;
        sample_count_ = 1U;
        has_value_ = true;
        return true;
    }

    const float retained_weight = std::exp(-dt_s / time_constant_s_);
    const float alpha = 1.0f - retained_weight;
    const float deviation = sample - average_;
    const float next_average = average_ + alpha * deviation;

    // 指数加权中心二阶矩的稳定递推式
    float next_variance = retained_weight *
        (variance_ + alpha * deviation * deviation);

    // 极端样本可能让中间量溢出,此时保留上一次有效状态
    if (!std::isfinite(retained_weight) ||
        !std::isfinite(next_average) ||
        !std::isfinite(next_variance))
    {
        return false;
    }

    average_ = next_average;
    variance_ = Clamp_Variance(next_variance);
    // 计数饱和而非回绕:触顶后门控仍须判定为"样本充足"
    if (sample_count_ < std::numeric_limits<uint32_t>::max())
        sample_count_++;

    return true;
}

bool FadeStatistics::is_configured() const
{
    return configured_;
}

bool FadeStatistics::has_value() const
{
    return has_value_;
}

uint32_t FadeStatistics::get_sample_count() const
{
    return sample_count_;
}

float FadeStatistics::get_time_constant_s() const
{
    return time_constant_s_;
}

float FadeStatistics::get_average() const
{
    return average_;
}

float FadeStatistics::get_population_variance() const
{
    return variance_;
}

float FadeStatistics::get_standard_deviation() const
{
    return std::sqrt(variance_);
}
