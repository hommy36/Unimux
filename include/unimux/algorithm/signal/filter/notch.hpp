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
 * @brief unimux 库文件:include/unimux/algorithm/signal/filter/notch.hpp
================================================================================
 */
#pragma once
#include "unimux/algorithm/math/math.hpp"
#include "unimux/core/assert.hpp"
#include <cmath>

// 二阶陷波(Direct Form II Transposed)。Q 越高凹口越窄。
//
// 固定采样率接口:系数在构造时按 sample_rate_hz 算一次,update 不再接收 dt。
// 陷波器依赖跨样本的振荡历史,轻微的采样间隔抖动如果触发系数重算和稳态重建,
// 会把这段历史冲掉,凹口基本失效。采样率或中心频率变化必须走显式配置操作。
//
// 用转置结构而不是普通 DF-II:普通 DF-II 的稳态状态是 value / (1 + a1 + a2),
// 低频时 1 + a1 + a2 约为 omega^2,内部状态会放大到 1/omega^2 量级,
// 输出再由几个大数相消得到,精度丢失严重。转置结构的状态是输出量级。
namespace unimux::algorithm
{
struct Notch
{
    // 中心频率与采样率之比的下限。低于这个比例时,float 系数无法准确表示极点,
    // 构造和重配都会触发断言。1e-3 对应 1 kHz 采样时最低 1 Hz。
    static constexpr float MIN_FREQUENCY_RATIO = 1.0e-3f;

    Notch(float sample_rate_hz, float center_hz, float quality, float initial = 0.0f)
        : sample_rate_hz_{sample_rate_hz}, center_hz_{center_hz}, quality_{quality}
    {
        UNIMUX_ASSERT(std::isfinite(sample_rate_hz) && sample_rate_hz > 0.0f);
        UNIMUX_ASSERT(std::isfinite(center_hz) && center_hz > 0.0f);
        UNIMUX_ASSERT(std::isfinite(quality) && quality > 0.0f);
        UNIMUX_ASSERT(std::isfinite(initial));
        UNIMUX_ASSERT(center_hz * 2.0f < sample_rate_hz);
        UNIMUX_ASSERT(center_hz >= sample_rate_hz * MIN_FREQUENCY_RATIO);
        configure();
        reset(initial);
    }

    float update(float input)
    {
        if (!std::isfinite(input))
        {
            return input;
        }

        // Direct Form II Transposed
        const float output = b0_ * input + s1_;
        const float next_s1 = b1_ * input - a1_ * output + s2_;
        const float next_s2 = b2_ * input - a2_ * output;

        if (!std::isfinite(output) || !std::isfinite(next_s1) || !std::isfinite(next_s2))
        {
            // 状态发散时按当前输入复位,本样本直通
            reset(input);
            return input;
        }

        s1_ = next_s1;
        s2_ = next_s2;
        last_output_ = output;
        return output;
    }

    // 复位到"输入恒为 value"的稳态,避免启动阶跃
    void reset(float value)
    {
        UNIMUX_ASSERT(std::isfinite(value));
        s2_ = value * (b2_ - a2_);
        s1_ = value * (b1_ - a1_) + s2_;
        last_output_ = value;
    }

    // 显式重配。系数换掉后按上一次输出重建稳态,输出连续但会有过渡过程。
    void set_parameters(float sample_rate_hz, float center_hz, float quality)
    {
        UNIMUX_ASSERT(std::isfinite(sample_rate_hz) && sample_rate_hz > 0.0f);
        UNIMUX_ASSERT(std::isfinite(center_hz) && center_hz > 0.0f);
        UNIMUX_ASSERT(std::isfinite(quality) && quality > 0.0f);
        UNIMUX_ASSERT(center_hz * 2.0f < sample_rate_hz);
        UNIMUX_ASSERT(center_hz >= sample_rate_hz * MIN_FREQUENCY_RATIO);

        sample_rate_hz_ = sample_rate_hz;
        center_hz_ = center_hz;
        quality_ = quality;
        configure();
        reset(last_output_);
    }

    void set_sample_rate(float sample_rate_hz)
    {
        set_parameters(sample_rate_hz, center_hz_, quality_);
    }

private:
    void configure()
    {
        // 系数设计用 double,避免低频时 1 - cos(omega) 在 float 下被舍入成 0
        constexpr double kPi = 3.14159265358979323846;
        const double omega = 2.0 * kPi * static_cast<double>(center_hz_) /
                             static_cast<double>(sample_rate_hz_);
        const double alpha = std::sin(omega) / (2.0 * static_cast<double>(quality_));
        const double denominator = 1.0 + alpha;

        b0_ = static_cast<float>(1.0 / denominator);
        b1_ = static_cast<float>(-2.0 * std::cos(omega) / denominator);
        b2_ = b0_;
        a1_ = b1_;
        a2_ = static_cast<float>((1.0 - alpha) / denominator);
    }

    float sample_rate_hz_;
    float center_hz_;
    float quality_;
    float b0_{1.0f};
    float b1_{0.0f};
    float b2_{0.0f};
    float a1_{0.0f};
    float a2_{0.0f};
    float s1_{0.0f};
    float s2_{0.0f};
    float last_output_{0.0f};
};
}    // namespace unimux::algorithm
