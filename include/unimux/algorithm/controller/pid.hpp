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
 * @brief unimux 库文件:include/unimux/algorithm/controller/pid.hpp
================================================================================
 */
#pragma once
#include "unimux/algorithm/signal/filter/low_pass.hpp"
#include "unimux/algorithm/math/math.hpp"
#include "unimux/core/assert.hpp"
#include <cmath>
#include <limits>
#include <optional>

// 位置式 PID:微分对测量值,积分限幅 + 饱和停止积分,输出在内部限幅。
namespace unimux::algorithm
{
struct PID
{
    PID(float kp, float ki, float kd, float output_min, float output_max)
        : kp_{kp}, ki_{ki}, kd_{kd}, output_min_{output_min}, output_max_{output_max}
    {
        UNIMUX_ASSERT(std::isfinite(kp) && std::isfinite(ki) && std::isfinite(kd));
        UNIMUX_ASSERT(std::isfinite(output_min) && std::isfinite(output_max));
        UNIMUX_ASSERT(output_min < output_max);
        integral_min_ = output_min;
        integral_max_ = output_max;
    }

    float update(float target, float feedback, float dt)
    {
        if (!std::isfinite(target) || !std::isfinite(feedback) || !std::isfinite(dt) || dt <= 0.0f)
        {
            return std::numeric_limits<float>::quiet_NaN();
        }

        const float error = target - feedback;
        const float p = kp_ * error;
        const float derivative_raw = has_last_feedback_ && kd_ != 0.0f
                                         ? -kd_ * (feedback - last_feedback_) / dt
                                         : 0.0f;
        if (!std::isfinite(error) || !std::isfinite(p) || !std::isfinite(derivative_raw))
        {
            return std::numeric_limits<float>::quiet_NaN();
        }
        auto filter = derivative_filter_;
        const float d = filter && has_last_feedback_ ? filter->update(derivative_raw, dt)
                                                     : derivative_raw;

        float output = p + integral_ + d;
        float integral = integral_;
        const float integral_rate = ki_ * error;
        if (!(output >= output_max_ && integral_rate > 0.0f) &&
            !(output <= output_min_ && integral_rate < 0.0f))
        {
            const float candidate = integral_ + integral_rate * dt;
            if (!std::isfinite(candidate))
            {
                return std::numeric_limits<float>::quiet_NaN();
            }
            integral = clamp(candidate, integral_min_, integral_max_);
            output = p + integral + d;
        }
        if (!std::isfinite(output))
        {
            return std::numeric_limits<float>::quiet_NaN();
        }

        integral_ = integral;
        last_feedback_ = feedback;
        has_last_feedback_ = true;
        derivative_filter_ = filter;
        return clamp(output, output_min_, output_max_);
    }

    // 积分限幅,默认与输出限幅相同
    void set_integral_limit(float minimum, float maximum)
    {
        UNIMUX_ASSERT(std::isfinite(minimum) && std::isfinite(maximum));
        UNIMUX_ASSERT(minimum <= maximum);
        integral_min_ = minimum;
        integral_max_ = maximum;
        integral_ = clamp(integral_, integral_min_, integral_max_);
    }

    // 启用微分滤波。默认不滤波,D 直接使用原始微分。
    void set_derivative_filter(float cutoff_hz)
    {
        UNIMUX_ASSERT(std::isfinite(cutoff_hz) && cutoff_hz > 0.0f);
        derivative_filter_.emplace(cutoff_hz);
    }

    void reset()
    {
        integral_ = 0.0f;
        last_feedback_ = 0.0f;
        has_last_feedback_ = false;
        if (derivative_filter_)
        {
            derivative_filter_->reset(0.0f);
        }
    }

    void set_gains(float kp, float ki, float kd)
    {
        UNIMUX_ASSERT(std::isfinite(kp) && std::isfinite(ki) && std::isfinite(kd));
        kp_ = kp;
        ki_ = ki;
        kd_ = kd;
    }

private:
    float kp_;
    float ki_;
    float kd_;
    float output_min_;
    float output_max_;

    std::optional<FirstOrderLowPass> derivative_filter_;
    float integral_{0.0f};
    float integral_min_{0.0f};
    float integral_max_{0.0f};
    float last_feedback_{0.0f};
    bool has_last_feedback_{false};
};
}    // namespace unimux::algorithm
