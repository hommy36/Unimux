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
 * @file pid.hpp
 * @brief 提供位置式 PID 控制器,带输出限幅、积分限幅与抗饱和。
 * @date 2026-12-06
 * @details 微分项对测量值而非误差求导,避免目标阶跃时的微分冲击;
 *          积分在输出饱和且误差方向会加深饱和时停止累加。
 */
#pragma once
#include "unimux/algorithm/signal/filter/low_pass.hpp"
#include "unimux/algorithm/math/math.hpp"
#include "unimux/core/assert.hpp"
#include <cmath>
#include <limits>
#include <optional>

namespace unimux::algorithm
{
/**
 * @brief 位置式 PID 控制器
 */
struct PID
{
    /**
     * @brief 用增益与输出范围构造
     * @param kp 比例增益
     * @param ki 积分增益
     * @param kd 微分增益
     * @param output_min 输出下限
     * @param output_max 输出上限
     * @note 积分限幅初始与输出限幅相同。
     */
    PID(float kp, float ki, float kd, float output_min, float output_max)
        : kp_{kp}, ki_{ki}, kd_{kd}, output_min_{output_min}, output_max_{output_max}
    {
        UNIMUX_ASSERT(std::isfinite(kp) && std::isfinite(ki) && std::isfinite(kd));
        UNIMUX_ASSERT(std::isfinite(output_min) && std::isfinite(output_max));
        UNIMUX_ASSERT(output_min < output_max);
        integral_min_ = output_min;
        integral_max_ = output_max;
    }

    /**
     * @brief 推进一拍
     * @param target 目标值
     * @param feedback 反馈值
     * @param dt 距上一拍的时长,必须为正
     * @return 限幅后的输出;任一输入非有限或 dt 非正时返回 NaN
     */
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

    /**
     * @brief 设置积分限幅
     * @param minimum 积分下限
     * @param maximum 积分上限
     * @note 默认与输出限幅相同;设置后积分项立即被钳位到新范围。
     */
    void set_integral_limit(float minimum, float maximum)
    {
        UNIMUX_ASSERT(std::isfinite(minimum) && std::isfinite(maximum));
        UNIMUX_ASSERT(minimum <= maximum);
        integral_min_ = minimum;
        integral_max_ = maximum;
        integral_ = clamp(integral_, integral_min_, integral_max_);
    }

    /**
     * @brief 启用微分滤波
     * @param cutoff_hz 低通截止频率,单位赫兹
     * @note 默认不滤波,D 直接使用原始微分。
     */
    void set_derivative_filter(float cutoff_hz)
    {
        UNIMUX_ASSERT(std::isfinite(cutoff_hz) && cutoff_hz > 0.0f);
        derivative_filter_.emplace(cutoff_hz);
    }

    /**
     * @brief 清空积分与微分历史
     */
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

    /**
     * @brief 改写三个增益
     * @param kp 比例增益
     * @param ki 积分增益
     * @param kd 微分增益
     * @note 不改积分与微分历史,切换时输出可能跳变。
     */
    void set_gains(float kp, float ki, float kd)
    {
        UNIMUX_ASSERT(std::isfinite(kp) && std::isfinite(ki) && std::isfinite(kd));
        kp_ = kp;
        ki_ = ki;
        kd_ = kd;
    }

private:
    float kp_;            ///< 比例增益
    float ki_;            ///< 积分增益
    float kd_;            ///< 微分增益
    float output_min_;    ///< 输出下限
    float output_max_;    ///< 输出上限

    std::optional<FirstOrderLowPass> derivative_filter_;    ///< 可选的微分低通
    float integral_{0.0f};           ///< 积分累加值
    float integral_min_{0.0f};       ///< 积分下限
    float integral_max_{0.0f};       ///< 积分上限
    float last_feedback_{0.0f};      ///< 上一拍反馈,用于对测量值求导
    bool has_last_feedback_{false};    ///< 是否有上一拍反馈
};
}    // namespace unimux::algorithm
