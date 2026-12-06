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
 * @brief unimux 库文件:include/unimux/algorithm/planner/quintic.hpp
================================================================================
 */
#pragma once
#include "unimux/algorithm/planner/motion.hpp"

#include <cmath>
#include <limits>

// 五次多项式边界插值。给定起终状态和固定时长,保证两端的位置、速度、加速度。
// 只做插值:不选时长、不校验速度/加速度/jerk 上限,也不保证位置单调。
namespace unimux::algorithm
{
class QuinticTrajectory
{
public:
    // 段内 jerk 是二次多项式,在闭区间上有界;但这里没有配置 jerk 上限。
    static constexpr bool HAS_BOUNDED_JERK = true;

    static PlanStatus plan(MotionState start, MotionState goal, float duration,
                           QuinticTrajectory &out) noexcept
    {
        if (!finite_state(start) || !finite_state(goal) || !std::isfinite(duration) ||
            duration <= 0.0f)
        {
            return PlanStatus::InvalidArgument;
        }

        QuinticTrajectory candidate;
        candidate.start_ = start;
        candidate.duration_ = duration;

        // 归一化时间 tau = t / T,位置写成 p0 + c1·tau + ... + c5·tau^5。
        const float t2 = duration * duration;
        const float c1 = start.velocity * duration;
        const float c2 = 0.5f * start.acceleration * t2;
        const float displacement = (goal.position - start.position) - c1 - c2;
        const float velocity = goal.velocity * duration - c1 - 2.0f * c2;
        const float acceleration = goal.acceleration * t2 - 2.0f * c2;

        candidate.c1_ = c1;
        candidate.c2_ = c2;
        candidate.c3_ = 10.0f * displacement - 4.0f * velocity + 0.5f * acceleration;
        candidate.c4_ = -15.0f * displacement + 7.0f * velocity - acceleration;
        candidate.c5_ = 6.0f * displacement - 3.0f * velocity + 0.5f * acceleration;

        if (!std::isfinite(candidate.c1_) || !std::isfinite(candidate.c2_) ||
            !std::isfinite(candidate.c3_) || !std::isfinite(candidate.c4_) ||
            !std::isfinite(candidate.c5_))
        {
            return PlanStatus::NumericalFailure;
        }

        // 终点一致性只用于发现公式错误或浮点失效,不验证运动限制。
        const MotionState end = candidate.evaluate(1.0f).state;
        const float position_tolerance = 1.0e-4f * std::fmax(1.0f, std::fabs(goal.position));
        const float velocity_tolerance = 1.0e-3f * std::fmax(1.0f, std::fabs(goal.velocity));
        const float acceleration_tolerance =
            1.0e-3f * std::fmax(1.0f, std::fabs(goal.acceleration));
        if (!std::isfinite(end.position) || !std::isfinite(end.velocity) ||
            !std::isfinite(end.acceleration) ||
            std::fabs(end.position - goal.position) > position_tolerance ||
            std::fabs(end.velocity - goal.velocity) > velocity_tolerance ||
            std::fabs(end.acceleration - goal.acceleration) > acceleration_tolerance)
        {
            return PlanStatus::NumericalFailure;
        }

        candidate.is_valid_ = true;
        out = candidate;
        return PlanStatus::Ok;
    }

    // 纯查询。time < 0 返回起点,time >= duration 返回终点边界状态和零 jerk。
    [[nodiscard]] MotionSample sample(float time) const noexcept
    {
        if (!is_valid_ || !std::isfinite(time))
        {
            return PiecewiseTrajectory<1>::invalid_sample();
        }
        if (time < 0.0f)
        {
            return MotionSample{start_, 0.0f};
        }
        if (time >= duration_)
        {
            MotionSample out = evaluate(1.0f);
            out.jerk = 0.0f;
            return out;
        }
        return evaluate(time / duration_);
    }

    [[nodiscard]] float duration() const noexcept
    {
        return duration_;
    }
    [[nodiscard]] bool is_valid() const noexcept
    {
        return is_valid_;
    }

    [[nodiscard]] MotionState end_state() const noexcept
    {
        if (!is_valid_)
        {
            const float nan = std::numeric_limits<float>::quiet_NaN();
            return MotionState{nan, nan, nan};
        }
        return evaluate(1.0f).state;
    }

private:
    [[nodiscard]] static bool finite_state(const MotionState &state) noexcept
    {
        return std::isfinite(state.position) && std::isfinite(state.velocity) &&
               std::isfinite(state.acceleration);
    }

    // tau 已归一化到 [0, 1]。
    [[nodiscard]] MotionSample evaluate(float tau) const noexcept
    {
        const float t2 = tau * tau;
        const float t3 = t2 * tau;
        const float t4 = t3 * tau;
        const float t5 = t4 * tau;

        const float inverse_duration = 1.0f / duration_;
        const float inverse_duration2 = inverse_duration * inverse_duration;

        MotionSample out{};
        out.state.position = start_.position + c1_ * tau + c2_ * t2 + c3_ * t3 + c4_ * t4 +
                             c5_ * t5;
        out.state.velocity = (c1_ + 2.0f * c2_ * tau + 3.0f * c3_ * t2 + 4.0f * c4_ * t3 +
                              5.0f * c5_ * t4) *
                             inverse_duration;
        out.state.acceleration = (2.0f * c2_ + 6.0f * c3_ * tau + 12.0f * c4_ * t2 +
                                  20.0f * c5_ * t3) *
                                 inverse_duration2;
        out.jerk = (6.0f * c3_ + 24.0f * c4_ * tau + 60.0f * c5_ * t2) * inverse_duration2 *
                   inverse_duration;

        if (!std::isfinite(out.state.position) || !std::isfinite(out.state.velocity) ||
            !std::isfinite(out.state.acceleration) || !std::isfinite(out.jerk))
        {
            return PiecewiseTrajectory<1>::invalid_sample();
        }
        return out;
    }

    MotionState start_{};
    float duration_{0.0f};
    float c1_{0.0f};
    float c2_{0.0f};
    float c3_{0.0f};
    float c4_{0.0f};
    float c5_{0.0f};
    bool is_valid_{false};
};
}    // namespace unimux::algorithm
