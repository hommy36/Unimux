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
 * @brief unimux 库文件:include/unimux/algorithm/planner/s_curve.hpp
================================================================================
 */
#pragma once
#include "unimux/algorithm/planner/motion.hpp"

#include <cmath>
#include <limits>

// 七段有界 jerk 的静止到静止轨迹,以及从任意状态的有界 jerk 刹停。
// jerk 序列 +J, 0, -J, 0, -J, 0, +J,段间加速度连续。
// 第一版只支持对称的加/减速度上限,不支持非零初速度直达目标。
namespace unimux::algorithm
{
class SCurveTrajectory
{
public:
    static constexpr bool HAS_BOUNDED_JERK = true;

    static PlanStatus plan(float start, float goal, JerkLimits limits,
                           SCurveTrajectory &out) noexcept
    {
        if (!valid_limits(limits) || !std::isfinite(start) || !std::isfinite(goal))
        {
            return PlanStatus::InvalidArgument;
        }

        if (start == goal)
        {
            SCurveTrajectory candidate;
            candidate.trajectory_.reset(MotionState{start, 0.0f, 0.0f});
            candidate.end_ = MotionState{start, 0.0f, 0.0f};
            candidate.is_valid_ = true;
            out = candidate;
            return PlanStatus::Ok;
        }

        SCurveTrajectory candidate;
        candidate.trajectory_.reset(MotionState{start, 0.0f, 0.0f});

        const float direction = goal > start ? 1.0f : -1.0f;
        const float length = std::fabs(goal - start);
        const PlanStatus status = append_rest_profile(candidate.trajectory_, length, direction,
                                                      limits);
        if (status != PlanStatus::Ok)
        {
            return status;
        }

        const MotionState end = candidate.trajectory_.end_state();
        const float position_tolerance = 1.0e-4f * std::fmax(1.0f, std::fabs(goal));
        const float velocity_tolerance = 1.0e-3f * std::fmax(1.0f, limits.max_velocity);
        if (!std::isfinite(end.position) || std::fabs(end.position - goal) > position_tolerance ||
            std::fabs(end.velocity) > velocity_tolerance)
        {
            return PlanStatus::NumericalFailure;
        }

        candidate.end_ = MotionState{goal, 0.0f, 0.0f};
        candidate.is_valid_ = true;
        out = candidate;
        return PlanStatus::Ok;
    }

    // 有界 jerk 刹停:先把当前加速度降到零,再做一次对称的速度减速。
    // 停止位置由当前状态和约束决定,可能越出原目标。
    static PlanStatus plan_stop(MotionState start, JerkLimits limits,
                                SCurveTrajectory &out) noexcept
    {
        if (!valid_limits(limits) || !finite_state(start))
        {
            return PlanStatus::InvalidArgument;
        }

        SCurveTrajectory candidate;
        candidate.trajectory_.reset(start);

        const float acceleration = limits.max_acceleration;
        const float jerk = limits.max_jerk;
        const float acceleration_tolerance = 1.0e-4f * acceleration;

        if (std::fabs(start.acceleration) > acceleration + acceleration_tolerance)
        {
            return PlanStatus::Infeasible;
        }

        // 第一段:把当前加速度按 -sign(a0)·J 降到零。
        if (start.acceleration != 0.0f)
        {
            const float direction = start.acceleration > 0.0f ? 1.0f : -1.0f;
            const float duration = std::fabs(start.acceleration) / jerk;
            if (!candidate.trajectory_.append(duration, start.acceleration, -direction * jerk))
            {
                return PlanStatus::NumericalFailure;
            }
        }

        const MotionState after_ramp = candidate.trajectory_.end_state();
        const float velocity = after_ramp.velocity;
        if (!std::isfinite(velocity))
        {
            return PlanStatus::NumericalFailure;
        }
        // 第一段的速度单调，其峰值只可能出现在两个边界。
        const float velocity_limit = limits.max_velocity * (1.0f + 1.0e-6f);
        if (std::fabs(start.velocity) > velocity_limit || std::fabs(velocity) > velocity_limit)
        {
            return PlanStatus::Infeasible;
        }

        // 第二段:从零加速度出发,对称地把速度降到零。
        if (velocity != 0.0f)
        {
            const PlanStatus status =
                append_stop_profile(candidate.trajectory_, velocity, limits);
            if (status != PlanStatus::Ok)
            {
                return status;
            }
        }

        const MotionState end = candidate.trajectory_.end_state();
        if (!std::isfinite(end.position))
        {
            return PlanStatus::NumericalFailure;
        }
        candidate.end_ = MotionState{end.position, 0.0f, 0.0f};
        candidate.is_valid_ = true;
        out = candidate;
        return PlanStatus::Ok;
    }

    // 纯查询。到达终端时间后保持终点状态。
    [[nodiscard]] MotionSample sample(float time) const noexcept
    {
        if (!is_valid_ || !std::isfinite(time))
        {
            return PiecewiseTrajectory<7>::invalid_sample();
        }
        if (time >= trajectory_.duration())
        {
            return MotionSample{end_, 0.0f};
        }
        return trajectory_.sample(time);
    }

    [[nodiscard]] float duration() const noexcept
    {
        return trajectory_.duration();
    }

    [[nodiscard]] MotionState end_state() const noexcept
    {
        if (!is_valid_)
        {
            const float nan = std::numeric_limits<float>::quiet_NaN();
            return MotionState{nan, nan, nan};
        }
        return end_;
    }

    [[nodiscard]] bool is_valid() const noexcept
    {
        return is_valid_;
    }

private:
    [[nodiscard]] static bool valid_limits(const JerkLimits &limits) noexcept
    {
        return std::isfinite(limits.max_velocity) && limits.max_velocity > 0.0f &&
               std::isfinite(limits.max_acceleration) && limits.max_acceleration > 0.0f &&
               std::isfinite(limits.max_jerk) && limits.max_jerk > 0.0f;
    }

    [[nodiscard]] static bool finite_state(const MotionState &state) noexcept
    {
        return std::isfinite(state.position) && std::isfinite(state.velocity) &&
               std::isfinite(state.acceleration);
    }

    // 负的小阶段时长按浮点容差归零,较大的负值视为计算失败。
    [[nodiscard]] static bool nonnegative(float value, float tolerance) noexcept
    {
        return std::isfinite(value) && value >= -tolerance;
    }

    static PlanStatus append_rest_profile(PiecewiseTrajectory<7> &trajectory, float length,
                                          float direction, JerkLimits limits) noexcept
    {
        const float velocity_limit = limits.max_velocity;
        const float acceleration_limit = limits.max_acceleration;
        const float jerk_limit = limits.max_jerk;

        const float tolerance = 1.0e-6f;
        const float acceleration_over_jerk = acceleration_limit / jerk_limit;
        const float acceleration_limit_distance =
            acceleration_limit * acceleration_over_jerk;    // A²/J
        if (!std::isfinite(acceleration_limit_distance))
        {
            return PlanStatus::NumericalFailure;
        }

        // 先求能达到速度上限的加速半程。
        float jerk_time = 0.0f;
        float acceleration_time = 0.0f;
        if (velocity_limit >= acceleration_limit_distance)
        {
            jerk_time = acceleration_over_jerk;
            acceleration_time = velocity_limit / acceleration_limit - jerk_time;
        }
        else
        {
            jerk_time = std::sqrt(velocity_limit / jerk_limit);
            acceleration_time = 0.0f;
        }

        const float peak_velocity =
            jerk_limit * jerk_time * (jerk_time + acceleration_time);
        const float minimum_travel = peak_velocity * (2.0f * jerk_time + acceleration_time);
        if (!std::isfinite(peak_velocity) || !std::isfinite(minimum_travel) ||
            peak_velocity <= 0.0f)
        {
            return PlanStatus::NumericalFailure;
        }

        float cruise_time = 0.0f;
        if (length >= minimum_travel)
        {
            cruise_time = (length - minimum_travel) / peak_velocity;
        }
        else
        {
            // 没有匀速段,重新求峰值的两段式解。
            const float acceleration_limit_cubed =
                acceleration_limit * acceleration_over_jerk * acceleration_over_jerk;
            if (!std::isfinite(acceleration_limit_cubed))
            {
                return PlanStatus::NumericalFailure;
            }

            if (length <= 2.0f * acceleration_limit_cubed)
            {
                jerk_time = std::cbrt(length / (2.0f * jerk_limit));
                acceleration_time = 0.0f;
            }
            else
            {
                jerk_time = acceleration_over_jerk;
                const float discriminant = jerk_time * jerk_time + 4.0f * length / acceleration_limit;
                if (!std::isfinite(discriminant) || discriminant < 0.0f)
                {
                    return PlanStatus::NumericalFailure;
                }
                acceleration_time = (std::sqrt(discriminant) - 3.0f * jerk_time) * 0.5f;
            }
        }

        if (!nonnegative(jerk_time, tolerance) ||
            !nonnegative(acceleration_time, tolerance) || !nonnegative(cruise_time, tolerance))
        {
            return PlanStatus::NumericalFailure;
        }
        jerk_time = std::fmax(jerk_time, 0.0f);
        acceleration_time = std::fmax(acceleration_time, 0.0f);
        cruise_time = std::fmax(cruise_time, 0.0f);

        const float peak_acceleration = jerk_limit * jerk_time;
        const float signed_jerk = direction * jerk_limit;
        const float signed_acceleration = direction * peak_acceleration;

        if (!trajectory.append(jerk_time, 0.0f, signed_jerk) ||
            !trajectory.append(acceleration_time, signed_acceleration, 0.0f) ||
            !trajectory.append(jerk_time, signed_acceleration, -signed_jerk) ||
            !trajectory.append(cruise_time, 0.0f, 0.0f) ||
            !trajectory.append(jerk_time, 0.0f, -signed_jerk) ||
            !trajectory.append(acceleration_time, -signed_acceleration, 0.0f) ||
            !trajectory.append(jerk_time, -signed_acceleration, signed_jerk))
        {
            return PlanStatus::NumericalFailure;
        }
        return PlanStatus::Ok;
    }

    // 从零加速度、非零速度出发的对称减速:jerk 为 -sign(v)J, 0, +sign(v)J。
    static PlanStatus append_stop_profile(PiecewiseTrajectory<7> &trajectory, float velocity,
                                          JerkLimits limits) noexcept
    {
        const float direction = velocity > 0.0f ? 1.0f : -1.0f;
        const float speed = std::fabs(velocity);
        const float acceleration_limit = limits.max_acceleration;
        const float jerk_limit = limits.max_jerk;
        const float acceleration_over_jerk = acceleration_limit / jerk_limit;
        const float acceleration_limit_speed = acceleration_limit * acceleration_over_jerk;

        if (!std::isfinite(acceleration_limit_speed))
        {
            return PlanStatus::NumericalFailure;
        }

        float jerk_time = 0.0f;
        float acceleration_time = 0.0f;
        if (speed >= acceleration_limit_speed)
        {
            jerk_time = acceleration_over_jerk;
            acceleration_time = speed / acceleration_limit - jerk_time;
        }
        else
        {
            jerk_time = std::sqrt(speed / jerk_limit);
            acceleration_time = 0.0f;
        }

        if (!nonnegative(jerk_time, 1.0e-6f) || !nonnegative(acceleration_time, 1.0e-6f))
        {
            return PlanStatus::NumericalFailure;
        }
        jerk_time = std::fmax(jerk_time, 0.0f);
        acceleration_time = std::fmax(acceleration_time, 0.0f);

        const float peak_acceleration = jerk_limit * jerk_time;
        const float signed_jerk = -direction * jerk_limit;
        const float signed_acceleration = -direction * peak_acceleration;

        if (!trajectory.append(jerk_time, 0.0f, signed_jerk) ||
            !trajectory.append(acceleration_time, signed_acceleration, 0.0f) ||
            !trajectory.append(jerk_time, signed_acceleration, -signed_jerk))
        {
            return PlanStatus::NumericalFailure;
        }
        return PlanStatus::Ok;
    }

    PiecewiseTrajectory<7> trajectory_{};
    MotionState end_{};
    bool is_valid_{false};
};
}    // namespace unimux::algorithm
