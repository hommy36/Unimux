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
 * @file s_curve.hpp
 * @brief 提供七段有界 jerk 轨迹与中途刹停。
 * @date 2026-12-06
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
/**
 * @brief 七段有界 jerk 的轨迹
 * @details jerk 序列为 +J、0、-J、0、-J、0、+J,段间加速度连续。
 *          支持静止到静止,以及从任意状态的有界 jerk 刹停。
 * @note 只支持对称的加减速度上限,不支持非零初速度直达目标。
 */
class SCurveTrajectory
{
public:
    /// 七段轨迹的 jerk 在段内恒定、段间跳变,整体有界
    static constexpr bool HAS_BOUNDED_JERK = true;

    /**
     * @brief 规划静止到静止的轨迹
     * @param start 起始位置
     * @param goal 目标位置
     * @param limits 运动约束
     * @param out 规划结果写入这里
     * @return 成功返回 Ok;约束或输入非法返回 InvalidArgument;
     *         终点一致性校验失败返回 NumericalFailure
     */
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
        const float position_scale =
            std::fmax(1.0f, std::fmax(std::fabs(start), std::fabs(goal)));
        const float position_tolerance = 1.0e-4f * position_scale;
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

    /**
     * @brief 从任意状态做有界 jerk 刹停
     * @param start 起始状态
     * @param limits 运动约束
     * @param out 规划结果写入这里
     * @return 成功返回 Ok;约束或输入非法返回 InvalidArgument;
     *         当前加速度或速度超出上限返回 Infeasible;计算异常返回 NumericalFailure
     * @note 先把当前加速度降到零,再做一次对称的速度减速。
     *       停止位置由当前状态和约束决定,可能越出原目标。
     */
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

    /**
     * @brief 在给定时刻采样
     * @param time 相对轨迹起点的时间,单位秒
     * @return 采样结果;未规划或时间非有限时返回无效样本
     * @note 纯查询。到达终端时间后保持终点状态。
     */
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

    /**
     * @brief 读取总时长
     * @return 时长,单位秒
     */
    [[nodiscard]] float duration() const noexcept
    {
        return trajectory_.duration();
    }

    /**
     * @brief 读取终点状态
     * @return 终点状态;未规划时三个分量都是 NaN
     */
    [[nodiscard]] MotionState end_state() const noexcept
    {
        if (!is_valid_)
        {
            const float nan = std::numeric_limits<float>::quiet_NaN();
            return MotionState{nan, nan, nan};
        }
        return end_;
    }

    /**
     * @brief 轨迹是否可用
     * @return true 表示规划成功过
     */
    [[nodiscard]] bool is_valid() const noexcept
    {
        return is_valid_;
    }

private:
    /**
     * @brief 判断约束是否为正的有限值
     * @param limits 运动约束
     * @return true 表示合法
     */
    [[nodiscard]] static bool valid_limits(const JerkLimits &limits) noexcept
    {
        return std::isfinite(limits.max_velocity) && limits.max_velocity > 0.0f &&
               std::isfinite(limits.max_acceleration) && limits.max_acceleration > 0.0f &&
               std::isfinite(limits.max_jerk) && limits.max_jerk > 0.0f;
    }

    /**
     * @brief 判断状态三个分量是否都是有限值
     * @param state 待检查的状态
     * @return true 表示有限
     */
    [[nodiscard]] static bool finite_state(const MotionState &state) noexcept
    {
        return std::isfinite(state.position) && std::isfinite(state.velocity) &&
               std::isfinite(state.acceleration);
    }

    /**
     * @brief 判断时长是否可以接受
     * @param value 待判断的时长
     * @param tolerance 允许的负偏差
     * @return true 表示有限且不低于负容差
     * @note 负的小阶段时长按浮点容差归零,较大的负值视为计算失败。
     */
    [[nodiscard]] static bool nonnegative(float value, float tolerance) noexcept
    {
        return std::isfinite(value) && value >= -tolerance;
    }

    /**
     * @brief 追加静止到静止的七段序列
     * @param trajectory 目标轨迹
     * @param length 位移的绝对值
     * @param direction 运动方向,取 1 或 -1
     * @param limits 运动约束
     * @return 成功返回 Ok;计算异常返回 NumericalFailure
     */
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

    /**
     * @brief 追加对称减速的三段序列
     * @param trajectory 目标轨迹
     * @param velocity 当前速度,必须非零
     * @param limits 运动约束
     * @return 成功返回 Ok;计算异常返回 NumericalFailure
     * @note 从零加速度出发,jerk 依次为负方向 J、0、正方向 J。
     */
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

    PiecewiseTrajectory<7> trajectory_{};    ///< 分段轨迹
    MotionState end_{};                      ///< 终点状态
    bool is_valid_{false};                   ///< 是否已成功规划
};
}    // namespace unimux::algorithm
