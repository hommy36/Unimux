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
 * @file trapezoidal.hpp
 * @brief 提供加速度受限的点到点轨迹,支持初速与刹停。
 * @date 2026-12-06
 */
#pragma once
#include "unimux/algorithm/planner/motion.hpp"
#include "unimux/core/assert.hpp"

#include <cmath>
#include <limits>

// 加速度受限的一维点到点轨迹。最多四段恒加速度,解析采样。
// 支持静止到静止、带初速度直达目标、从任意状态刹停。
// 加速度在段间允许跳变,因此不保证 jerk 有界。
namespace unimux::algorithm
{
/**
 * @brief 加速度受限的一维点到点轨迹
 * @details 最多四段恒加速度,解析采样。支持静止到静止、带初速度直达目标、
 *          以及从任意状态刹停。加速度在段间允许跳变,因此不保证 jerk 有界。
 */
class TrapezoidalTrajectory
{
public:
    /// 本族轨迹在段间允许加速度跳变,jerk 无界
    static constexpr bool HAS_BOUNDED_JERK = false;

    /**
     * @brief 规划静止到静止的轨迹
     * @param start 起始位置
     * @param goal 目标位置
     * @param limits 运动约束
     * @param out 规划结果写入这里
     * @return 状态码,语义同另一个 plan 重载
     */
    static PlanStatus plan(float start, float goal, KinematicLimits limits,
                           TrapezoidalTrajectory &out) noexcept
    {
        return plan(MotionState{start, 0.0f, 0.0f}, goal, limits, out);
    }

    /**
     * @brief 从给定运动状态出发规划到静止终点
     * @param start 起始状态
     * @param goal 目标位置
     * @param limits 运动约束
     * @param out 规划结果写入这里
     * @return 成功返回 Ok;约束或输入非法返回 InvalidArgument;
     *         数学上无法停在目标返回 Infeasible;计算异常返回 NumericalFailure
     * @note 只使用位置和速度:梯形族本身在段间允许加速度跳变,
     *       起始加速度按新选定的段重新设定。
     */
    static PlanStatus plan(MotionState start, float goal, KinematicLimits limits,
                           TrapezoidalTrajectory &out) noexcept
    {
        if (!valid_limits(limits) || !finite_state(start) || !std::isfinite(goal))
        {
            return PlanStatus::InvalidArgument;
        }

        if (start.velocity == 0.0f && goal == start.position)
        {
            TrapezoidalTrajectory candidate;
            candidate.trajectory_.reset(MotionState{start.position, 0.0f, 0.0f});
            candidate.end_ = MotionState{start.position, 0.0f, 0.0f};
            candidate.is_valid_ = true;
            out = candidate;
            return PlanStatus::Ok;
        }

        TrapezoidalTrajectory candidate;
        candidate.trajectory_.reset(start);
        const PlanStatus status = append_profile(candidate.trajectory_, start, goal, limits);
        if (status != PlanStatus::Ok)
        {
            return status;
        }

        // 终点残差只用来发现公式或浮点问题,不能掩盖剩余速度;容差同时按起点与终点幅值缩放。
        const MotionState end = candidate.trajectory_.end_state();
        const float position_scale =
            std::fmax(1.0f, std::fmax(std::fabs(start.position), std::fabs(goal)));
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
     * @brief 从任意状态刹停
     * @param start 起始状态
     * @param limits 运动约束
     * @param out 规划结果写入这里
     * @return 成功返回 Ok;约束或输入非法返回 InvalidArgument;计算异常返回 NumericalFailure
     * @note 停止位置由当前速度和加速度上限决定。与 plan 一样,起始加速度不参与求解。
     */
    static PlanStatus plan_stop(MotionState start, KinematicLimits limits,
                                TrapezoidalTrajectory &out) noexcept
    {
        if (!valid_limits(limits) || !finite_state(start))
        {
            return PlanStatus::InvalidArgument;
        }

        TrapezoidalTrajectory candidate;
        candidate.trajectory_.reset(start);
        if (start.velocity != 0.0f)
        {
            const float direction = start.velocity > 0.0f ? 1.0f : -1.0f;
            const float duration = std::fabs(start.velocity) / limits.max_acceleration;
            if (!candidate.trajectory_.append(duration, -direction * limits.max_acceleration, 0.0f))
            {
                return PlanStatus::NumericalFailure;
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
     * @note 纯查询。到达或超过终端时间后保持终点状态,
     *       避免继续输出末段的非零加速度。
     */
    [[nodiscard]] MotionSample sample(float time) const noexcept
    {
        if (!is_valid_ || !std::isfinite(time))
        {
            return PiecewiseTrajectory<4>::invalid_sample();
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
    [[nodiscard]] static bool valid_limits(const KinematicLimits &limits) noexcept
    {
        return std::isfinite(limits.max_velocity) && limits.max_velocity > 0.0f &&
               std::isfinite(limits.max_acceleration) && limits.max_acceleration > 0.0f;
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
     * @brief 追加静止到静止的段序列
     * @param trajectory 目标轨迹
     * @param signed_distance 带符号的位移
     * @param limits 运动约束
     * @return 成功返回 Ok;计算异常返回 NumericalFailure
     * @note 长距离走梯形,短距离走三角形。
     */
    static PlanStatus append_rest(PiecewiseTrajectory<4> &trajectory, float signed_distance,
                                  KinematicLimits limits) noexcept
    {
        const float length = std::fabs(signed_distance);
        if (length == 0.0f)
        {
            return PlanStatus::Ok;
        }

        const float direction = signed_distance > 0.0f ? 1.0f : -1.0f;
        const float velocity = limits.max_velocity;
        const float acceleration = limits.max_acceleration;

        const float limit_distance = velocity * velocity / acceleration;
        if (!std::isfinite(limit_distance))
        {
            return PlanStatus::NumericalFailure;
        }

        if (length >= limit_distance)
        {
            const float ramp_time = velocity / acceleration;
            const float cruise_time = (length - limit_distance) / velocity;
            if (!trajectory.append(ramp_time, direction * acceleration, 0.0f) ||
                !trajectory.append(cruise_time, 0.0f, 0.0f) ||
                !trajectory.append(ramp_time, -direction * acceleration, 0.0f))
            {
                return PlanStatus::NumericalFailure;
            }
            return PlanStatus::Ok;
        }

        const float peak_squared = acceleration * length;
        if (!std::isfinite(peak_squared))
        {
            return PlanStatus::NumericalFailure;
        }
        const float ramp_time = std::sqrt(peak_squared) / acceleration;
        if (!trajectory.append(ramp_time, direction * acceleration, 0.0f) ||
            !trajectory.append(ramp_time, -direction * acceleration, 0.0f))
        {
            return PlanStatus::NumericalFailure;
        }
        return PlanStatus::Ok;
    }

    /**
     * @brief 追加带初速度的段序列
     * @param trajectory 目标轨迹
     * @param start 起始状态
     * @param goal 目标位置
     * @param limits 运动约束
     * @return 成功返回 Ok;无法停在目标返回 Infeasible;计算异常返回 NumericalFailure
     * @note 同向走加速再减速,或加速、匀速、再减速;反向先刹停再折返。
     */
    static PlanStatus append_profile(PiecewiseTrajectory<4> &trajectory,
                                     const MotionState &start, float goal,
                                     KinematicLimits limits) noexcept
    {
        const float distance = goal - start.position;
        const float length = std::fabs(distance);
        const float acceleration = limits.max_acceleration;
        const float velocity = limits.max_velocity;

        // 位移为零时把目标看成在速度反方向,先刹停再折返。
        const float direction = distance != 0.0f
                                    ? (distance > 0.0f ? 1.0f : -1.0f)
                                    : (start.velocity > 0.0f ? -1.0f : 1.0f);
        const float along = start.velocity * direction;

        if (along == 0.0f)
        {
            return append_rest(trajectory, distance, limits);
        }

        if (along < 0.0f)
        {
            // 背离目标:先在当前速度方向刹停,再从停止位置折返。
            const float stop_time = -along / acceleration;
            if (!trajectory.append(stop_time, direction * acceleration, 0.0f))
            {
                return PlanStatus::NumericalFailure;
            }
            const MotionState stopped = trajectory.end_state();
            if (!std::isfinite(stopped.position))
            {
                return PlanStatus::NumericalFailure;
            }
            return append_rest(trajectory, goal - stopped.position, limits);
        }

        // 同向:所需刹车距离必须不超过剩余位移,否则数学上无法停在目标。
        const float stop_distance = along * along / (2.0f * acceleration);
        if (!std::isfinite(stop_distance))
        {
            return PlanStatus::NumericalFailure;
        }
        const float tolerance = 1.0e-5f * std::fmax(length, 1.0f);
        if (stop_distance > length + tolerance)
        {
            return PlanStatus::Infeasible;
        }
        if (length == 0.0f)
        {
            return PlanStatus::Ok;
        }

        // 加速到峰值再减速:峰值速度由剩余位移和当前速度共同决定。
        const float peak_squared = acceleration * length + 0.5f * along * along;
        if (!std::isfinite(peak_squared))
        {
            return PlanStatus::NumericalFailure;
        }
        const float peak = std::fmax(std::sqrt(peak_squared), along);

        if (peak <= velocity)
        {
            const float accel_time = (peak - along) / acceleration;
            const float decel_time = peak / acceleration;
            if (!trajectory.append(accel_time, direction * acceleration, 0.0f) ||
                !trajectory.append(decel_time, -direction * acceleration, 0.0f))
            {
                return PlanStatus::NumericalFailure;
            }
            return PlanStatus::Ok;
        }

        // 峰值超过速度上限:加速到上限、匀速、再减速。
        if (along > velocity + 1.0e-4f * velocity)
        {
            return PlanStatus::Infeasible;
        }
        const float accel_time = along < velocity ? (velocity - along) / acceleration : 0.0f;
        const float accel_distance = 0.5f * (along + velocity) * accel_time;
        const float decel_distance = velocity * velocity / (2.0f * acceleration);
        const float cruise_distance = length - accel_distance - decel_distance;
        if (!std::isfinite(cruise_distance))
        {
            return PlanStatus::NumericalFailure;
        }
        if (cruise_distance < -tolerance)
        {
            return PlanStatus::NumericalFailure;
        }

        const float cruise_time = std::fmax(cruise_distance, 0.0f) / velocity;
        if (!trajectory.append(accel_time, direction * acceleration, 0.0f) ||
            !trajectory.append(cruise_time, 0.0f, 0.0f) ||
            !trajectory.append(velocity / acceleration, -direction * acceleration, 0.0f))
        {
            return PlanStatus::NumericalFailure;
        }
        return PlanStatus::Ok;
    }

    PiecewiseTrajectory<4> trajectory_{};    ///< 分段轨迹
    MotionState end_{};                      ///< 终点状态
    bool is_valid_{false};                   ///< 是否已成功规划
};
}    // namespace unimux::algorithm
