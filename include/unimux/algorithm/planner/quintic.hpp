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
 * @file quintic.hpp
 * @brief 提供五次多项式边界插值。
 * @date 2026-12-06
 */
#pragma once
#include "unimux/algorithm/planner/motion.hpp"

#include <cmath>
#include <limits>

// 五次多项式边界插值。给定起终状态和固定时长,保证两端的位置、速度、加速度。
// 只做插值:不选时长、不校验速度/加速度/jerk 上限,也不保证位置单调。
namespace unimux::algorithm
{
/**
 * @brief 五次多项式边界插值轨迹
 * @details 给定起终状态与固定时长,保证两端的位置、速度、加速度。
 *          只做插值:不选时长、不校验速度与加速度上限,也不保证位置单调。
 */
class QuinticTrajectory
{
public:
    /// 段内 jerk 是二次多项式,在闭区间上有界;但本类没有配置 jerk 上限
    static constexpr bool HAS_BOUNDED_JERK = true;

    /**
     * @brief 按起终状态与时长求解多项式系数
     * @param start 起始状态
     * @param goal 终止状态
     * @param duration 时长,必须为正
     * @param out 求解结果写入这里
     * @return 成功返回 Ok;任一输入非有限或时长非正返回 InvalidArgument;
     *         终点一致性校验失败返回 NumericalFailure
     * @note 终点一致性只用于发现公式错误或浮点失效,不验证运动限制。
     */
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

        // 终点一致性只用于发现公式错误或浮点失效,容差需同时按起止量纲和位移/时长尺度缩放。
        const MotionState end = candidate.evaluate(1.0f).state;
        const float disp = std::fabs(goal.position - start.position);
        const float pos_scale =
            std::fmax(1.0f, std::fmax(std::fabs(start.position), std::fabs(goal.position)));
        const float vel_scale = std::fmax(
            1.0f, std::fmax(std::fmax(std::fabs(start.velocity), std::fabs(goal.velocity)),
                            disp / duration));
        const float acc_scale = std::fmax(
            1.0f, std::fmax(std::fmax(std::fabs(start.acceleration), std::fabs(goal.acceleration)),
                            vel_scale / duration));
        const float position_tolerance = 1.0e-4f * pos_scale;
        const float velocity_tolerance = 1.0e-3f * vel_scale;
        const float acceleration_tolerance = 1.0e-3f * acc_scale;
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

    /**
     * @brief 在给定时刻采样
     * @param time 相对轨迹起点的时间,单位秒
     * @return 采样结果;未求解或时间非有限时返回无效样本
     * @note 纯查询。time 小于 0 返回起点,大于等于时长返回终点边界状态与零 jerk。
     */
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

    /**
     * @brief 读取轨迹时长
     * @return 时长,单位秒
     */
    [[nodiscard]] float duration() const noexcept
    {
        return duration_;
    }

    /**
     * @brief 轨迹是否可用
     * @return true 表示 plan() 成功过
     */
    [[nodiscard]] bool is_valid() const noexcept
    {
        return is_valid_;
    }

    /**
     * @brief 读取终点状态
     * @return 终点状态;未求解时三个分量都是 NaN
     */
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
     * @brief 按归一化时间求值
     * @param tau 归一化时间,范围 0 到 1
     * @return 采样结果;任一分量非有限时返回无效样本
     */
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

    MotionState start_{};        ///< 起始状态
    float duration_{0.0f};       ///< 轨迹时长,单位秒
    float c1_{0.0f};             ///< 归一化多项式的一次项系数
    float c2_{0.0f};             ///< 归一化多项式的二次项系数
    float c3_{0.0f};             ///< 归一化多项式的三次项系数
    float c4_{0.0f};             ///< 归一化多项式的四次项系数
    float c5_{0.0f};             ///< 归一化多项式的五次项系数
    bool is_valid_{false};       ///< 是否已成功求解
};
}    // namespace unimux::algorithm
