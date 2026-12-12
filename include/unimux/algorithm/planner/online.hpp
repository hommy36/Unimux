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
 * @file online.hpp
 * @brief 提供轨迹播放与在线重规划。
 * @date 2026-12-06
 * @details 分为两层:TrajectoryRunner 持有单条轨迹并按相对时间推进;
 *          OnlinePlanner 在 Runner 之上根据当前参考状态重建轨迹,支持中途换目标。
 * @note 两个类的操作都由同一执行上下文调用。重建从当前参考样本出发,
 *       实测状态通过 reset 锚定。
 */
#pragma once
#include "unimux/algorithm/planner/motion.hpp"
#include "unimux/algorithm/planner/trapezoidal.hpp"
#include "unimux/core/assert.hpp"

#include <cmath>
#include <concepts>
#include <cstdint>

namespace unimux::algorithm
{
/**
 * @brief 播放器的运行状态
 */
enum class RunnerState : std::uint8_t
{
    Idle,        ///< 还没装载轨迹
    Running,     ///< 正在推进
    Finished     ///< 参考轨迹已走完
};

/**
 * @brief 能被播放器播放的轨迹应满足的最小接口
 * @tparam T 轨迹类型
 */
template <typename T>
concept TrajectoryLike = requires(const T &trajectory, float time) {
    { trajectory.sample(time) } -> std::same_as<MotionSample>;
    { trajectory.duration() } -> std::convertible_to<float>;
    { trajectory.is_valid() } -> std::convertible_to<bool>;
};

/**
 * @brief 单条轨迹的播放器
 * @tparam T 轨迹类型
 * @details 按值持有轨迹,只负责时间游标,不决定轨迹形状。
 * @note is_finished 只表示参考轨迹走完,不代表机构到位。
 */
template <TrajectoryLike T>
class TrajectoryRunner
{
public:
    /**
     * @brief 安装新轨迹并把时间归零
     * @param trajectory 待播放的轨迹
     * @return 成功返回 Ok;轨迹无效或时长非法返回 InvalidArgument
     * @note 失败时保持原轨迹和游标。
     */
    PlanStatus start(const T &trajectory) noexcept
    {
        if (!trajectory.is_valid() || !std::isfinite(trajectory.duration()) || trajectory.duration() < 0.0f)
        {
            return PlanStatus::InvalidArgument;
        }
        trajectory_ = trajectory;
        elapsed_ = 0.0f;
        state_ = trajectory_.duration() == 0.0f ? RunnerState::Finished : RunnerState::Running;
        current_ = trajectory_.sample(0.0f);
        return PlanStatus::Ok;
    }

    /**
     * @brief 推进相对时间并返回样本
     * @param dt 推进量,必须非负
     * @param out 输出参数,写入本拍的样本
     * @return 成功返回 Ok;未装载轨迹或 dt 非法返回 InvalidArgument
     * @note 已完成时保持终点样本。
     */
    PlanStatus advance(float dt, MotionSample &out) noexcept
    {
        if (state_ == RunnerState::Idle)
        {
            return PlanStatus::InvalidArgument;
        }
        if (!std::isfinite(dt) || dt < 0.0f)
        {
            return PlanStatus::InvalidArgument;
        }
        if (state_ == RunnerState::Finished)
        {
            out = current_;
            return PlanStatus::Ok;
        }

        if (dt >= trajectory_.duration() - elapsed_)
        {
            elapsed_ = trajectory_.duration();
            state_ = RunnerState::Finished;
        }
        else
        {
            elapsed_ += dt;
        }
        current_ = trajectory_.sample(elapsed_);
        out = current_;
        return PlanStatus::Ok;
    }

    /**
     * @brief 读取本拍的样本
     * @return 最近一次采样结果
     */
    [[nodiscard]] MotionSample current() const noexcept
    {
        return current_;
    }

    /**
     * @brief 读取已播放的相对时间
     * @return 时间,单位秒
     */
    [[nodiscard]] float elapsed() const noexcept
    {
        return elapsed_;
    }

    /**
     * @brief 读取运行状态
     * @return 当前状态
     */
    [[nodiscard]] RunnerState state() const noexcept
    {
        return state_;
    }

    /**
     * @brief 参考轨迹是否已走完
     * @return true 表示已走完
     */
    [[nodiscard]] bool is_finished() const noexcept
    {
        return state_ == RunnerState::Finished;
    }

private:
    T trajectory_{};                      ///< 当前播放的轨迹
    MotionSample current_{};              ///< 最近一次采样结果
    float elapsed_{0.0f};                 ///< 已播放的相对时间
    RunnerState state_{RunnerState::Idle};    ///< 运行状态
};

/**
 * @brief 无法直达时的处理策略
 */
enum class ReplanPolicy : std::uint8_t
{
    DirectOrStop,    ///< 无法直达时先刹停,停稳后再追目标
    DirectOnly       ///< 无法直达时直接返回 Infeasible
};

/**
 * @brief 在线规划器的配置
 */
struct OnlinePlannerParams
{
    KinematicLimits limits{};                    ///< 速度与加速度约束
    ReplanPolicy policy{ReplanPolicy::DirectOrStop};    ///< 无法直达时的处理策略
    float replan_tolerance{1.0e-4f};             ///< 目标变化小于此值时不重建轨迹
};

/**
 * @brief 从当前参考状态出发连续生成梯形轨迹的在线规划器
 */
class OnlinePlanner
{
public:
    /**
     * @brief 用配置构造
     * @param params 配置
     */
    explicit OnlinePlanner(const OnlinePlannerParams &params) noexcept
        : params_{params}
    {
        UNIMUX_ASSERT(std::isfinite(params.limits.max_velocity) &&
                      params.limits.max_velocity > 0.0f);
        UNIMUX_ASSERT(std::isfinite(params.limits.max_acceleration) &&
                      params.limits.max_acceleration > 0.0f);
        UNIMUX_ASSERT(std::isfinite(params.replan_tolerance) &&
                      params.replan_tolerance >= 0.0f);
    }

    /**
     * @brief 显式锚定到给定参考状态
     * @param reference 参考状态
     * @return 成功返回 Ok;状态含非有限分量时返回 InvalidArgument
     * @note 清空目标和轨迹,之后 update 只保持当前状态。
     */
    PlanStatus reset(const MotionState &reference) noexcept
    {
        if (!finite_state(reference))
        {
            return PlanStatus::InvalidArgument;
        }
        sample_ = MotionSample{reference, 0.0f};
        trajectory_ = TrapezoidalTrajectory{};
        target_ = reference.position;
        elapsed_ = 0.0f;
        has_target_ = false;
        is_stopping_ = false;
        is_finished_ = true;
        last_status_ = PlanStatus::Ok;
        return PlanStatus::Ok;
    }

    /**
     * @brief 设置新目标并立即求解
     * @param target 目标位置
     * @return 求解状态
     * @note 新目标被拒绝时保留当前轨迹和游标。
     *       目标变化不超过 replan_tolerance 时不重建,直接返回 Ok。
     */
    PlanStatus set_target(float target) noexcept
    {
        if (!std::isfinite(target))
        {
            return PlanStatus::InvalidArgument;
        }
        if (has_target_ && std::fabs(target - target_) <= params_.replan_tolerance)
        {
            return PlanStatus::Ok;
        }
        last_status_ = rebuild(target);
        if (last_status_ == PlanStatus::Ok)
        {
            target_ = target;
            has_target_ = true;
        }
        return last_status_;
    }

    /**
     * @brief 推进一拍并输出参考样本
     * @param dt 推进量,必须非负
     * @param out 输出参数,写入本拍的参考样本
     * @return 成功返回 Ok;dt 非法返回 InvalidArgument;
     *         刹停后的重建失败时返回对应状态
     * @note 没有目标或已完成时只保持当前状态。
     */
    PlanStatus update(float dt, MotionSample &out) noexcept
    {
        if (!std::isfinite(dt) || dt < 0.0f)
        {
            return PlanStatus::InvalidArgument;
        }

        if (!has_target_ || is_finished_)
        {
            out = sample_;
            return PlanStatus::Ok;
        }

        const float remaining = trajectory_.duration() - elapsed_;
        if (dt < remaining)
        {
            elapsed_ += dt;
        }
        else
        {
            // 直接贴齐终点,避免 float32 累加 elapsed_ + (duration - elapsed_) 差 1 ULP 多停一拍
            elapsed_ = trajectory_.duration();
        }
        sample_ = trajectory_.sample(elapsed_);
        out = sample_;

        if (elapsed_ >= trajectory_.duration())
        {
            if (is_stopping_)
            {
                // 下一个控制周期从静止位置执行后续轨迹。
                is_stopping_ = false;
                last_status_ = rebuild(target_);
                if (last_status_ != PlanStatus::Ok)
                {
                    has_target_ = false;
                    is_finished_ = true;
                    return last_status_;
                }
            }
            else
            {
                is_finished_ = true;
            }
        }
        return PlanStatus::Ok;
    }

    /**
     * @brief 读取本拍的参考样本
     * @return 最近一次参考样本
     */
    [[nodiscard]] MotionSample current() const noexcept
    {
        return sample_;
    }

    /**
     * @brief 是否已到达目标
     * @return true 表示已完成
     */
    [[nodiscard]] bool is_finished() const noexcept
    {
        return is_finished_;
    }

    /**
     * @brief 读取最近一次求解状态
     * @return 状态码
     */
    [[nodiscard]] PlanStatus last_status() const noexcept
    {
        return last_status_;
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
     * @brief 从当前参考样本重建轨迹
     * @param target 目标位置
     * @return 求解状态
     * @note 无直达解且策略为 DirectOrStop 时改用刹停;刹停成功则等待停稳后再追目标。
     */
    PlanStatus rebuild(float target) noexcept
    {
        TrapezoidalTrajectory candidate;
        PlanStatus status = TrapezoidalTrajectory::plan(sample_.state, target, params_.limits, candidate);
        bool should_stop = false;
        if (status == PlanStatus::Infeasible && params_.policy == ReplanPolicy::DirectOrStop)
        {
            status = TrapezoidalTrajectory::plan_stop(sample_.state, params_.limits, candidate);
            should_stop = status == PlanStatus::Ok;
        }
        if (status == PlanStatus::Ok)
        {
            trajectory_ = candidate;
            elapsed_ = 0.0f;
            is_stopping_ = should_stop;
            is_finished_ = trajectory_.duration() == 0.0f && !is_stopping_;
            sample_ = trajectory_.sample(0.0f);
        }
        return status;
    }

    OnlinePlannerParams params_{};        ///< 配置副本
    TrapezoidalTrajectory trajectory_{};    ///< 当前轨迹
    MotionSample sample_{};               ///< 当前参考样本
    float target_{0.0f};                  ///< 当前目标位置
    float elapsed_{0.0f};                 ///< 当前轨迹已播放的时间
    bool has_target_{false};              ///< 是否有目标
    bool is_stopping_{false};             ///< 是否正在执行刹停
    bool is_finished_{true};              ///< 是否已完成
    PlanStatus last_status_{PlanStatus::Ok};    ///< 最近一次求解状态
};
}    // namespace unimux::algorithm
