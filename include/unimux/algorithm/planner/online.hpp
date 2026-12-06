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
 * @brief unimux 库文件:include/unimux/algorithm/planner/online.hpp
================================================================================
 */
#pragma once
#include "unimux/algorithm/planner/motion.hpp"
#include "unimux/algorithm/planner/trapezoidal.hpp"
#include "unimux/core/assert.hpp"

#include <cmath>
#include <concepts>
#include <cstdint>

// 轨迹播放与在线重规划。
// TrajectoryRunner:持有单条轨迹,按相对时间推进。
// OnlinePlanner:在 Runner 之上根据当前参考状态重建轨迹,支持中途换目标。
namespace unimux::algorithm
{
enum class RunnerState : std::uint8_t
{
    Idle,
    Running,
    Finished
};

// 能被 Runner 播放的轨迹应满足的最小接口。
template <typename T>
concept TrajectoryLike = requires(const T &trajectory, float time) {
    { trajectory.sample(time) } -> std::same_as<MotionSample>;
    { trajectory.duration() } -> std::convertible_to<float>;
    { trajectory.is_valid() } -> std::convertible_to<bool>;
};

// 单条轨迹的播放器。按值持有轨迹,只负责时间游标,不决定轨迹形状。
// is_finished 只表示参考轨迹走完,不代表机构到位。
template <TrajectoryLike T>
class TrajectoryRunner
{
public:
    // 验证后安装新轨迹,时间归零。失败时保持原轨迹和游标。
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

    // 推进相对时间并返回样本。已完成时保持终点样本。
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

    [[nodiscard]] MotionSample current() const noexcept
    {
        return current_;
    }
    [[nodiscard]] float elapsed() const noexcept
    {
        return elapsed_;
    }
    [[nodiscard]] RunnerState state() const noexcept
    {
        return state_;
    }
    [[nodiscard]] bool is_finished() const noexcept
    {
        return state_ == RunnerState::Finished;
    }

private:
    T trajectory_{};
    MotionSample current_{};
    float elapsed_{0.0f};
    RunnerState state_{RunnerState::Idle};
};

enum class ReplanPolicy : std::uint8_t
{
    DirectOrStop,    // 无法直达时先刹停,停稳后再追目标
    DirectOnly       // 无法直达时直接返回 infeasible
};

struct OnlinePlannerParams
{
    KinematicLimits limits{};
    ReplanPolicy policy{ReplanPolicy::DirectOrStop};
    float replan_tolerance{1.0e-4f};
};

// 从当前参考状态出发连续生成梯形轨迹的在线规划器。
// 所有操作由同一执行上下文调用。重建从当前参考样本出发，实测状态通过 reset 锚定。
class OnlinePlanner
{
public:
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

    // 显式锚定到给定参考状态。清空目标和轨迹,update 只保持当前状态。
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

    // 立即求解。新目标被拒绝时，保留当前轨迹和游标。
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
        elapsed_ += dt < remaining ? dt : remaining;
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

    [[nodiscard]] MotionSample current() const noexcept
    {
        return sample_;
    }
    [[nodiscard]] bool is_finished() const noexcept
    {
        return is_finished_;
    }
    [[nodiscard]] PlanStatus last_status() const noexcept
    {
        return last_status_;
    }

private:
    [[nodiscard]] static bool finite_state(const MotionState &state) noexcept
    {
        return std::isfinite(state.position) && std::isfinite(state.velocity) &&
               std::isfinite(state.acceleration);
    }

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

    OnlinePlannerParams params_{};
    TrapezoidalTrajectory trajectory_{};
    MotionSample sample_{};
    float target_{0.0f};
    float elapsed_{0.0f};
    bool has_target_{false};
    bool is_stopping_{false};
    bool is_finished_{true};
    PlanStatus last_status_{PlanStatus::Ok};
};
}    // namespace unimux::algorithm
