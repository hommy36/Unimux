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
 * @brief unimux 库文件:module/actuator/actuator.cpp
================================================================================
 */
#include "unimux/module/actuator/actuator.hpp"

#include "unimux/algorithm/math/math.hpp"
#include "unimux/core/assert.hpp"

#include <chrono>
#include <cmath>

namespace unimux::module
{
namespace
{
void validate(const ActuatorParams &params)
{
    UNIMUX_ASSERT(std::isfinite(params.torque_limit.nm) && params.torque_limit.nm > 0.0f);
    UNIMUX_ASSERT(std::isfinite(params.velocity_limit.radps) && params.velocity_limit.radps > 0.0f);
    UNIMUX_ASSERT(std::isfinite(params.velocity_gains.kp) &&
                  std::isfinite(params.velocity_gains.ki) &&
                  std::isfinite(params.velocity_gains.kd));
    UNIMUX_ASSERT(std::isfinite(params.position_gains.kp) &&
                  std::isfinite(params.position_gains.ki) &&
                  std::isfinite(params.position_gains.kd));
    UNIMUX_ASSERT(params.online_timeout.count() > 0);
}
}    // namespace

Actuator::Actuator(const ActuatorParams &params)
    : params_{params},
      velocity_pid_{params.velocity_gains.kp, params.velocity_gains.ki,
                    params.velocity_gains.kd, -params.torque_limit.nm,
                    params.torque_limit.nm},
      position_pid_{params.position_gains.kp, params.position_gains.ki,
                    params.position_gains.kd, -params.velocity_limit.radps,
                    params.velocity_limit.radps}
{
    validate(params_);
}

core::Status Actuator::update(const ActuatorTarget &target, const device::MotorFeedback &feedback,
                              core::TimePoint now, core::Duration dt) noexcept
{
    if (!feedback.is_valid)
    {
        command_ = ActuatorCommand{};
        return {core::StatusCode::NotReady, core::Source::Module};
    }
    if (core::is_stale(feedback.timestamp, now, params_.online_timeout))
    {
        // 超时离线时同步清空 PID 积分与微分历史,避免电机恢复上线瞬间产生积分猛冲
        velocity_pid_.reset();
        position_pid_.reset();
        command_ = ActuatorCommand{};
        return {core::StatusCode::Timeout, core::Source::Module};
    }

    const bool uses_pid =
        (params_.mode == ActuatorMode::Velocity || params_.mode == ActuatorMode::Position);
    const bool is_repeat_frame =
        (feedback.version != 0U && feedback.version == last_feedback_version_);
    // 闭环 PID 模式下拒绝重复反馈帧,防止同一段 dt 累加两次积分;
    // 直通模式(Coast / Torque / MIT)不运行 PID,必须放行新目标(例如紧急 0 Nm 停机指令)。
    if (uses_pid && is_repeat_frame)
    {
        return {core::StatusCode::NotReady, core::Source::Module};
    }
    // 控制律按秒工作,边界上换算一次;Duration 是整数微秒,不会有累加漂移。
    const float dt_s = std::chrono::duration<float>{dt}.count();
    if (!std::isfinite(dt_s) || dt_s <= 0.0f)
    {
        command_ = ActuatorCommand{};
        return {core::StatusCode::InvalidArgument, core::Source::Module};
    }

    const float ratio = (std::isfinite(params_.reduction_ratio) && params_.reduction_ratio > 0.0f)
                            ? params_.reduction_ratio
                            : 1.0f;

    // 仅在新反馈到达(非重复帧)时更新版本号与多圈展开,避免同一帧被重复累加。
    if (!is_repeat_frame)
    {
        last_feedback_version_ = feedback.version;
        if (params_.position_kind == PositionFeedbackKind::Continuous)
        {
            position_multi_turn_rad_ = feedback.position.rad / ratio;
            has_feedback_ = true;
        }
        else if (!has_feedback_)
        {
            position_multi_turn_rad_ = feedback.position.rad / ratio;
            has_feedback_ = true;
        }
        else
        {
            position_multi_turn_rad_ +=
                algorithm::wrap_pi(feedback.position.rad - last_single_turn_rad_) / ratio;
        }
        last_single_turn_rad_ = feedback.position.rad;
    }

    ActuatorCommand command{};

    switch (params_.mode)
    {
        case ActuatorMode::Coast:
            command_ = command;
            return core::Ok;

        case ActuatorMode::Torque:
            command.torque = core::Nm{algorithm::clamp(target.torque.nm, -params_.torque_limit.nm,
                                                       params_.torque_limit.nm)};
            break;

        case ActuatorMode::Velocity:
            command.torque =
                core::Nm{velocity_pid_.update(target.velocity.radps, feedback.velocity.radps, dt_s)};
            break;

        case ActuatorMode::Position:
        {
            const float velocity_target =
                position_pid_.update(target.position.rad, position_multi_turn_rad_, dt_s);
            command.velocity = core::Radps{velocity_target};
            command.torque =
                core::Nm{velocity_pid_.update(velocity_target, feedback.velocity.radps, dt_s)};
            break;
        }

        case ActuatorMode::MIT:
            if (!std::isfinite(target.position.rad) || !std::isfinite(target.velocity.radps) ||
                !std::isfinite(target.torque.nm) || !std::isfinite(target.kp) ||
                !std::isfinite(target.kd))
            {
                command_ = ActuatorCommand{};
                return {core::StatusCode::OutOfRange, core::Source::Module};
            }
            command.torque = core::Nm{algorithm::clamp(target.torque.nm, -params_.torque_limit.nm,
                                                       params_.torque_limit.nm)};
            command.position = target.position;
            command.velocity = target.velocity;
            command.kp = target.kp;
            command.kd = target.kd;
            break;
    }

    if (!std::isfinite(command.torque.nm))
    {
        command_ = ActuatorCommand{};
        return {core::StatusCode::OutOfRange, core::Source::Module};
    }

    command.is_active = true;
    command_ = command;
    return core::Ok;
}

void Actuator::set_mode(ActuatorMode mode) noexcept
{
    if (mode == params_.mode)
    {
        return;
    }

    params_.mode = mode;
    velocity_pid_.reset();
    position_pid_.reset();
    command_ = ActuatorCommand{};
}

void Actuator::reset() noexcept
{
    velocity_pid_.reset();
    position_pid_.reset();
    command_ = ActuatorCommand{};
    position_multi_turn_rad_ = 0.0f;
    last_single_turn_rad_ = 0.0f;
    has_feedback_ = false;
    last_feedback_version_ = 0U;
}
}    // namespace unimux::module
