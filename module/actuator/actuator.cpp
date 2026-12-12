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
        command_ = ActuatorCommand{};
        return {core::StatusCode::Timeout, core::Source::Module};
    }
    // 重复帧:这一拍没有新反馈,再算一遍会让积分项按同一段 dt 累加两次。
    // 新鲜度仍在有效期内时,命令保持上一拍的值,不清空。
    if (feedback.version != 0U && feedback.version == last_feedback_version_)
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

    // 版本号在这里才记下:超时或 dt 非法的这一拍不消耗这一帧,
    // 下一拍拿到同一帧仍然按超时或 dt 非法上报,不会变成重复帧。
    last_feedback_version_ = feedback.version;

    const float ratio = (std::isfinite(params_.reduction_ratio) && params_.reduction_ratio > 0.0f)
                            ? params_.reduction_ratio
                            : 1.0f;

    // 单圈角展开成多圈。DJI 给 0~2π,其余多为 -π~π,
    // 一律按最短角差累加,跨零点时不会跳一圈,再按 reduction_ratio 折算到输出轴。
    if (!has_feedback_)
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
