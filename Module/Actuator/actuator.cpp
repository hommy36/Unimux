#include "Actuator/actuator.hpp"

#include "Math/math.hpp"
#include "assert.hpp"

#include <cmath>

namespace unimux::module
{
namespace
{
void validate(const ActuatorParams &params)
{
    UNIMUX_ASSERT(std::isfinite(params.torque_limit_nm) && params.torque_limit_nm > 0.0f);
    UNIMUX_ASSERT(std::isfinite(params.velocity_limit_radps) && params.velocity_limit_radps > 0.0f);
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
                    params.velocity_gains.kd, -params.torque_limit_nm,
                    params.torque_limit_nm},
      position_pid_{params.position_gains.kp, params.position_gains.ki,
                    params.position_gains.kd, -params.velocity_limit_radps,
                    params.velocity_limit_radps}
{
    validate(params_);
}

core::Status Actuator::update(const ActuatorTarget &target, const device::MotorFeedback &feedback,
                              core::TimePoint now, float dt) noexcept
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
    if (!std::isfinite(dt) || dt <= 0.0f)
    {
        command_ = ActuatorCommand{};
        return {core::StatusCode::InvalidArgument, core::Source::Module};
    }

    // 单圈角展开成多圈。DJI 给 0~2π,其余多为 -π~π,
    // 一律按最短角差累加,跨零点时不会跳一圈。
    if (!has_feedback_)
    {
        position_multi_turn_rad_ = feedback.position_rad;
        has_feedback_ = true;
    }
    else
    {
        position_multi_turn_rad_ +=
            algorithm::wrap_pi(feedback.position_rad - last_single_turn_rad_);
    }
    last_single_turn_rad_ = feedback.position_rad;

    ActuatorCommand command{};

    switch (params_.mode)
    {
        case ActuatorMode::Coast:
            command_ = command;
            return core::Ok;

        case ActuatorMode::Torque:
            command.torque_nm =
                algorithm::clamp(target.torque_nm, -params_.torque_limit_nm, params_.torque_limit_nm);
            break;

        case ActuatorMode::Velocity:
            command.torque_nm =
                velocity_pid_.update(target.velocity_radps, feedback.velocity_radps, dt);
            break;

        case ActuatorMode::Position:
        {
            const float velocity_target =
                position_pid_.update(target.position_rad, position_multi_turn_rad_, dt);
            command.velocity_radps = velocity_target;
            command.torque_nm =
                velocity_pid_.update(velocity_target, feedback.velocity_radps, dt);
            break;
        }

        case ActuatorMode::MIT:
            command.torque_nm =
                algorithm::clamp(target.torque_nm, -params_.torque_limit_nm, params_.torque_limit_nm);
            command.position_rad = target.position_rad;
            command.velocity_radps = target.velocity_radps;
            command.kp = target.kp;
            command.kd = target.kd;
            break;
    }

    if (!std::isfinite(command.torque_nm))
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
}
}    // namespace unimux::module
