#include "Attitude/attitude.hpp"

#include "assert.hpp"

#include <cmath>

namespace unimux::module
{
namespace
{
float sample_period(float rate_hz)
{
    UNIMUX_ASSERT(std::isfinite(rate_hz) && rate_hz > 0.0f);
    return 1.0f / rate_hz;
}
}    // namespace

Attitude::Attitude(const AttitudeParams &params)
    : params_{params},
      vqf_{sample_period(params.sample_rate_hz), params.vqf}
{
    UNIMUX_ASSERT(params_.online_timeout.count() > 0);
}

core::Status Attitude::update(const device::IMUSample &sample) noexcept
{
    if (!sample.is_valid)
    {
        return {core::StatusCode::InvalidArgument, core::Source::Module};
    }

    const algorithm::Vec3 gyro{sample.gyro_radps[0], sample.gyro_radps[1],
                               sample.gyro_radps[2]};
    const algorithm::Vec3 accel{sample.accel_mps2[0], sample.accel_mps2[1],
                                sample.accel_mps2[2]};

    if (!vqf_.update_gyro(gyro))
    {
        return {core::StatusCode::OutOfRange, core::Source::Module};
    }
    // 加速度无效时只保留陀螺积分结果,不要把整帧丢掉
    vqf_.update_accel(accel);

    const algorithm::Quaternion attitude = vqf_.quat_6d();
    state_.quaternion = attitude;
    state_.euler = algorithm::quat_to_euler(attitude);
    state_.gyro_bias_radps = vqf_.bias();
    state_.timestamp = sample.timestamp;
    state_.is_valid = true;
    return core::Ok;
}

void Attitude::expire(core::TimePoint now) noexcept
{
    if (state_.is_valid && core::is_stale(state_.timestamp, now, params_.online_timeout))
    {
        // 掉线期间保留最后姿态,只把有效性关掉,避免上层用到过期的角度
        state_.is_valid = false;
    }
}

void Attitude::reset() noexcept
{
    vqf_.reset();
    state_ = AttitudeState{};
}
}    // namespace unimux::module
