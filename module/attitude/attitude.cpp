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
 * @brief 三轴强类型 → algorithm::Vec3
================================================================================
 */
#include "unimux/module/attitude/attitude.hpp"

#include "unimux/core/assert.hpp"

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

/**
 * @brief 三轴强类型 → algorithm::Vec3
 * @note 强类型的解包点只有这三个函数,Algorithm 层继续用裸 float
 */
algorithm::Vec3 to_vec3(const std::array<core::Radps, 3> &axis) noexcept
{
    return {axis[0].radps, axis[1].radps, axis[2].radps};
}

algorithm::Vec3 to_vec3(const std::array<core::Mps2, 3> &axis) noexcept
{
    return {axis[0].mps2, axis[1].mps2, axis[2].mps2};
}

algorithm::Vec3 to_vec3(const std::array<core::uT, 3> &axis) noexcept
{
    return {axis[0].ut, axis[1].ut, axis[2].ut};
}
}    // namespace

Attitude::Attitude(const AttitudeParams &params)
    : params_{params},
      // 磁力计没配时 VQF 仍要求一个正的步长;反正 update_mag 永远不会被调用,
      // 传陀螺周期只是为了满足构造断言。
      vqf_{sample_period(params.gyro_rate_hz), sample_period(params.accel_rate_hz),
           params.mag_rate_hz > 0.0f ? sample_period(params.mag_rate_hz)
                                     : sample_period(params.gyro_rate_hz),
           params.vqf}
{
    UNIMUX_ASSERT(params_.online_timeout.count() > 0);
    UNIMUX_ASSERT(std::isfinite(params_.gyro_rate_hz) && params_.gyro_rate_hz > 0.0f);
    UNIMUX_ASSERT(std::isfinite(params_.accel_rate_hz) && params_.accel_rate_hz > 0.0f);
    UNIMUX_ASSERT(std::isfinite(params_.mag_rate_hz) && params_.mag_rate_hz >= 0.0f);
}

core::Status Attitude::update(const device::MotionSample &sample) noexcept
{
    using device::MotionChannels;
    using core::Source;
    using core::StatusCode;

    // 样本本身标记为无效(驱动读失败、离线)时直接拒绝:那是来源出错,
    // 和「这一拍没有新数据」不是同一件事。
    if (!sample.is_valid)
    {
        return {StatusCode::InvalidArgument, Source::Module};
    }

    // 陀螺是积分的主输入。这一拍没有新陀螺就什么都不做:
    // 拿旧数据重复积分会让角度随调用次数虚增,比不更新更糟。
    if (!device::has(sample.fresh, MotionChannels::Gyro))
    {
        return {StatusCode::NotReady, Source::Module};
    }

    const algorithm::Vec3 gyro{to_vec3(sample.gyro)};
    if (!vqf_.update_gyro(gyro))
    {
        return {StatusCode::OutOfRange, Source::Module};
    }

    // 加速度无效时只保留陀螺积分结果,不要把整帧丢掉
    if (device::has(sample.fresh, MotionChannels::Accel))
    {
        (void)vqf_.update_accel(to_vec3(sample.accel));
    }

    // 磁力计必须在陀螺/加速度之后:update_mag 用 6D 四元数把磁场转到地球系。
    if (params_.mag_rate_hz > 0.0f && device::has(sample.fresh, MotionChannels::Mag))
    {
        if (vqf_.update_mag(to_vec3(sample.mag)))
        {
            mag_seen_ = true;
        }
    }

    const algorithm::Quaternion attitude = mag_seen_ ? vqf_.quat_9d() : vqf_.quat_6d();
    state_.quaternion = attitude;
    state_.euler = algorithm::quat_to_euler(attitude);

    const algorithm::Vec3 bias = vqf_.bias();
    state_.gyro_bias = {core::Radps{bias.x}, core::Radps{bias.y}, core::Radps{bias.z}};

    state_.timestamp = sample.timestamp;
    state_.is_valid = true;
    state_.is_9d = mag_seen_;
    return core::Ok;
}

void Attitude::expire(core::TimePoint now) noexcept
{
    if (state_.is_valid && core::is_stale(state_.timestamp, now, params_.online_timeout))
    {
        state_.is_valid = false;
    }
}

void Attitude::reset() noexcept
{
    vqf_.reset();
    state_ = AttitudeState{};
    mag_seen_ = false;
}
}    // namespace unimux::module
