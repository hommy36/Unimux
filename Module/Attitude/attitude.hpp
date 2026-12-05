#pragma once

#include "Estimation/Filter/vqf.hpp"
#include "Math/quaternion.hpp"
#include "Sensor/imu.hpp"
#include "status.hpp"
#include "time.hpp"

#include <chrono>

// 姿态模块:把 IMU 观测变成可直接消费的姿态量。
//
// 后端固定用 VQF。原因是双摩擦轮这类高频振动:
//   Mahony / ESKF 先把加速度按实测模长归一化再做叉积/残差,
//   两路 ~100 Hz 振动在除模长这一步混频,差频会变成真实的倾角误差。
//   VQF 先把加速度转到惯性系做低通,再归一化,混频被低通压住。
// 代价是倾角收敛变慢:tauAcc = 3 s 时,静止起转到稳定要十几秒。
//
// 输出是 6D 姿态(陀螺 + 加速度),没有磁力计:
//   横滚/俯仰有重力观测,偏航只靠陀螺积分,会缓慢漂移。
//   需要无漂移偏航时在装配层叠加磁力计或其他航向源,不在本模块内。
//
// 只消费样本,不选设备、不读寄存器、不建任务。
namespace unimux::module
{
struct AttitudeParams
{
    float sample_rate_hz{1000.0f};    // 必须与 IMU 实际输出频率一致
    algorithm::VqfParams vqf{};       // 默认 tauAcc = 3 s
    core::Duration online_timeout{std::chrono::milliseconds{20}};    // 多久没有新样本判为失效
};

// 模块输出。时间戳取自最后一次成功更新的样本,失效后姿态保留、is_valid 置 false。
struct AttitudeState
{
    algorithm::Quaternion quaternion{};        // 机体系到导航系
    algorithm::EulerZyx euler{};               // 同一姿态的 ZYX 欧拉角
    algorithm::Vec3 gyro_bias_radps{};         // VQF 在线零偏估计
    core::TimePoint timestamp{};
    bool is_valid{false};
};

class Attitude
{
public:
    explicit Attitude(const AttitudeParams &params = {});

    // 消费一帧样本。样本无效返回 InvalidArgument,滤波器拒绝输入返回 OutOfRange;
    // 两种情况都不推进滤波器。
    [[nodiscard]] core::Status update(const device::ImuSample &sample) noexcept;

    // 没有新样本时也要每拍调用:超过 online_timeout 未更新会把输出置为失效。
    // 姿态值保留,避免上层读到被清零的角度。
    void expire(core::TimePoint now) noexcept;

    [[nodiscard]] const AttitudeState &state() const noexcept
    {
        return state_;
    }

    // 姿态与滤波器状态一起回到初始值。参数不变。
    void reset() noexcept;

private:
    AttitudeParams params_;
    algorithm::Vqf vqf_;
    AttitudeState state_;
};
}    // namespace unimux::module
