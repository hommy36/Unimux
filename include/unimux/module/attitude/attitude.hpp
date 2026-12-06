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
 * @brief 消费一帧合并样本
================================================================================
 */
#pragma once

#include "unimux/algorithm/estimation/filter/vqf.hpp"
#include "unimux/algorithm/math/quaternion.hpp"
#include "unimux/device/sensor/motion/motion.hpp"
#include "unimux/core/status.hpp"
#include "unimux/core/time.hpp"

#include <array>
#include <chrono>

// 姿态模块:把 IMU 观测变成可直接消费的姿态量。
//
// 后端固定用 VQF。原因是双摩擦轮这类高频振动:
//   Mahony / ESKF 先把加速度按实测模长归一化再做叉积/残差,
//   两路 ~100 Hz 振动在除模长这一步混频,差频会变成真实的倾角误差。
//   VQF 先把加速度转到惯性系做低通,再归一化,混频被低通压住。
// 代价是倾角收敛变慢:tauAcc = 3 s 时,静止起转到稳定要十几秒。
//
// 支持三种输入形态,由 MotionSample::fresh 决定本拍喂哪几路:
//   只有陀螺               → 纯积分,横滚/俯仰/偏航都会漂
//   陀螺 + 加速度          → 6D,横滚/俯仰有重力观测,偏航靠陀螺积分缓慢漂移
//   陀螺 + 加速度 + 磁力计 → 9D,偏航由磁航向修正,不再漂
// 三路可以来自不同芯片、不同采样率(参数里三个速率分别对应 VQF 的三个积分步长)。
//
// 只消费样本,不选设备、不读寄存器、不建任务。
namespace unimux::module
{
struct AttitudeParams
{
    // 三个通道各自的采样率,对应 VQF 的三个积分步长。
    // 填传感器实际 ODR;采集频率必须 ≥ 最快通道的 ODR,否则会丢样本,
    // 那种情况下这里应填等效投喂率(即采集频率)。
    float gyro_rate_hz{1000.0f};
    float accel_rate_hz{1000.0f};
    float mag_rate_hz{0.0f};    // 0 = 没有磁力计,只跑 6D

    algorithm::VQFParams vqf{};                                       // 默认 tauAcc = 3 s
    core::Duration online_timeout{std::chrono::milliseconds{20}};    // 多久没有新陀螺判为失效
};

// 模块输出。时间戳取自最后一次成功更新的样本,失效后姿态保留、is_valid 置 false。
struct AttitudeState
{
    algorithm::Quaternion quaternion{};    // 机体系到导航系
    algorithm::EulerZYX euler{};           // 同一姿态的 ZYX 欧拉角
    std::array<core::Radps, 3> gyro_bias{};    // VQF 在线零偏估计
    core::TimePoint timestamp{};
    bool is_valid{false};
    bool is_9d{false};    // true 表示偏航由磁力计修正过
};

class Attitude
{
public:
    explicit Attitude(const AttitudeParams &params = {});

    /**
     * @brief 消费一帧合并样本
     * @note 只看 MotionSample::fresh:本拍没有新陀螺就不推进,用旧数据重复积分
     *       会让角度随调用次数虚增。加速度、磁力计同理,只在自己新鲜时才喂。
     * @param sample 合并样本(通常来自 device::MotionCollector::sample())
     * @return core::Status Ok 表示推进了一拍;NotReady 表示本拍没有新陀螺;
     *         OutOfRange 表示滤波器拒绝了输入
     */
    [[nodiscard]] core::Status update(const device::MotionSample &sample) noexcept;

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
    algorithm::VQF vqf_;
    AttitudeState state_;

    // 是否真的收到过磁力计读数。只看了配置不算:配了 mag_rate_hz 但硬件没接时,
    // 输出应诚实地说「这是 6D」,而不是拿一个没被修正过的 9D 四元数糊过去。
    bool mag_seen_{false};
};
}    // namespace unimux::module
