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
 * @file attitude.hpp
 * @brief 姿态模块:把 IMU 观测转成可直接消费的姿态量。
 * @date 2026-12-06
 * @details 后端固定用 VQF。原因是双摩擦轮这类高频振动:Mahony 与 ESKF 先把加速度
 *          按实测模长归一化再做叉积或残差,两路约 100 Hz 的振动在除模长这一步混频,
 *          差频会变成真实的倾角误差。VQF 先把加速度转到惯性系做低通,再归一化,
 *          混频被低通压住。代价是倾角收敛变慢:tauAcc 取 3 s 时,静止起转稳定要十几秒。
 * @details 支持三种输入形态,由 MotionSample::fresh 决定本拍喂哪几路:只有陀螺时是
 *          纯积分,横滚、俯仰、偏航都会漂;陀螺加加速度是 6D,横滚与俯仰有重力观测,
 *          偏航靠陀螺积分缓慢漂移;再加磁力计是 9D,偏航由磁航向修正,不再漂。
 *          三路可以来自不同芯片、不同采样率,参数里三个速率分别对应 VQF 的三个积分步长。
 * @note 只消费样本,不选设备、不读寄存器、不建任务。
 */
#pragma once

#include "unimux/algorithm/estimation/filter/vqf.hpp"
#include "unimux/algorithm/math/quaternion.hpp"
#include "unimux/device/sensor/motion/motion.hpp"
#include "unimux/core/status.hpp"
#include "unimux/core/time.hpp"

#include <array>
#include <chrono>

namespace unimux::module
{
/**
 * @brief 姿态模块配置
 * @note 三个速率填传感器实际 ODR。采集频率必须不低于最快通道的 ODR,否则会丢样本,
 *       那种情况下应填等效投喂率,即采集频率本身。
 */
struct AttitudeParams
{
    float gyro_rate_hz{1000.0f};     ///< 陀螺采样率,对应 VQF 一个积分步长
    float accel_rate_hz{1000.0f};    ///< 加速度采样率
    float mag_rate_hz{0.0f};         ///< 磁力计采样率,0 表示没有磁力计,只跑 6D

    algorithm::VQFParams vqf{};                                       ///< VQF 参数,默认 tauAcc 为 3 s
    core::Duration online_timeout{std::chrono::milliseconds{20}};    ///< 多久没有新陀螺判为失效
};

/**
 * @brief 模块输出
 * @note 时间戳取自最后一次成功更新的样本。失效后姿态保留,is_valid 置 false。
 */
struct AttitudeState
{
    algorithm::Quaternion quaternion{};         ///< 机体系到导航系的姿态四元数
    algorithm::EulerZYX euler{};                ///< 同一姿态的 ZYX 欧拉角
    std::array<core::Radps, 3> gyro_bias{};     ///< VQF 在线零偏估计
    core::TimePoint timestamp{};                ///< 最后一次成功更新的采样时刻
    bool is_valid{false};                       ///< 输出是否有效
    bool is_9d{false};                          ///< true 表示偏航由磁力计修正过
};

/**
 * @brief 姿态解算模块
 * @details 持有 VQF 滤波器与自己的输出。输入形态由每拍样本的新鲜标志决定,
 *          不假设三路同时到达。
 */
class Attitude
{
public:
    /**
     * @brief 构造姿态模块
     * @param params 配置,默认值对应纯陀螺加 6D 的常见组合
     */
    explicit Attitude(const AttitudeParams &params = {});

    /**
     * @brief 消费一帧合并样本
     * @note 只看 MotionSample::fresh:本拍没有新陀螺就不推进,用旧数据重复积分
     *       会让角度随调用次数虚增。加速度、磁力计同理,只在自己新鲜时才喂。
     * @param sample 合并样本,通常来自 device::MotionCollector::sample()
     * @return core::Status Ok 表示推进了一拍;NotReady 表示本拍没有新陀螺;
     *         OutOfRange 表示滤波器拒绝了输入
     */
    [[nodiscard]] core::Status update(const device::MotionSample &sample) noexcept;

    /**
     * @brief 超时检查,把失效的输出标记出来
     * @param now 当前时刻
     * @note 没有新样本时也要每拍调用:超过 online_timeout 未更新会把输出置为失效。
     *       姿态值保留,避免上层读到被清零的角度。
     */
    void expire(core::TimePoint now) noexcept;

    /**
     * @brief 读取最近一次解算结果
     * @return 输出的只读引用
     */
    [[nodiscard]] const AttitudeState &state() const noexcept
    {
        return state_;
    }

    /**
     * @brief 回到初始值
     * @note 姿态与滤波器状态一起重置,参数不变。
     */
    void reset() noexcept;

private:
    AttitudeParams params_;    ///< 配置副本
    algorithm::VQF vqf_;       ///< 姿态滤波器
    AttitudeState state_;      ///< 最近一次解算结果

    /// 是否真的收到过磁力计读数
    /// 只看了配置不算:配了 mag_rate_hz 但硬件没接时,输出应诚实地说这是 6D,
    /// 而不是拿一个没被修正过的 9D 四元数糊过去。
    bool mag_seen_{false};
};
}    // namespace unimux::module
