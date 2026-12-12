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
 * @file actuator.hpp
 * @brief 执行器控制律:目标与反馈合成电机命令。
 * @date 2026-12-06
 * @details 控制律放在这里,协议放在 Device:只有大疆的反馈是统一的 MotorFeedback(
 *          单圈位置、输出端速度、电流)。达妙、灵足、宇树舵机各自有反馈结构体,
 *          多出故障字、模式、母线电压这类型号专属字段,装配层要把它们转成
 *          MotorFeedback 再喂给 Actuator。命令侧四个驱动归一到同一个五元组:
 *          力矩、位置、速度、Kp、Kd。
 * @details 驱动侧统一提供 set_torque 与 set_mit:大疆没有板载 PD,set_mit 用反馈做
 *          软件 PD,set_torque 按力矩常数折算电流;达妙、宇树舵机原生命中 MIT;
 *          灵足 EL05 / RS 的力矩前馈在运控帧 ID 的 bit23~8,数据区放位置、速度、Kp、Kd。
 * @note 单圈位置在这里展开成多圈。Device 层只报单圈角,多圈是控制语义,
 *       不该让每个驱动各写一遍。
 * @note 不持有设备、不建任务、不发 CAN。update 只算,发送由装配层决定。
 */

/**
 * @namespace unimux::module
 * @brief 可直接装配的功能模块,把设备观测转成上层可消费的量。
 * @details 建立在 Device 之上:System 提供运行时服务,Device 提供芯片与协议,
 *          Module 提供控制律与状态估计。不选设备、不读寄存器、不建任务。
 */
#pragma once

#include "unimux/algorithm/controller/pid.hpp"
#include "unimux/device/actuator/motor/motor.hpp"
#include "unimux/core/status.hpp"
#include "unimux/core/time.hpp"

#include <cstdint>

namespace unimux::module
{
/**
 * @brief 执行器工作模式
 */
enum class ActuatorMode : std::uint8_t
{
    Coast = 0,    ///< 不输出,上层应失能或滑行
    Torque,       ///< 直出力矩
    Velocity,     ///< 速度环转为力矩
    Position,     ///< 位置环输出速度目标,再经速度环转为力矩
    MIT,          ///< 位置、速度、Kp、Kd 透传,力矩由电机内部 PD 计算
};

/**
 * @brief 一组 PID 增益
 */
struct ActuatorGains
{
    float kp{0.0f};    ///< 比例增益
    float ki{0.0f};    ///< 积分增益
    float kd{0.0f};    ///< 微分增益
};

/**
 * @brief 位置反馈编码方式
 */
enum class PositionFeedbackKind : std::uint8_t
{
    SingleTurn = 0,    ///< 单圈角(如 DJI 0..2π 或 -π..π),需要按最短角差 wrap_pi 展开成多圈
    Continuous,        ///< 连续/多圈或非 2π 整数倍范围(如达妙 ±12.5 rad、灵足 ±4π、宇树 32 位累计角),不做 wrap_pi 展开
};

/**
 * @brief 执行器配置
 */
struct ActuatorParams
{
    ActuatorMode mode{ActuatorMode::Coast};    ///< 初始工作模式
    ActuatorGains velocity_gains{};            ///< 速度环增益
    ActuatorGains position_gains{};            ///< 位置环增益
    core::Nm torque_limit{10.0f};              ///< 速度环输出限幅,也是力矩模式的手动限幅
    core::Radps velocity_limit{30.0f};         ///< 位置环输出限幅
    float reduction_ratio{1.0f};               ///< 位置反馈减速比(>0):位置为转子端单圈角时传入电机减速比折算到输出轴,输出轴反馈保持 1.0
    PositionFeedbackKind position_kind{PositionFeedbackKind::SingleTurn};    ///< 位置反馈编码方式
    core::Duration online_timeout{core::ms{100}};    ///< 超过此时长没有新反馈判为离线
};

/**
 * @brief 单拍目标
 * @note 只用当前模式需要的字段,其余忽略。
 */
struct ActuatorTarget
{
    core::Nm torque{};        ///< 目标力矩
    core::Radps velocity{};   ///< 目标速度
    core::Rad position{};     ///< 目标多圈位置(输出轴),首帧为初始角展开,可正可负
    float kp{0.0f};           ///< MIT 位置增益,裸 float:标度取决于电机内部 PD
    float kd{0.0f};           ///< MIT 速度增益,裸 float
};

/**
 * @brief 单拍输出命令
 * @note is_active 为 false 时其余字段无意义,上层应视为不输出。
 */
struct ActuatorCommand
{
    core::Nm torque{};        ///< 力矩指令
    core::Rad position{};     ///< 多圈位置
    core::Radps velocity{};   ///< 速度指令
    float kp{0.0f};           ///< MIT 位置增益
    float kd{0.0f};           ///< MIT 速度增益
    bool is_active{false};    ///< 本拍是否有有效输出
};

/**
 * @brief 执行器控制律
 * @details 按 ActuatorParams::mode 选择环路:力矩直出、速度环、位置环串速度环,
 *          或把位置、速度、增益透传给电机内部 PD。单圈反馈在这里展开成多圈位置。
 */
class Actuator
{
public:
    /**
     * @brief 构造执行器
     * @param params 初始配置,内部保存一份副本
     */
    explicit Actuator(const ActuatorParams &params);

    /**
     * @brief 推进一拍,把目标与反馈合成命令
     * @details 反馈无效返回 NotReady,超过 online_timeout 返回 Timeout,
     *          dt 非法返回 InvalidArgument,计算结果非有限返回 OutOfRange;
     *          这些情况下命令置为不输出。Coast 模式返回 Ok,但 is_active 为 false。
     * @details 反馈仍在 online_timeout 内且 version 与上一拍相同时返回 NotReady,
     *          命令保持上一拍的值不清空:重复帧不是故障,清零会让力矩在两帧之间掉一拍。
     *          反馈超时优先于重复帧判定,返回 Timeout 并清空命令。
     *          version 为 0 表示装配层没填版本,不做这项检查。
     * @param target 本拍目标,只用当前模式需要的字段
     * @param feedback 驱动侧反馈,单圈位置在此展开为多圈
     * @param now 采样时刻
     * @param dt 距上一拍的时长
     * @return 计算状态
     * @note dt 用 core::Duration 而不是 float:它和 target 里的量并排出现,
     *       裸 float 会让「1 ms 当 1 s 传」这类错误编译器一声不响。
     */
    [[nodiscard]] core::Status update(const ActuatorTarget &target,
                                      const device::MotorFeedback &feedback,
                                      core::TimePoint now, core::Duration dt) noexcept;

    /**
     * @brief 切换工作模式
     * @param mode 新模式
     * @note 切换会清积分,避免上一模式积累的积分带进新环路。
     */
    void set_mode(ActuatorMode mode) noexcept;

    /**
     * @brief 读取当前工作模式
     * @return 当前模式
     */
    [[nodiscard]] ActuatorMode mode() const noexcept
    {
        return params_.mode;
    }

    /**
     * @brief 读取最近一拍生成的命令
     * @return 命令的只读引用
     */
    [[nodiscard]] const ActuatorCommand &command() const noexcept
    {
        return command_;
    }

    /**
     * @brief 读取展开后的多圈位置(已按 reduction_ratio 折算到输出轴)
     * @return 多圈位置,首帧取初始单圈角折算值并按最短角差累计,可正可负
     */
    [[nodiscard]] core::Rad position_multi_turn() const noexcept
    {
        return core::Rad{position_multi_turn_rad_};
    }

    /**
     * @brief 回到构造后的状态
     * @note 清空积分、命令与多圈累计,配置不变。
     */
    void reset() noexcept;

private:
    ActuatorParams params_;    ///< 配置副本
    algorithm::PID velocity_pid_;    ///< 速度环
    algorithm::PID position_pid_;    ///< 位置环

    ActuatorCommand command_{};             ///< 最近一拍的命令
    float position_multi_turn_rad_{0.0f};    ///< 展开后的多圈位置
    float last_single_turn_rad_{0.0f};       ///< 上一拍的单圈位置,用于展开
    bool has_feedback_{false};               ///< 是否已经收到过反馈
    std::uint32_t last_feedback_version_{0U};    ///< 上一拍的反馈版本号
};
}    // namespace unimux::module
