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
 * @brief unimux 库文件:include/unimux/device/actuator/motor/dji_motor.hpp
================================================================================
 */
#pragma once
#include "unimux/core/status.hpp"
#include "unimux/core/time.hpp"
#include "unimux/device/actuator/motor/motor.hpp"
#include "unimux/pal/ports/can.hpp"
#include <cstddef>
#include <cstdint>

namespace unimux::device
{
// 大疆电机型号参数。command_id_low 对应 ID 1~4,command_id_high 对应 ID 5~8。
struct DJIMotorType
{
    std::uint16_t feedback_base;
    std::uint16_t command_id_low;
    std::uint16_t command_id_high;
    float reduction_ratio;
    float current_max_a;
    float current_raw_max;
    float torque_constant_nm_per_a;    // 输出轴力矩常数,按电流折算
};

inline constexpr DJIMotorType M3508{0x200U, 0x200U, 0x1FFU, 1.0f, 20.0f, 16384.0f, 0.3f};
inline constexpr DJIMotorType M3508P19{0x200U, 0x200U, 0x1FFU, 19.2032f, 20.0f, 16384.0f, 0.3f};
inline constexpr DJIMotorType M2006{0x200U, 0x200U, 0x1FFU, 36.0f, 10.0f, 10000.0f, 0.18f};
inline constexpr DJIMotorType GM6020{0x204U, 0x1FEU, 0x2FEU, 1.0f, 3.0f, 16384.0f, 0.741f};

struct DJIMotorConfig
{
    DJIMotorType type{M3508};
    std::uint8_t device_id{1U};    // 1~8,决定反馈 ID 和命令槽位
    bool is_inverted{false};
    core::Duration online_timeout{std::chrono::milliseconds{100}};
};

// 单台大疆电机:解析反馈帧、保存目标电流。命令帧由 DJIMotorBus 统一打包。
class DJIMotor
{
public:
    explicit DJIMotor(const DJIMotorConfig &config) noexcept;

    DJIMotor(const DJIMotor &) = delete;
    DJIMotor &operator=(const DJIMotor &) = delete;
    DJIMotor(DJIMotor &&) = delete;
    DJIMotor &operator=(DJIMotor &&) = delete;

    // 反馈帧 ID 匹配时解析并返回 true,否则返回 false 且不修改状态。
    bool feed(const pal::CANFrame &frame, core::TimePoint now) noexcept;

    // 未使能时目标电流恒为 0。大疆没有使能帧,这里只改本地标志,恒返回 true。
    bool enable() noexcept;
    bool disable() noexcept;

    // 目标电流,超出型号上限时钳位。
    void set_current_a(float current_a) noexcept;

    // 力矩直通:按型号力矩常数折算成电流。型号常数未配置时返回 false。
    bool set_torque(core::Nm torque) noexcept;

    // 软件 MIT:力矩 = Kp·位置误差 + Kd·速度误差 + 力矩前馈,再折算成电流。
    // 位置、速度、力矩都是输出轴量;大疆没有板载 PD,所以必须用反馈现算。
    // 参数用强类型:这个接口允许被越过 Actuator 直接调用,位置/速度顺序传反
    // 是这里最容易犯的错,靠类型在编译期挡住。
    void set_mit(core::Rad position, core::Radps velocity, core::Nm torque,
                 float kp, float kd) noexcept;

    // 转子侧多圈角,由反馈逐帧累加,上电位置为 0。
    [[nodiscard]] core::Rad position_multi_turn() const noexcept;

    [[nodiscard]] MotorFeedback feedback() const noexcept;
    [[nodiscard]] std::uint32_t feedback_version() const noexcept;
    [[nodiscard]] bool is_online(core::TimePoint now) const noexcept;
    [[nodiscard]] bool is_enabled() const noexcept;

    [[nodiscard]] std::uint8_t device_id() const noexcept;
    [[nodiscard]] std::uint16_t feedback_id() const noexcept;
    [[nodiscard]] std::uint16_t command_id() const noexcept;
    [[nodiscard]] std::uint8_t slot() const noexcept;    // 组内 1~4
    [[nodiscard]] std::int16_t command_raw() const noexcept;
    [[nodiscard]] float target_current_a() const noexcept;

private:
    DJIMotorConfig config_;
    std::uint16_t feedback_id_{0U};
    std::uint16_t command_id_{0U};
    std::uint8_t slot_{0U};

    MotorFeedback state_{};
    std::uint32_t feedback_version_{0U};
    float target_current_a_{0.0f};

    float position_multi_turn_rad_{0.0f};
    float last_position_rad_{0.0f};
    bool has_position_{false};

    bool is_enabled_{false};
};

// 一个大疆命令帧对应 4 台电机。总线按命令 ID 自动分组,最多 8 台。
class DJIMotorBus
{
public:
    explicit DJIMotorBus(pal::CANPort &can) noexcept;

    DJIMotorBus(const DJIMotorBus &) = delete;
    DJIMotorBus &operator=(const DJIMotorBus &) = delete;

    // 注册电机。ID 越界返回 InvalidArgument,组内槽位冲突返回 Busy,超过 8 台返回 Overflow。
    [[nodiscard]] core::Status add(DJIMotor &motor) noexcept;

    // 按命令 ID 分组打包并发送。任一帧发送失败时返回第一个失败状态,其余帧仍会尝试发出。
    [[nodiscard]] core::Status send() noexcept;

    [[nodiscard]] std::size_t count() const noexcept;

private:
    struct Entry
    {
        DJIMotor *motor{nullptr};
        std::uint16_t command_id{0U};
        std::uint8_t slot{0U};
    };

    pal::CANPort &can_;
    Entry entries_[8]{};
    std::size_t count_{0U};
};
}    // namespace unimux::device
