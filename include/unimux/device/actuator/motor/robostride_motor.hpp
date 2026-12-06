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
 * @brief unimux 库文件:include/unimux/device/actuator/motor/robostride_motor.hpp
================================================================================
 */
#pragma once
#include "unimux/core/status.hpp"
#include "unimux/core/time.hpp"
#include "unimux/core/units.hpp"
#include "unimux/pal/ports/can.hpp"
#include <cstdint>

namespace unimux::device
{
struct RoboStrideMotorConfig
{
    std::uint8_t device_id{0x7FU};
    std::uint8_t master_id{0xFDU};
    core::Duration online_timeout{std::chrono::milliseconds{100}};
    bool is_inverted{false};

    // 下面四项是型号量程,决定编解码比例。手册值:
    //   EL05: 6 Nm, 50 rad/s, Kp 500,  Kd 5
    //   RS04: 120 Nm, 15 rad/s, Kp 5000, Kd 100
    float torque_max_nm{6.0f};
    float velocity_max_radps{50.0f};
    float kp_max{500.0f};
    float kd_max{5.0f};
};

struct RoboStrideMotorFeedback
{
    float position_rad{};
    float velocity_radps{};
    float torque_nm{};
    float temperature_c{};
    std::uint8_t mode{0U};     // 0 复位,1 标定,2 运行
    std::uint8_t fault{0U};    // bit0 欠压,bit1 驱动,bit2 过温,bit3 编码器,bit4 堵转,bit5 未标定
    core::TimePoint timestamp{};
    bool is_valid{};
};

// 灵足时代关节电机的私有 CAN 协议。扩展帧,1 Mbps。
// 运控帧:位置 ±4π、速度与力矩按型号量程、Kp/Kd 按型号量程。
// 力矩前馈在 29 位 ID 的 bit23~8,数据区只有位置/速度/Kp/Kd。
class RoboStrideMotor
{
public:
    static constexpr float POSITION_MAX_RAD = 12.57f;    // 4π,全系一致

    RoboStrideMotor(pal::CANPort &can, const RoboStrideMotorConfig &config) noexcept;

    RoboStrideMotor(const RoboStrideMotor &) = delete;
    RoboStrideMotor &operator=(const RoboStrideMotor &) = delete;
    RoboStrideMotor(RoboStrideMotor &&) = delete;
    RoboStrideMotor &operator=(RoboStrideMotor &&) = delete;

    // 四者都只是发一帧特殊命令,状态原样来自 CAN 发送。
    [[nodiscard]] core::Status enable() noexcept;
    [[nodiscard]] core::Status disable() noexcept;
    [[nodiscard]] core::Status clear_fault() noexcept;
    [[nodiscard]] core::Status set_zero() noexcept;

    // 位置/速度/Kp/Kd 在数据区,力矩在 ID 的 bit23~8。
    // 参数用强类型:这个接口允许被越过 Actuator 直接调用,位置/速度顺序传反
    // 是这里最容易犯的错,靠类型在编译期挡住。
    void set_mit(core::Rad position, core::Radps velocity, core::Nm torque,
                 float kp, float kd) noexcept;

    // 力矩直通:等价于 Kp = Kd = 0 的 MIT。恒返回 true。
    bool set_torque(core::Nm torque) noexcept;

    // 状态原样来自 CAN 发送。
    [[nodiscard]] core::Status send() noexcept;

    bool feed(const pal::CANFrame &frame, core::TimePoint now) noexcept;

    [[nodiscard]] RoboStrideMotorFeedback feedback() const noexcept;
    [[nodiscard]] std::uint32_t feedback_version() const noexcept;
    [[nodiscard]] bool is_online(core::TimePoint now) const noexcept;
    [[nodiscard]] bool is_enabled() const noexcept;
    [[nodiscard]] std::uint8_t device_id() const noexcept;
    [[nodiscard]] std::uint8_t master_id() const noexcept;

private:
    core::Status send_special(std::uint8_t type, const std::uint8_t *data) noexcept;

    pal::CANPort &can_;
    RoboStrideMotorConfig config_;

    RoboStrideMotorFeedback state_{};
    std::uint32_t feedback_version_{0U};

    float target_position_rad_{0.0f};
    float target_velocity_radps_{0.0f};
    float target_torque_nm_{0.0f};
    float target_kp_{0.0f};
    float target_kd_{0.0f};

    bool is_enabled_{false};
};
}    // namespace unimux::device
