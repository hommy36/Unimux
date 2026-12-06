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
 * @brief unimux 库文件:include/unimux/device/actuator/motor/damiao_motor.hpp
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
// 达妙电机型号参数。速度上限必须与上位机设置一致,否则反馈解析和控制都会算错。
struct DaMiaoMotorType
{
    float position_max_rad;
    float velocity_max_radps;
    float torque_max_nm;
};

inline constexpr DaMiaoMotorType DM4310{12.5f, 30.0f, 10.0f};    // 24 V 版本;48 V 改 velocity 为 50
inline constexpr DaMiaoMotorType DM4340{12.5f, 10.0f, 28.0f};

struct DaMiaoMotorConfig
{
    DaMiaoMotorType type{DM4310};
    std::uint8_t device_id{1U};    // 命令帧 ID
    std::uint8_t master_id{0U};    // 反馈帧 ID
    bool is_inverted{false};
    core::Duration online_timeout{std::chrono::milliseconds{100}};
};

struct DaMiaoMotorFeedback
{
    float position_rad{};
    float velocity_radps{};
    float torque_nm{};
    float mos_temperature_c{};
    float rotor_temperature_c{};
    std::uint8_t fault{};
    core::TimePoint timestamp{};
    bool is_valid{};
};

// 达妙 MIT 协议电机。每台电机独占一个命令 ID,不需要总线打包。
// 设备层只做协议编解码和使能管理,不做 PID。
class DaMiaoMotor
{
public:
    static constexpr float MIT_KP_MAX = 500.0f;
    static constexpr float MIT_KD_MAX = 5.0f;
    static constexpr core::Duration ENABLE_RETRY_INTERVAL{std::chrono::milliseconds{100}};

    explicit DaMiaoMotor(pal::CANPort &can, const DaMiaoMotorConfig &config) noexcept;

    DaMiaoMotor(const DaMiaoMotor &) = delete;
    DaMiaoMotor &operator=(const DaMiaoMotor &) = delete;
    DaMiaoMotor(DaMiaoMotor &&) = delete;
    DaMiaoMotor &operator=(DaMiaoMotor &&) = delete;

    // 三者都只是发一帧特殊命令,状态原样来自 CAN 发送。
    [[nodiscard]] core::Status enable() noexcept;
    [[nodiscard]] core::Status disable() noexcept;
    [[nodiscard]] core::Status clear_fault() noexcept;

    // 缓存 MIT 目标,不发送。未设置的字段保持 0,即零力矩。
    // 参数用强类型:这个接口允许被越过 Actuator 直接调用,位置/速度顺序传反
    // 是这里最容易犯的错,靠类型在编译期挡住。
    void set_mit(core::Rad position, core::Radps velocity, core::Nm torque,
                 float kp, float kd) noexcept;

    // 只给力矩:等价于 kp = kd = 0 的 MIT。达妙支持力矩直通,恒返回 true。
    bool set_torque(core::Nm torque) noexcept;

    // 打包并发送缓存的 MIT。离线时不发 MIT,按 ENABLE_RETRY_INTERVAL 间隔补发使能。
    // 还没到补发时机返回 NotReady;型号量程非法返回 InvalidArgument;其余原样返回 CAN 发送状态。
    [[nodiscard]] core::Status send(core::TimePoint now) noexcept;

    // 反馈帧 ID 匹配时解析并返回 true。
    bool feed(const pal::CANFrame &frame, core::TimePoint now) noexcept;

    [[nodiscard]] DaMiaoMotorFeedback feedback() const noexcept;
    [[nodiscard]] std::uint32_t feedback_version() const noexcept;
    [[nodiscard]] bool is_online(core::TimePoint now) const noexcept;
    [[nodiscard]] bool is_enabled() const noexcept;
    [[nodiscard]] std::uint8_t device_id() const noexcept;
    [[nodiscard]] std::uint8_t master_id() const noexcept;

private:
    core::Status send_special(std::uint8_t command) noexcept;
    bool pack_mit(pal::CANFrame &frame) const noexcept;

    pal::CANPort &can_;
    DaMiaoMotorConfig config_;

    DaMiaoMotorFeedback state_{};
    std::uint32_t feedback_version_{0U};

    float target_position_rad_{0.0f};
    float target_velocity_radps_{0.0f};
    float target_torque_nm_{0.0f};
    float target_kp_{0.0f};
    float target_kd_{0.0f};

    bool is_enabled_{false};
    core::TimePoint last_enable_{};
    bool has_requested_enable_{false};
};
}    // namespace unimux::device
