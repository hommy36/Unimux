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
 * @brief unimux 库文件:include/unimux/device/actuator/motor/unitree_servo.hpp
================================================================================
 */
#pragma once
#include "unimux/core/status.hpp"
#include "unimux/core/time.hpp"
#include "unimux/core/units.hpp"
#include "unimux/pal/ports/uart.hpp"
#include <cstdint>

namespace unimux::device
{
struct UnitreeServoConfig
{
    std::uint8_t device_id{0U};    // 0~14,15 为广播
    core::Duration online_timeout{std::chrono::milliseconds{100}};
    bool is_inverted{false};
};

struct UnitreeServoFeedback
{
    float position_rad{};      // 转子角度,上电后累计
    float velocity_radps{};    // 转子角速度
    float torque_nm{};         // 转子力矩
    float voltage_v{};
    std::int8_t case_temperature_c{0};
    std::uint8_t winding_temperature_c{0U};
    std::uint32_t fault{0U};
    std::uint8_t warning{0U};
    std::uint16_t output_encoder{0U};    // 输出端 13 位编码器
    std::uint8_t mode{0U};               // 0 锁定,1 FOC 闭环
    bool is_protect_triggered{false};    // 设备侧 1 s 命令超时保护已触发
    core::TimePoint timestamp{};
    bool is_valid{};
};

// 宇树 J288/S288 数字舵机。单总线半双工,6 Mbps 8N1,20 字节命令 / 26 字节应答。
// 协议中的位置、速度、力矩、刚度都是转子端量,输出端需除以减速比 288.35。
class UnitreeServo
{
public:
    static constexpr float REDUCTION_RATIO = 288.35f;
    static constexpr std::size_t COMMAND_SIZE = 20U;
    static constexpr std::size_t FEEDBACK_SIZE = 26U;

    UnitreeServo(pal::UARTPort &uart, const UnitreeServoConfig &config) noexcept;

    UnitreeServo(const UnitreeServo &) = delete;
    UnitreeServo &operator=(const UnitreeServo &) = delete;

    // 转子端目标值,角度为转子累计角。参数顺序与 MIT 报文一致。
    // 参数用强类型:这个接口允许被越过 Actuator 直接调用,位置/速度顺序传反
    // 是这里最容易犯的错,靠类型在编译期挡住。
    void set_mit(core::Rad position, core::Radps velocity, core::Nm torque,
                 float kp, float kd) noexcept;

    // 只给力矩:等价于 kp = kd = 0 的 MIT。舵机支持力矩直通,恒返回 true。
    bool set_torque(core::Nm torque) noexcept;

    // 进入 FOC 闭环,恒返回 true。
    bool enable() noexcept;
    // 锁死输出,保持通信。
    bool disable() noexcept;

    // 两帧都尝试发出,返回第一个失败状态。
    [[nodiscard]] core::Status send() noexcept;

    // 解析一帧应答,CRC 失败会自动丢字节重同步。
    bool poll(core::TimePoint now) noexcept;

    [[nodiscard]] UnitreeServoFeedback feedback() const noexcept;
    [[nodiscard]] std::uint32_t feedback_version() const noexcept;
    [[nodiscard]] bool is_online(core::TimePoint now) const noexcept;
    [[nodiscard]] bool is_enabled() const noexcept;
    [[nodiscard]] std::uint8_t device_id() const noexcept;

private:
    core::Status write_command(std::uint8_t status) noexcept;

    pal::UARTPort &uart_;
    UnitreeServoConfig config_;

    UnitreeServoFeedback state_{};
    std::uint32_t feedback_version_{0U};

    float target_torque_nm_{0.0f};
    float target_velocity_radps_{0.0f};
    float target_position_rad_{0.0f};
    float target_kp_{0.0f};
    float target_kd_{0.0f};
    std::uint8_t status_{0U};
};
}    // namespace unimux::device
