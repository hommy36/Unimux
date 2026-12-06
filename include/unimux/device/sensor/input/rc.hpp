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
 * @brief unimux 库文件:include/unimux/device/sensor/input/rc.hpp
================================================================================
 */
#pragma once
#include "unimux/core/time.hpp"
#include "unimux/pal/ports/uart.hpp"
#include <cstdint>

namespace unimux::device
{
enum class RCProtocol : std::uint8_t
{
    DBUS = 0,    // 大疆 DR16,18 字节
    SBUS = 1,    // Futaba SBUS / 天地飞 WBUS,25 字节
};

struct RCConfig
{
    RCProtocol protocol{RCProtocol::DBUS};
    core::Duration online_timeout{std::chrono::milliseconds{100}};
};

struct RCState
{
    float channel[16]{};    // 归一化 -1~1,DBUS 只填前 4 个
    float wheel{0.0f};      // DBUS 滚轮,归一化 -1~1
    float s1{0.0f};         // 三档开关,1/2/3
    float s2{0.0f};
    std::int16_t mouse_x{0};
    std::int16_t mouse_y{0};
    std::int16_t mouse_z{0};
    bool is_left_clicked{false};
    bool is_right_clicked{false};
    std::uint16_t keyboard{0U};    // 16 位键盘位图
    bool is_frame_lost{false};
    bool is_fail_safe{false};
    core::TimePoint timestamp{};
    bool is_valid{false};
};

// 遥控器接收机。支持大疆 DBUS 和 SBUS,字节流由内部重同步。
class RC
{
public:
    static constexpr std::uint8_t LOST_FRAMES = 5U;

    RC(pal::UARTPort &uart, const RCConfig &config) noexcept;

    RC(const RC &) = delete;
    RC &operator=(const RC &) = delete;

    // 解析一帧。解析到新帧返回 true,数据不足或尚未同步返回 false。
    bool poll(core::TimePoint now) noexcept;

    [[nodiscard]] RCState state() const noexcept;
    [[nodiscard]] bool is_key_pressed(std::uint8_t index) const noexcept;
    [[nodiscard]] bool is_online(core::TimePoint now) const noexcept;

    // 累计丢弃的候选帧数:DBus 结构校验失败、SBus 有帧头但凑不齐帧尾。
    // 不改变 poll() 的返回值,只用于观察链路质量。
    [[nodiscard]] std::uint32_t checksum_errors() const noexcept;

private:
    bool poll_dbus(core::TimePoint now) noexcept;
    bool poll_sbus(core::TimePoint now) noexcept;
    bool parse_dbus(const std::uint8_t *frame, core::TimePoint now) noexcept;
    bool parse_sbus(const std::uint8_t *frame, core::TimePoint now) noexcept;

    pal::UARTPort &uart_;
    RCConfig config_;

    RCState state_{};
    std::uint8_t frame_lost_count_{0U};
    std::uint8_t fail_safe_count_{0U};
    std::uint32_t checksum_errors_{0U};
    bool is_synced_{false};
};
}    // namespace unimux::device
