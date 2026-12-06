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
 * @brief unimux 库文件:include/unimux/device/sensor/distance/tof_sense.hpp
================================================================================
 */
#pragma once

#include "unimux/pal/ports/can.hpp"
#include "unimux/pal/ports/uart.hpp"
#include "unimux/core/time.hpp"

#include <chrono>
#include <cstdint>

// 北醒 TOFSense 系列激光测距。
//
// 两种接口的帧格式不同:
//   UART 主动输出:16 字节,帧头 0x57 + 功能字 0x00,校验为前 15 字节和
//   CAN:8 字节标准帧,ID = 基址 + 模块 ID,距离为 24 位小端
// 只做接收。查询模式需要周期发帧,属于调度,不放进设备层。
namespace unimux::device
{
struct TOFSenseConfig
{
    std::uint8_t device_id{0xFFU};          // 0xFF 表示 UART 不校验;CAN 必须给具体 ID
    std::uint32_t can_base_id{0x200U};
    float min_distance_m{0.02f};
    float max_distance_m{8.0f};
    core::Duration online_timeout{std::chrono::milliseconds{150}};
};

struct TOFSenseSample
{
    float distance_m{0.0f};
    std::uint16_t signal_strength{0U};
    std::uint8_t status{0U};    // 0 表示测距有效
    core::TimePoint timestamp{};
    bool is_valid{false};        // status 为 0 且落在量程内
};

class TOFSense
{
public:
    explicit TOFSense(pal::UARTPort &uart, const TOFSenseConfig &config) noexcept;
    explicit TOFSense(pal::CANPort &can, const TOFSenseConfig &config) noexcept;

    TOFSense(const TOFSense &) = delete;
    TOFSense &operator=(const TOFSense &) = delete;

    // 从串口环形缓冲解析一帧。解析到帧返回 true。CAN 接口上恒返回 false。
    bool poll(core::TimePoint now) noexcept;

    // 解析由路由器分发的 CAN 帧。ID 不匹配或帧长不足返回 false。UART 接口上恒返回 false。
    bool feed(const pal::CANFrame &frame, core::TimePoint now) noexcept;

    [[nodiscard]] TOFSenseSample sample() const noexcept
    {
        return sample_;
    }

    [[nodiscard]] std::uint32_t sample_version() const noexcept
    {
        return sample_version_;
    }

    // 在 online_timeout 内收到过帧。
    [[nodiscard]] bool is_online(core::TimePoint now) const noexcept;

    // 收到过帧,但其中无效的帧数:校验失败、帧长不足等。
    [[nodiscard]] std::uint32_t bad_frame_count() const noexcept
    {
        return bad_frame_count_;
    }

private:
    bool publish(std::int32_t distance_mm, std::uint8_t status, std::uint16_t signal,
                 core::TimePoint now) noexcept;

    pal::UARTPort *uart_{nullptr};
    pal::CANPort *can_{nullptr};
    TOFSenseConfig config_;

    TOFSenseSample sample_{};
    std::uint32_t sample_version_{0U};
    std::uint32_t bad_frame_count_{0U};
};
}    // namespace unimux::device
