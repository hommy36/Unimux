#pragma once

#include "Ports/can.hpp"
#include "Ports/uart.hpp"
#include "time.hpp"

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
struct TofSenseConfig
{
    std::uint8_t device_id{0xFFU};          // 0xFF 表示 UART 不校验;CAN 必须给具体 ID
    std::uint32_t can_base_id{0x200U};
    float min_distance_m{0.02f};
    float max_distance_m{8.0f};
    core::Duration online_timeout{std::chrono::milliseconds{150}};
};

struct TofSenseSample
{
    float distance_m{0.0f};
    std::uint16_t signal_strength{0U};
    std::uint8_t status{0U};    // 0 表示测距有效
    core::TimePoint timestamp{};
    bool is_valid{false};        // status 为 0 且落在量程内
};

class TofSense
{
public:
    explicit TofSense(pal::UartPort &uart, const TofSenseConfig &config) noexcept;
    explicit TofSense(pal::CanPort &can, const TofSenseConfig &config) noexcept;

    TofSense(const TofSense &) = delete;
    TofSense &operator=(const TofSense &) = delete;

    // 从串口环形缓冲解析一帧。解析到帧返回 true。CAN 接口上恒返回 false。
    bool poll(core::TimePoint now) noexcept;

    // 解析由路由器分发的 CAN 帧。ID 不匹配或帧长不足返回 false。UART 接口上恒返回 false。
    bool feed(const pal::CanFrame &frame, core::TimePoint now) noexcept;

    [[nodiscard]] TofSenseSample sample() const noexcept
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

    pal::UartPort *uart_{nullptr};
    pal::CanPort *can_{nullptr};
    TofSenseConfig config_;

    TofSenseSample sample_{};
    std::uint32_t sample_version_{0U};
    std::uint32_t bad_frame_count_{0U};
};
}    // namespace unimux::device
