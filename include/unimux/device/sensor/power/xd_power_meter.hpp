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
 * @file xd_power_meter.hpp
 * @brief 提供溪地创新功率计的 CAN 帧解析。
 * @date 2026-12-06
 * @details 功率计按固定 ID 周期发送标准帧,电压与电流都是放大 100 倍的 uint16。
 *          本类只解析,不发起轮询:采样节奏由 System 层的采样服务决定。
 */
#pragma once
#include "unimux/core/latest_value.hpp"
#include "unimux/core/time.hpp"
#include "unimux/pal/ports/can.hpp"
#include <atomic>
#include <cstdint>

namespace unimux::device
{
/**
 * @brief 功率计的输出状态
 */
struct PowerMeterState
{
    float voltage_v{};             ///< 母线电压,单位伏
    float current_a{};             ///< 电流,单位安
    float power_w{};               ///< 功率,单位瓦
    core::TimePoint timestamp{};    ///< 最后一次成功解析的时刻
    bool is_valid{};               ///< 是否拿到过有效帧
};

/**
 * @brief 功率计配置
 */
struct XDPowerMeterConfig
{
    std::uint32_t rx_id{0x212U};                                   ///< 接收帧的 CAN ID
    core::Duration online_timeout{core::ms{100}};    ///< 超过此时长没有新帧判为离线
};

/**
 * @brief 溪地创新功率计
 */
class XDPowerMeter
{
public:
    /**
     * @brief 用配置构造
     * @param config 配置
     */
    explicit XDPowerMeter(const XDPowerMeterConfig &config) noexcept;

    /**
     * @brief 喂入一帧 CAN 数据
     * @param frame 收到的帧
     * @param now 收到帧的时刻
     * @return true 表示这一帧属于本设备并已解析
     * @note ID 不匹配或帧长不足时返回 false,状态不变。
     */
    bool feed(const pal::CANFrame &frame, core::TimePoint now) noexcept;

    /**
     * @brief 读取当前状态
     * @return 状态的副本
     */
    [[nodiscard]] PowerMeterState state() const noexcept;

    /**
     * @brief 判断设备是否在线
     * @param now 当前时刻
     * @return true 表示拿到过有效帧且未超过 online_timeout
     */
    [[nodiscard]] bool is_online(core::TimePoint now) const noexcept;

    /**
     * @brief 累计解析成功的帧数
     * @return 帧数
     */
    [[nodiscard]] std::uint32_t frame_count() const noexcept;

private:
    XDPowerMeterConfig config_;                      ///< 配置副本
    core::LatestValue<PowerMeterState> state_{};     ///< 最近一次解析结果(ISR 写安全)
    std::atomic<std::uint32_t> frame_count_{0U};     ///< 解析成功的帧计数
};
}    // namespace unimux::device
