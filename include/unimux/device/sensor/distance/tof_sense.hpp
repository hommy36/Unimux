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
 * @file tof_sense.hpp
 * @brief 提供北醒 TOFSense 系列激光测距的帧解析。
 * @date 2026-12-06
 * @details 两种接口的帧格式不同:UART 主动输出为 16 字节,帧头 0x57 加功能字 0x00,
 *          校验为前 15 字节之和;CAN 为 8 字节标准帧,ID 等于基址加模块 ID,
 *          距离为 24 位小端。
 * @note 只做接收。查询模式需要周期发帧,属于调度职责,不放进设备层。
 */
#pragma once

#include "unimux/core/latest_value.hpp"
#include "unimux/core/time.hpp"
#include "unimux/pal/ports/can.hpp"
#include "unimux/pal/ports/uart.hpp"
#include <atomic>
#include <cstdint>

namespace unimux::device
{
/**
 * @brief TOFSense 的配置
 */
struct TOFSenseConfig
{
    std::uint8_t device_id{0xFFU};    ///< 模块 ID;0xFF 表示 UART 不校验,CAN 必须给具体值
    std::uint32_t can_base_id{0x200U};    ///< CAN 帧 ID 基址,实际 ID 为它加模块 ID
    float min_distance_m{0.02f};          ///< 量程下限,单位米
    float max_distance_m{8.0f};           ///< 量程上限,单位米
    core::Duration online_timeout{core::ms{150}};    ///< 超过此时长没有新帧判为离线
};

/**
 * @brief TOFSense 的一次测距结果
 */
struct TOFSenseSample
{
    float distance_m{0.0f};            ///< 距离,单位米
    std::uint16_t signal_strength{0U};    ///< 信号强度
    std::uint8_t status{0U};           ///< 测距状态,0 表示有效
    core::TimePoint timestamp{};       ///< 这一帧对应的采样时刻
    bool is_valid{false};              ///< status 为 0 且距离落在量程内
};

/**
 * @brief 北醒 TOFSense 激光测距
 * @details 两个构造函数分别绑定 UART 与 CAN,只有被绑定的那条路径会工作:
 *          另一个接口的 poll 或 feed 会恒返回 false。
 */
class TOFSense
{
public:
    /**
     * @brief 绑定 UART 接口
     * @param uart 串口端口,生命周期须覆盖本对象
     * @param config 配置
     */
    explicit TOFSense(pal::UARTPort &uart, const TOFSenseConfig &config) noexcept;

    /**
     * @brief 绑定 CAN 接口
     * @param can CAN 端口,生命周期须覆盖本对象
     * @param config 配置
     */
    explicit TOFSense(pal::CANPort &can, const TOFSenseConfig &config) noexcept;

    /// 不可拷贝:内部持有端口指针与解析状态
    TOFSense(const TOFSense &) = delete;
    TOFSense &operator=(const TOFSense &) = delete;

    /**
     * @brief 从串口环形缓冲解析一帧
     * @param now 当前时刻
     * @return true 表示解析到一帧
     * @note CAN 接口上恒返回 false。
     */
    bool poll(core::TimePoint now) noexcept;

    /**
     * @brief 解析由路由器分发的 CAN 帧
     * @param frame 收到的帧
     * @param now 当前时刻
     * @return true 表示解析到一帧
     * @note ID 不匹配或帧长不足返回 false。UART 接口上恒返回 false。
     */
    bool feed(const pal::CANFrame &frame, core::TimePoint now) noexcept;

    /**
     * @brief 读取最近一次测距结果
     * @return 结果副本
     */
    [[nodiscard]] TOFSenseSample sample() const noexcept
    {
        return sample_.read();
    }

    /**
     * @brief 读取结果版本号
     * @return 每解析一帧有效数据加一
     */
    [[nodiscard]] std::uint32_t sample_version() const noexcept
    {
        return sample_version_.load(std::memory_order_acquire);
    }

    /**
     * @brief 判断设备是否在线
     * @param now 当前时刻
     * @return true 表示在 online_timeout 内收到过帧
     */
    [[nodiscard]] bool is_online(core::TimePoint now) const noexcept;

    /**
     * @brief 累计无效帧数
     * @return 收到过但校验失败或帧长不足的帧数
     */
    [[nodiscard]] std::uint32_t bad_frame_count() const noexcept
    {
        return bad_frame_count_.load(std::memory_order_relaxed);
    }

private:
    /**
     * @brief 按量程与状态判定有效性并发布结果
     * @param distance_mm 距离,单位毫米
     * @param status 测距状态
     * @param signal 信号强度
     * @param now 当前时刻
     * @return true 表示本次结果有效
     */
    bool publish(std::int32_t distance_mm, std::uint8_t status, std::uint16_t signal,
                 core::TimePoint now) noexcept;

    pal::UARTPort *uart_{nullptr};    ///< 串口端口,未绑定时为空
    pal::CANPort *can_{nullptr};      ///< CAN 端口,未绑定时为空
    TOFSenseConfig config_;           ///< 配置副本

    core::LatestValue<TOFSenseSample> sample_{};    ///< 最近一次测距结果(ISR 写安全)
    std::atomic<std::uint32_t> sample_version_{0U};    ///< 结果版本号
    std::atomic<std::uint32_t> bad_frame_count_{0U};   ///< 累计无效帧数
};
}    // namespace unimux::device
