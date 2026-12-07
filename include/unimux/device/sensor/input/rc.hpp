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
 * @file rc.hpp
 * @brief 提供遥控器接收机的 DBUS 与 SBUS 协议解析。
 * @date 2026-12-06
 * @details 两种协议共用同一个接收状态结构,差异在帧长与字段布局上。
 *          字节流由内部重同步:帧头不匹配时逐字节滑动,不会因为一次错位一直读不到帧。
 * @note 通道值统一归一化到 -1 到 1,DBUS 只填前 4 个通道。
 */
#pragma once
#include "unimux/core/time.hpp"
#include "unimux/pal/ports/uart.hpp"
#include <cstdint>

namespace unimux::device
{
/**
 * @brief 遥控器协议
 */
enum class RCProtocol : std::uint8_t
{
    DBUS = 0,    ///< 大疆 DR16,18 字节
    SBUS = 1,    ///< Futaba SBUS 与天地飞 WBUS,25 字节
};

/**
 * @brief 遥控器配置
 */
struct RCConfig
{
    RCProtocol protocol{RCProtocol::DBUS};                            ///< 协议类型
    core::Duration online_timeout{std::chrono::milliseconds{100}};    ///< 超过此时长没有新帧判为离线
};

/**
 * @brief 遥控器状态
 */
struct RCState
{
    float channel[16]{};                ///< 归一化通道值,范围 -1 到 1;DBUS 只填前 4 个
    float wheel{0.0f};                  ///< DBUS 滚轮,归一化到 -1 到 1
    float s1{0.0f};                     ///< 三档开关位置,取 1、2 或 3
    float s2{0.0f};                     ///< 第二个三档开关位置
    std::int16_t mouse_x{0};            ///< 鼠标横向位移
    std::int16_t mouse_y{0};            ///< 鼠标纵向位移
    std::int16_t mouse_z{0};            ///< 滚轮位移
    bool is_left_clicked{false};        ///< 左键是否按下
    bool is_right_clicked{false};       ///< 右键是否按下
    std::uint16_t keyboard{0U};         ///< 16 位键盘位图
    bool is_frame_lost{false};          ///< 接收机上报的丢帧标志
    bool is_fail_safe{false};           ///< 接收机上报的失控保护标志
    core::TimePoint timestamp{};        ///< 这一帧对应的接收时刻
    bool is_valid{false};               ///< 本帧是否有效
};

/**
 * @brief 遥控器接收机
 */
class RC
{
public:
    static constexpr std::uint8_t LOST_FRAMES = 5U;    ///< 连续丢帧达到此值即点亮丢帧标志

    /**
     * @brief 绑定串口端口并配置
     * @param uart 接收机所在的串口端口,生命周期须覆盖本对象
     * @param config 配置
     */
    explicit RC(pal::UARTPort &uart, const RCConfig &config) noexcept;

    /// 不可拷贝:内部持有端口引用与同步状态
    RC(const RC &) = delete;
    RC &operator=(const RC &) = delete;

    /**
     * @brief 解析一帧
     * @param now 当前时刻
     * @return true 表示解析到新帧;数据不足或尚未同步返回 false
     */
    bool poll(core::TimePoint now) noexcept;

    /**
     * @brief 读取最近一帧状态
     * @return 状态的副本
     */
    [[nodiscard]] RCState state() const noexcept;

    /**
     * @brief 查询某个按键是否按下
     * @param index 按键下标,0 到 15
     * @return true 表示该位为 1
     */
    [[nodiscard]] bool is_key_pressed(std::uint8_t index) const noexcept;

    /**
     * @brief 判断接收机是否在线
     * @param now 当前时刻
     * @return true 表示拿到过有效帧且未超过 online_timeout
     */
    [[nodiscard]] bool is_online(core::TimePoint now) const noexcept;

    /**
     * @brief 累计丢弃的候选帧数
     * @return 次数
     * @note 统计 DBUS 结构校验失败、SBUS 有帧头但凑不齐帧尾的情况。
     *       不改变 poll() 的返回值,只用于观察链路质量。
     */
    [[nodiscard]] std::uint32_t checksum_errors() const noexcept;

private:
    /**
     * @brief 按 DBUS 协议取一帧
     * @param now 当前时刻
     * @return true 表示解析到新帧
     */
    bool poll_dbus(core::TimePoint now) noexcept;

    /**
     * @brief 按 SBUS 协议取一帧
     * @param now 当前时刻
     * @return true 表示解析到新帧
     */
    bool poll_sbus(core::TimePoint now) noexcept;

    /**
     * @brief 解析一帧 DBUS 数据
     * @param frame 帧起始地址,长度 18 字节
     * @param now 当前时刻
     * @return true 表示校验通过并已更新状态
     */
    bool parse_dbus(const std::uint8_t *frame, core::TimePoint now) noexcept;

    /**
     * @brief 解析一帧 SBUS 数据
     * @param frame 帧起始地址,长度 25 字节
     * @param now 当前时刻
     * @return true 表示校验通过并已更新状态
     */
    bool parse_sbus(const std::uint8_t *frame, core::TimePoint now) noexcept;

    pal::UARTPort &uart_;              ///< 接收机所在的串口端口
    RCConfig config_;                  ///< 配置副本

    RCState state_{};                       ///< 最近一帧状态
    std::uint8_t frame_lost_count_{0U};     ///< 连续丢帧计数
    std::uint8_t fail_safe_count_{0U};      ///< 连续失控保护计数
    std::uint32_t checksum_errors_{0U};     ///< 累计丢弃的候选帧数
    bool is_synced_{false};                 ///< 是否已与帧头同步
};
}    // namespace unimux::device
