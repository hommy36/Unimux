/**
================================================================================

          ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
          ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
          ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
          ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
          ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
           ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
last update: 2026-11-28
================================================================================
 * @brief 提供公共 CAN 端口接口。
================================================================================
 */
#pragma once
#include "result.hpp"
#include "status.hpp"
#include "time.hpp"
#include <cstddef>
#include <cstdint>

namespace unimux::pal
{
/**
 * @brief CAN 标识符
 * 区分标准帧 11 位与扩展帧 29 位
 */
struct CanId
{
    static constexpr std::uint32_t standard_max = 0x7FF;         // 标准帧最大 11 位
    static constexpr std::uint32_t extended_max = 0x1FFFFFFF;    // 扩展帧最大 29 位

    std::uint32_t value{0};     // CAN id 值
    bool is_extended{false};    // 是否为扩展帧

    /**
     * @brief 检查帧id是否为有效值
     * @return true 有效
     * @return false 无效
     */
    constexpr bool is_valid() const
    {
        return is_extended ? value <= extended_max : value <= standard_max;
    }

    /**
     * @brief 允许 CanId 之间的比较操作
     * @return true id 值相同 且帧类型相同
     * @return false id 值或帧类型不同或为无效帧
     */
    friend constexpr bool operator==(const CanId &, const CanId &) = default;
};

/**
 * @brief 经典 CAN 帧，数据长度 0~8
 */
struct CanFrame
{
    CanId id{};                // CAN id 值
    std::uint8_t data[8]{};    // 数据段
    std::uint8_t size{0};      // 数据长度
};

/**
 * @brief CAN FD 帧，数据长度 0~64
 */
struct CanFdFrame
{
    static constexpr std::size_t MAX_DATA = 64U;    // 单帧数据上限

    CanId id{};                       // CAN id 值
    std::uint8_t data[MAX_DATA]{};    // 数据段
    std::uint8_t size{0};             // 数据长度
    bool brs{false};                  // 数据段是否变速
};

/**
 * @brief 公用 CAN 端口接口
 */
class CanPort
{
public:
    virtual ~CanPort() = default;

    /**
     * @brief 发送经典 CAN 帧，等待邮箱为空直到超过规定时间
     * @param frame 要发送的经典 CAN 帧
     * @param timeout 超时时间
     * @return core::Status 发送状态
     */
    [[nodiscard]] virtual core::Status send(const CanFrame &frame, core::Duration timeout) noexcept = 0;

    /**
     * @brief 发送 CAN FD 帧，等待邮箱为空直到超过规定时间
     * @note 默认不支持 FD 帧，如果后端支持要自行覆写该函数
     * @param frame 要发送的 CAN FD 帧
     * @param timeout 超时时间
     * @return core::Status 发送状态
     */
    [[nodiscard]] virtual core::Status send(const CanFdFrame &, core::Duration) noexcept
    {
        return {core::StatusCode::Unsupported, core::Source::Pal};
    }

    /**
     * @brief 取出一帧经典 CAN 帧
     * @return core::Result<CanFrame> 成功时带帧;暂时没有数据返回 NotReady
     */
    [[nodiscard]] virtual core::Result<CanFrame> receive() noexcept = 0;

    /**
     * @brief 取出一帧 CAN FD 帧
     * @note 默认不支持 FD 帧，后端支持时覆写
     * @return core::Result<CanFdFrame> 成功时带帧;不支持返回 Unsupported
     */
    [[nodiscard]] virtual core::Result<CanFdFrame> receive_fd() noexcept
    {
        return {core::StatusCode::Unsupported, core::Source::Pal};
    }

    /**
     * @brief 检查总线是否正常
     * @return true 总线正常
     * @return false 总线异常
     */
    [[nodiscard]] virtual bool is_bus_ok() const noexcept = 0;

    /**
     * @brief 获取已丢弃的帧数，默认返回 0，支持的后端需覆盖实现
     * @return std::uint32_t 丢弃的帧数
     */
    [[nodiscard]] virtual std::uint32_t dropped() const noexcept
    {
        return 0;
    }

    /**
     * @brief 获取错误事件数，默认返回 0，支持的后端需覆盖实现
     * @return std::uint32_t 错误事件数
     */
    [[nodiscard]] virtual std::uint32_t error_events() const noexcept
    {
        return 0;
    }
};
}    // namespace unimux::pal
