/**
================================================================================

          ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
          ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
          ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
          ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
          ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
           ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
last update: 2026-11-27
================================================================================
 * @brief 提供 STM32 HAL1 FDCAN 的具体实现。
================================================================================
 */
#pragma once
#include "unimux/pal/ports/can.hpp"
#include "unimux/pal/platform/stm32/hal1/stm32_hal.hpp"
#include "unimux/core/ring_buffer.hpp"
#include <cstddef>
#include <cstdint>

// 没有 FDCAN 时不提供该实现。
#if defined(FDCAN1) || defined(FDCAN2) || defined(FDCAN3)

#ifndef UNIMUX_CAN_RX_CAPACITY
#define UNIMUX_CAN_RX_CAPACITY 32U
#endif
#ifndef UNIMUX_CAN_FD_RX_CAPACITY
#define UNIMUX_CAN_FD_RX_CAPACITY 8U
#endif

namespace unimux::pal::stm32
{
/**
 * @brief STM32 HAL1 的 FDCAN 的 CAN 端口实现
 * @note 构造后需要调用 start() 启动外设并打开接收
 */
class STM32FDCAN final : public CANPort
{
public:
    // 经典帧接收环形缓冲容量
    static constexpr std::size_t RX_CAPACITY = UNIMUX_CAN_RX_CAPACITY;
    // FD 帧接收环形缓冲容量
    static constexpr std::size_t FD_RX_CAPACITY = UNIMUX_CAN_FD_RX_CAPACITY;

    static_assert(RX_CAPACITY >= 2U && (RX_CAPACITY & (RX_CAPACITY - 1U)) == 0U, "RX_CAPACITY 必须是 2 的幂");
    static_assert(FD_RX_CAPACITY >= 2U && (FD_RX_CAPACITY & (FD_RX_CAPACITY - 1U)) == 0U, "FD_RX_CAPACITY 必须是 2 的幂");

    /**
     * @brief 构造函数
     * @param handle STM32 HAL1 FDCAN 句
     */
    explicit STM32FDCAN(FDCAN_HandleTypeDef &handle) noexcept;

    /**
     * @brief 析构函数
     */
    ~STM32FDCAN() noexcept override;

    STM32FDCAN(const STM32FDCAN &) = delete;
    STM32FDCAN &operator=(const STM32FDCAN &) = delete;

    /**
     * @brief 启动 CAN 端口:拉起外设并使能接收中断
     * @note 已经启动时重复调用是幂等的,返回 Ok。
     * @return core::Status 状态
     */
    [[nodiscard]] core::Status start() noexcept override;

    /**
     * @brief 停止接收:关闭 FIFO 中断通知
     * @note stop() 之后收发都不可用,需要重新调用 start() 才能继续。
     * @note 未启动时调用是幂等的,返回 Ok。
     * @return core::Status 状态
     */
    [[nodiscard]] core::Status stop() noexcept override;

    /**
     * @brief 发送经典 CAN 帧
     * @param frame 要发送的经典 CAN 帧
     * @param timeout 超时时间
     * @return core::Status 发送状态
     */
    core::Status send(const CANFrame &frame, core::Duration timeout) noexcept override;

    /**
     * @brief 发送 FD CAN 帧
     * @param frame 要发送的 FD CAN 帧
     * @param timeout 超时时间
     * @return core::Status 发送状态
     */
    core::Status send(const CANFDFrame &frame, core::Duration timeout) noexcept override;

    /**
     * @brief 接收经典 CAN 帧
     * @return core::Result<CANFrame> 成功时带帧;暂时没有数据返回 NotReady
     */
    [[nodiscard]] core::Result<CANFrame> receive() noexcept override;

    /**
     * @brief 接收 FD CAN 帧
     * @return core::Result<CANFDFrame> 成功时带帧;暂时没有数据返回 NotReady
     */
    [[nodiscard]] core::Result<CANFDFrame> receive_fd() noexcept override;

    /**
     * @brief 检查 CAN 端口是否正常
     * @return true 正常
     * @return false 异常
     */
    [[nodiscard]] bool is_bus_ok() const noexcept override;

    /**
     * @brief 获取错误状态中断触发次数
     * @return std::uint32_t 自构造以来累计次数
     */
    [[nodiscard]] std::uint32_t error_events() const noexcept override;

    /**
     * @brief 获取丢弃的帧数
     * @return std::uint32_t 自构造以来累计次数
     */
    [[nodiscard]] std::uint32_t dropped() const noexcept override;

    /**
     * @brief 绑定经典帧接收回调
     * @note 回调与 receive() 队列是两条独立消费路径,使用者选其一,不要两边都取。
     * @note 只允许在启动外设之前绑定;运行期改绑需要平台临界区保护,本轮不做。
     * @param callback 回调,空回调表示不通知
     */
    void set_rx_callback(RXCallback callback) noexcept override;

    /**
     * @brief 绑定 FD 帧接收回调
     * @note 只允许在启动外设之前绑定;运行期改绑需要平台临界区保护,本轮不做。
     * @param callback 回调,空回调表示不通知
     */
    void set_fd_rx_callback(FDRXCallback callback) noexcept override;

    /**
     * @brief 绑定不带数据的事件钩子:错误、bus-off 等
     * @note 只允许在启动外设之前绑定;运行期改绑需要平台临界区保护,本轮不做。
     * @param hook 钩子,空钩子表示不通知
     */
    void set_event_hook(core::EventHook hook) noexcept override;

    // 供 HAL 回调入口使用
    static void dispatch_rx(FDCAN_HandleTypeDef *handle) noexcept;
    static void dispatch_error(FDCAN_HandleTypeDef *handle) noexcept;

private:
    /**
     * @brief 写入经典 CAN 帧到接收环形缓冲
     * @param frame 要写入的经典 CAN 
     */
    void push(const CANFrame &frame) noexcept;

    /**
     * @brief 写入 FD CAN 帧到接收环形缓冲
     * @param frame 要写入的 FD CAN 帧
     */
    void push(const CANFDFrame &frame) noexcept;

    FDCAN_HandleTypeDef &handle_;    // STM32 HAL1 FDCAN 句柄
    bool is_started_{false};         // 是否已启动

    core::RingBuffer<CANFrame, RX_CAPACITY> queue_{};            // 经典 CAN 帧接收环形缓冲
    core::RingBuffer<CANFDFrame, FD_RX_CAPACITY> fd_queue_{};    // FD CAN 帧接收环形缓冲
    // 回调与钩子按值保存,只允许在启动外设之前绑定,运行期改绑没有临界区保护
    RXCallback rx_callback_{};        // 经典帧接收回调
    FDRXCallback fd_rx_callback_{};   // FD 帧接收回调
    core::EventHook event_hook_{};    // 不带数据的事件钩子
    volatile std::uint32_t dropped_{0U};                         // 丢弃的帧数
    volatile std::uint32_t error_events_{0U};                    // 错误状态中断次数(bus-off)
};
}    // namespace unimux::pal::stm32

#endif    // FDCAN
