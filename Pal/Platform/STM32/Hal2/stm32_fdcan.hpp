/**
================================================================================

          ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
          ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
          ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
          ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
          ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
           ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
last update: 2026-12-04
================================================================================
 * @brief 提供 STM32 HAL2 FDCAN 端口的接口。
================================================================================
 */
#pragma once
#include "Ports/can.hpp"
#include "Platform/STM32/Hal2/stm32_hal.hpp"
#include "ring_buffer.hpp"
#include <cstddef>
#include <cstdint>

#if USE_HAL_FDCAN_MODULE

#ifndef UNIMUX_CAN_RX_CAPACITY
#define UNIMUX_CAN_RX_CAPACITY 32U
#endif
#ifndef UNIMUX_CAN_FD_RX_CAPACITY
#define UNIMUX_CAN_FD_RX_CAPACITY 8U
#endif

namespace unimux::pal::stm32
{
// 经典 CAN 与 CAN FD 共用接收队列，任务从软件队列取帧。
// 硬件 FIFO0/FIFO1 由中断搬运；中断未使能时 receive() 会主动轮询作为兜底。
class STM32FDCAN final : public CANPort
{
public:
    static constexpr std::size_t RX_CAPACITY = UNIMUX_CAN_RX_CAPACITY;
    static constexpr std::size_t FD_RX_CAPACITY = UNIMUX_CAN_FD_RX_CAPACITY;

    static_assert(RX_CAPACITY >= 2U && (RX_CAPACITY & (RX_CAPACITY - 1U)) == 0U,
                  "RX_CAPACITY 必须是 2 的幂");
    static_assert(FD_RX_CAPACITY >= 2U && (FD_RX_CAPACITY & (FD_RX_CAPACITY - 1U)) == 0U,
                  "FD_RX_CAPACITY 必须是 2 的幂");

    explicit STM32FDCAN(hal_fdcan_handle_t &can) noexcept;
    ~STM32FDCAN() override;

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

    [[nodiscard]] core::Status send(const CANFrame &frame, core::Duration timeout) noexcept override;
    [[nodiscard]] core::Status send(const CANFDFrame &frame,
                                    core::Duration timeout) noexcept override;
    [[nodiscard]] core::Result<CANFrame> receive() noexcept override;
    [[nodiscard]] core::Result<CANFDFrame> receive_fd() noexcept override;
    [[nodiscard]] bool is_bus_ok() const noexcept override;
    [[nodiscard]] std::uint32_t dropped() const noexcept override;
    [[nodiscard]] std::uint32_t error_events() const noexcept override;

    // 端口事件模型：经典帧与 FD 帧各一条接收回调，外加一条不带数据的事件钩子。
    // 只允许在启动外设之前绑定；运行期改绑需要平台临界区保护（下一轮的 core::Lockable）。
    void set_rx_callback(RXCallback callback) noexcept override;
    void set_fd_rx_callback(FDRXCallback callback) noexcept override;
    void set_event_hook(core::EventHook hook) noexcept override;

    // 供 HAL 回调入口使用。
    static void dispatch_rx0(hal_fdcan_handle_t *handle) noexcept;
    static void dispatch_rx1(hal_fdcan_handle_t *handle) noexcept;
    static void dispatch_error(hal_fdcan_handle_t *handle) noexcept;

private:
    [[nodiscard]] static STM32FDCAN *find(hal_fdcan_handle_t *handle) noexcept;

    // notify 为 false 时只入队不通知:轮询 receive() 的兜底 drain 走这条路径,
    // 避免「回调里调 receive()」重入再 fire,也避免轮询与回调重复消费同一帧。
    void push(const CANFrame &frame, bool notify) noexcept;
    void push(const CANFDFrame &frame, bool notify) noexcept;
    void drain_fifo(hal_fdcan_rx_location_t fifo, bool notify) noexcept;

    hal_fdcan_handle_t &can_;
    bool started_{false};
    std::uint8_t slot_{0xFFU};
    core::RingBuffer<CANFrame, RX_CAPACITY> queue_{};
    core::RingBuffer<CANFDFrame, FD_RX_CAPACITY> fd_queue_{};

    // 回调与 receive() 队列是两条独立消费路径，使用者选其一。
    // 只允许在启动外设之前绑定；运行期改绑需要平台临界区保护（下一轮的 core::Lockable）。
    RXCallback rx_callback_{};
    FDRXCallback fd_rx_callback_{};
    core::EventHook event_hook_{};

    volatile std::uint32_t dropped_{0U};
    volatile std::uint32_t error_events_{0U};
};
}    // namespace unimux::pal::stm32
#endif
