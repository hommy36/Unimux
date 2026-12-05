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
class Stm32Fdcan final : public CanPort
{
public:
    static constexpr std::size_t RX_CAPACITY = UNIMUX_CAN_RX_CAPACITY;
    static constexpr std::size_t FD_RX_CAPACITY = UNIMUX_CAN_FD_RX_CAPACITY;

    static_assert(RX_CAPACITY >= 2U && (RX_CAPACITY & (RX_CAPACITY - 1U)) == 0U,
                  "RX_CAPACITY 必须是 2 的幂");
    static_assert(FD_RX_CAPACITY >= 2U && (FD_RX_CAPACITY & (FD_RX_CAPACITY - 1U)) == 0U,
                  "FD_RX_CAPACITY 必须是 2 的幂");

    explicit Stm32Fdcan(hal_fdcan_handle_t &can) noexcept;
    ~Stm32Fdcan() override;

    Stm32Fdcan(const Stm32Fdcan &) = delete;
    Stm32Fdcan &operator=(const Stm32Fdcan &) = delete;

    bool start() noexcept;
    [[nodiscard]] core::Status send(const CanFrame &frame, core::Duration timeout) noexcept override;
    [[nodiscard]] core::Status send(const CanFdFrame &frame,
                                    core::Duration timeout) noexcept override;
    [[nodiscard]] core::Result<CanFrame> receive() noexcept override;
    [[nodiscard]] core::Result<CanFdFrame> receive_fd() noexcept override;
    [[nodiscard]] bool is_bus_ok() const noexcept override;
    [[nodiscard]] std::uint32_t dropped() const noexcept override;
    [[nodiscard]] std::uint32_t error_events() const noexcept override;

    // 供 HAL 回调入口使用。
    static void dispatch_rx0(hal_fdcan_handle_t *handle) noexcept;
    static void dispatch_rx1(hal_fdcan_handle_t *handle) noexcept;
    static void dispatch_error(hal_fdcan_handle_t *handle) noexcept;

private:
    [[nodiscard]] static Stm32Fdcan *find(hal_fdcan_handle_t *handle) noexcept;

    void push(const CanFrame &frame) noexcept;
    void push(const CanFdFrame &frame) noexcept;
    void drain_fifo(hal_fdcan_rx_location_t fifo) noexcept;

    hal_fdcan_handle_t &can_;
    bool started_{false};
    std::uint8_t slot_{0xFFU};
    core::RingBuffer<CanFrame, RX_CAPACITY> queue_{};
    core::RingBuffer<CanFdFrame, FD_RX_CAPACITY> fd_queue_{};
    volatile std::uint32_t dropped_{0U};
    volatile std::uint32_t error_events_{0U};
};
}    // namespace unimux::pal::stm32
#endif
