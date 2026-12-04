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
 * @brief 提供 STM32 HAL2 串口传输的接口。
================================================================================
 */
#pragma once
#include "Ports/uart.hpp"
#include "STM32/Hal2/stm32_hal.hpp"
#include "STM32/Hal2/circular_rx.hpp"

#if USE_HAL_UART_MODULE
namespace unimux::pal::stm32
{
// 发送采用单槽非阻塞接口(中断搬运)。接收可选逐字节中断或循环 DMA + IDLE。
class Stm32Uart final : public UartPort
{
public:
    static constexpr std::size_t RX_CAPACITY = 256U;
    static constexpr std::size_t DMA_RX_SIZE = 128U;
    static constexpr std::size_t TX_SLOT_SIZE = 128U;

    explicit Stm32Uart(hal_uart_handle_t &uart, UartMode mode = UartMode::Interrupt) noexcept
        : uart_(uart), mode_(mode)
    {
    }
    ~Stm32Uart() override;
    Stm32Uart(const Stm32Uart &) = delete;
    Stm32Uart &operator=(const Stm32Uart &) = delete;
    bool start() noexcept;
    void stop() noexcept;
    core::Status write(const std::uint8_t *data, std::size_t size) noexcept override;
    core::Status write_blocking(const std::uint8_t *data, std::size_t size,
                                core::Duration timeout) noexcept override;
    [[nodiscard]] std::size_t tx_pending() const noexcept override;
    std::size_t read(std::uint8_t *data, std::size_t size) noexcept override;
    [[nodiscard]] core::RingView peek(std::uint8_t *data, std::size_t size) const noexcept override;
    void consume_to(std::uint32_t position) noexcept override;
    [[nodiscard]] std::size_t read_available() const noexcept override;
    static void rx_event(hal_uart_handle_t *uart) noexcept;
    static void rx_error(hal_uart_handle_t *uart) noexcept;

private:
    static Stm32Uart *find(hal_uart_handle_t *uart) noexcept;
    bool arm() noexcept;
    hal_uart_handle_t &uart_;
    UartMode mode_;
    CircularRx<DMA_RX_SIZE> dma_{};
    std::uint8_t byte_{};
    core::RingBuffer<std::uint8_t, RX_CAPACITY> queue_{};
    std::uint8_t tx_stage_[TX_SLOT_SIZE]{};
    std::uint16_t tx_size_{0U};
};
}    // namespace unimux::pal::stm32
#endif
