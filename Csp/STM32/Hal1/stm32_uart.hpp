#pragma once
#include "Ports/uart.hpp"
#include "STM32/Hal1/stm32_hal.hpp"
#include "ring_buffer.hpp"
#include <cstddef>
#include <cstdint>

namespace unimux::csp::stm32
{
// 发送走阻塞接口。接收可选逐字节中断，或 DMA Normal + IDLE。
// 接收中断由 HAL 回调分发,实例通过构造登记到内部注册表。
class Stm32Uart final : public UartPort
{
public:
    static constexpr std::size_t RX_CAPACITY = 256U;

    static constexpr std::size_t DMA_RX_SIZE = 128U;

    explicit Stm32Uart(UART_HandleTypeDef &handle,
                       UartRxMode rx_mode = UartRxMode::Interrupt) noexcept;
    ~Stm32Uart() override;

    Stm32Uart(const Stm32Uart &) = delete;
    Stm32Uart &operator=(const Stm32Uart &) = delete;

    // 使能接收中断。串口外设本身由 CubeMX 初始化。
    // CircularDmaIdle 需要循环 DMA,本后端不支持,返回 false。
    bool start() noexcept;
    void stop() noexcept;

    bool write(const std::uint8_t *data, std::size_t size,
               std::uint32_t timeout_ms) noexcept override;

    std::size_t read(std::uint8_t *data, std::size_t capacity) noexcept override;
    [[nodiscard]] core::RingView peek(std::uint8_t *data,
                                      std::size_t capacity) const noexcept override;
    void consume_to(std::uint32_t position) noexcept override;
    [[nodiscard]] std::size_t available() const noexcept override;

    // 供 HAL 回调反查实例使用。
    [[nodiscard]] UART_HandleTypeDef *handle_ptr() const noexcept
    {
        return &handle_;
    }

    // 由 HAL 接收完成回调调用。
    void dispatch_rx() noexcept;
    void dispatch_rx_event(std::uint16_t size) noexcept;
    // 由 HAL 错误回调调用,重新挂起接收。
    void dispatch_error() noexcept;

private:
    bool arm() noexcept;

    UART_HandleTypeDef &handle_;
    const UartRxMode rx_mode_;
    std::size_t slot_;
    bool is_started_{false};
    core::RingBuffer<std::uint8_t, RX_CAPACITY> queue_{};
    std::uint8_t rx_byte_{0U};
};
}    // namespace unimux::csp::stm32
