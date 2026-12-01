#include "STM32/Hal2/stm32_uart.hpp"
#include "STM32/stm32_interrupt.hpp"
#include <array>
#if USE_HAL_UART_DMA && USE_HAL_DMA_LINKEDLIST
#include "stm32c5xx_ll_dma.h"
#endif

#if USE_HAL_UART_MODULE
namespace unimux::csp::stm32
{
namespace
{
std::array<Stm32Uart *, 8> instances{};
}

Stm32Uart *Stm32Uart::find(hal_uart_handle_t *uart) noexcept
{
    for (auto *instance : instances)
    {
        if (instance && &instance->uart_ == uart)
        {
            return instance;
        }
    }
    return nullptr;
}

Stm32Uart::~Stm32Uart()
{
    stop();
}

bool Stm32Uart::start() noexcept
{
    const InterruptMask lock;
    if (auto *registered = find(&uart_))
    {
        return registered == this &&
               (HAL_UART_GetRxState(&uart_) != HAL_UART_RX_STATE_IDLE || arm());
    }

    if (HAL_UART_GetState(&uart_) != HAL_UART_STATE_CONFIGURED ||
        (HAL_UART_GetWordLength(&uart_) == HAL_UART_WORD_LENGTH_9_BIT &&
         HAL_UART_GetParity(&uart_) == HAL_UART_PARITY_NONE))
    {
        return false;
    }

    if (mode_ == UartRxMode::DmaIdle)
    {
        return false;    // 普通 DMA 模式只在 Hal1 提供
    }

    if (mode_ == UartRxMode::CircularDmaIdle)
    {
#if USE_HAL_UART_DMA && USE_HAL_DMA_LINKEDLIST
        if (!uart_.hdma_rx || uart_.hdma_rx->xfer_mode != HAL_DMA_XFER_MODE_LINKEDLIST_CIRCULAR)
        {
            return false;
        }
#else
        return false;
#endif
    }

    for (auto &slot : instances)
    {
        if (!slot)
        {
#if USE_HAL_UART_REGISTER_CALLBACKS
            if (HAL_UART_RegisterRxHalfCpltCallback(&uart_, rx_event) != HAL_OK ||
                HAL_UART_RegisterRxCpltCallback(
                    &uart_, [](hal_uart_handle_t *uart, std::uint32_t, hal_uart_rx_event_types_t)
                    { rx_event(uart); }) != HAL_OK ||
                HAL_UART_RegisterErrorCallback(&uart_, rx_error) != HAL_OK)
            {
                return false;
            }
#endif
            queue_.clear();
            slot = this;
            if (arm())
            {
                return true;
            }
            slot = nullptr;
            return false;
        }
    }
    return false;
}

void Stm32Uart::stop() noexcept
{
    {
        const InterruptMask lock;
        bool owns_receiver = false;
        for (auto &slot : instances)
        {
            if (slot == this)
            {
                slot = nullptr;
                owns_receiver = true;
                break;
            }
        }
        // An unregistered wrapper must leave another instance's transfer alone.
        if (!owns_receiver || HAL_UART_GetRxState(&uart_) == HAL_UART_RX_STATE_RESET ||
            HAL_UART_GetRxState(&uart_) == HAL_UART_RX_STATE_IDLE)
        {
            return;
        }
    }
    (void)HAL_UART_AbortReceive(&uart_);
}

bool Stm32Uart::arm() noexcept
{
    dma_.reset();
#if USE_HAL_UART_DMA && USE_HAL_DMA_LINKEDLIST
    if (mode_ == UartRxMode::CircularDmaIdle)
    {
        return HAL_UART_ReceiveToIdle_DMA(&uart_, dma_.bytes.data(), dma_.bytes.size()) == HAL_OK;
    }
#endif
    return HAL_UART_Receive_IT(&uart_, &byte_, 1U) == HAL_OK;
}

void Stm32Uart::rx_event(hal_uart_handle_t *uart) noexcept
{
    const InterruptMask lock;
    auto *self = find(uart);
    if (!self)
    {
        return;
    }

    if (self->mode_ == UartRxMode::Interrupt)
    {
        (void)self->queue_.push(self->byte_);
        (void)self->arm();
        return;
    }

#if USE_HAL_UART_DMA && USE_HAL_DMA_LINKEDLIST
    // USART and DMA notifications can arrive in either order. Sample the current
    // DMA position in both callbacks so an event queued earlier cannot rewind it.
    auto *channel = reinterpret_cast<DMA_Channel_TypeDef *>(uart->hdma_rx->instance);
    const auto remaining = LL_DMA_GetBlkDataLength(channel);
    __DMB();
    self->dma_.collect(remaining, self->queue_);
#endif
}

void Stm32Uart::rx_error(hal_uart_handle_t *uart) noexcept
{
    const InterruptMask lock;
    auto *self = find(uart);
    if (self && HAL_UART_GetRxState(uart) == HAL_UART_RX_STATE_IDLE)
    {
        (void)self->arm();
    }
}

bool Stm32Uart::write(const std::uint8_t *data, std::size_t size, std::uint32_t timeout_ms) noexcept
{
    if (!data || size == 0 || __get_IPSR() || __get_PRIMASK() ||
        HAL_UART_GetState(&uart_) != HAL_UART_STATE_CONFIGURED ||
        (HAL_UART_GetWordLength(&uart_) == HAL_UART_WORD_LENGTH_9_BIT &&
         HAL_UART_GetParity(&uart_) == HAL_UART_PARITY_NONE))
    {
        return false;
    }
    return HAL_UART_Transmit(&uart_, data, size, timeout_ms) == HAL_OK;
}

std::size_t Stm32Uart::read(std::uint8_t *data, std::size_t size) noexcept
{
    const InterruptMask lock;
    const auto view = queue_.peek(data, size);
    queue_.consume_to(view.begin + static_cast<std::uint32_t>(view.size));
    return view.size;
}

core::RingView Stm32Uart::peek(std::uint8_t *data, std::size_t size) const noexcept
{
    const InterruptMask lock;
    return queue_.peek(data, size);
}

void Stm32Uart::consume_to(std::uint32_t position) noexcept
{
    const InterruptMask lock;
    queue_.consume_to(position);
}

std::size_t Stm32Uart::available() const noexcept
{
    const InterruptMask lock;
    return queue_.size();
}
}    // namespace unimux::csp::stm32

#if !USE_HAL_UART_REGISTER_CALLBACKS
extern "C" void HAL_UART_RxCpltCallback(hal_uart_handle_t *uart, std::uint32_t,
                                        hal_uart_rx_event_types_t)
{
    unimux::csp::stm32::Stm32Uart::rx_event(uart);
}

extern "C" void HAL_UART_RxHalfCpltCallback(hal_uart_handle_t *uart)
{
    unimux::csp::stm32::Stm32Uart::rx_event(uart);
}

extern "C" void HAL_UART_ErrorCallback(hal_uart_handle_t *uart)
{
    unimux::csp::stm32::Stm32Uart::rx_error(uart);
}
#endif
#endif
