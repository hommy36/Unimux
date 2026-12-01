#include "STM32/Hal1/stm32_uart.hpp"
#include "STM32/stm32_interrupt.hpp"

namespace
{
constexpr std::size_t MAX_INSTANCES = 8U;
constexpr std::size_t CACHE_LINE_SIZE = 32U;
using unimux::csp::stm32::Stm32Uart;
alignas(CACHE_LINE_SIZE) std::uint8_t dma_rx[MAX_INSTANCES][Stm32Uart::DMA_RX_SIZE]
    __attribute__((section(".dma_buffer")));

void invalidate_dma_rx(std::uint8_t *buffer) noexcept
{
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
    if ((SCB->CCR & SCB_CCR_DC_Msk) != 0U)
    {
        SCB_InvalidateDCache_by_Addr(reinterpret_cast<std::uint32_t *>(buffer),
                                     Stm32Uart::DMA_RX_SIZE);
    }
#else
    (void)buffer;
#endif
}

unimux::csp::stm32::Stm32Uart *g_instances[MAX_INSTANCES]{};

unimux::csp::stm32::Stm32Uart *find_instance(UART_HandleTypeDef *handle) noexcept
{
    for (std::size_t i = 0U; i < MAX_INSTANCES; ++i)
    {
        if (g_instances[i] != nullptr && g_instances[i]->handle_ptr() == handle)
        {
            return g_instances[i];
        }
    }
    return nullptr;
}
}    // namespace

namespace unimux::csp::stm32
{
Stm32Uart::Stm32Uart(UART_HandleTypeDef &handle, UartRxMode rx_mode) noexcept
    : handle_{handle}, rx_mode_{rx_mode}, slot_{MAX_INSTANCES}
{
    const InterruptMask mask;
    if (find_instance(&handle_) != nullptr)
    {
        return;
    }
    for (std::size_t index = 0U; index < MAX_INSTANCES; ++index)
    {
        if (g_instances[index] == nullptr)
        {
            g_instances[index] = this;
            slot_ = index;
            break;
        }
    }
}

Stm32Uart::~Stm32Uart()
{
    stop();
    const InterruptMask mask;
    if (slot_ < MAX_INSTANCES)
    {
        g_instances[slot_] = nullptr;
    }
}

bool Stm32Uart::start() noexcept
{
    const InterruptMask mask;
    if (is_started_)
    {
        return true;
    }
    if (handle_.Instance == nullptr || slot_ >= MAX_INSTANCES ||
        rx_mode_ == UartRxMode::CircularDmaIdle ||
        (handle_.Init.WordLength == UART_WORDLENGTH_9B && handle_.Init.Parity == UART_PARITY_NONE))
    {
        return false;
    }
    queue_.clear();
    is_started_ = true;
    if (!arm())
    {
        is_started_ = false;
        return false;
    }
    return true;
}

void Stm32Uart::stop() noexcept
{
    {
        const InterruptMask mask;
        if (!is_started_)
        {
            return;
        }
        is_started_ = false;
    }
    HAL_UART_AbortReceive(&handle_);
}

bool Stm32Uart::arm() noexcept
{
    if (rx_mode_ == UartRxMode::Interrupt)
    {
        return HAL_UART_Receive_IT(&handle_, &rx_byte_, 1U) == HAL_OK;
    }
// H5/U5 改用 GPDMA，字段名和中断宏都和 F4 系的老 DMA 不同，
// 这里只对老 DMA 生效；H5 走 DMA 收包暂不支持，arm() 会返回 false。
#if defined(HAL_UART_RECEPTION_TOIDLE) && defined(DMA_MDATAALIGN_BYTE)
    if (handle_.hdmarx == nullptr || handle_.hdmarx->Init.Mode != DMA_NORMAL ||
        handle_.hdmarx->Init.MemDataAlignment != DMA_MDATAALIGN_BYTE ||
        handle_.hdmarx->Init.PeriphDataAlignment != DMA_PDATAALIGN_BYTE ||
        handle_.hdmarx->Init.MemInc != DMA_MINC_ENABLE)
    {
        return false;
    }

    auto *stage = dma_rx[slot_];
    invalidate_dma_rx(stage);
    if (HAL_UARTEx_ReceiveToIdle_DMA(&handle_, stage, DMA_RX_SIZE) != HAL_OK)
    {
        return false;
    }
    __HAL_DMA_DISABLE_IT(handle_.hdmarx, DMA_IT_HT);
    return true;
#else
    return false;
#endif
}

void Stm32Uart::dispatch_rx() noexcept
{
    if (is_started_ && rx_mode_ == UartRxMode::Interrupt)
    {
        (void)queue_.push(rx_byte_);
        is_started_ = arm();
    }
}

void Stm32Uart::dispatch_rx_event(std::uint16_t size) noexcept
{
#if defined(HAL_UART_RECEPTION_TOIDLE)
    const InterruptMask mask;
    if (!is_started_ || rx_mode_ != UartRxMode::DmaIdle ||
        HAL_UARTEx_GetRxEventType(&handle_) == HAL_UART_RXEVENT_HT)
    {
        return;
    }
    auto *stage = dma_rx[slot_];
    invalidate_dma_rx(stage);
    const std::size_t received = size < DMA_RX_SIZE ? size : DMA_RX_SIZE;
    for (std::size_t index = 0U; index < received; ++index)
    {
        (void)queue_.push(stage[index]);
    }
    is_started_ = arm();
#else
    (void)size;
#endif
}

void Stm32Uart::dispatch_error() noexcept
{
    const InterruptMask mask;
    if (is_started_ && handle_.RxState == HAL_UART_STATE_READY)
    {
        is_started_ = arm();
    }
}

bool Stm32Uart::write(const std::uint8_t *data, std::size_t size,
                      std::uint32_t timeout_ms) noexcept
{
    if (data == nullptr || size == 0U || handle_.Instance == nullptr || slot_ >= MAX_INSTANCES ||
        (handle_.Init.WordLength == UART_WORDLENGTH_9B && handle_.Init.Parity == UART_PARITY_NONE))
    {
        return false;
    }
    if (__get_IPSR() != 0U || __get_PRIMASK() != 0U)
    {
        return false;
    }
    if (handle_.gState != HAL_UART_STATE_READY)
    {
        return false;
    }

    std::size_t offset = 0U;
    while (offset < size)
    {
        const std::size_t remaining = size - offset;
        const std::uint16_t chunk = remaining > 0xFFFFU
                                        ? static_cast<std::uint16_t>(0xFFFFU)
                                        : static_cast<std::uint16_t>(remaining);
        if (HAL_UART_Transmit(&handle_, const_cast<std::uint8_t *>(data + offset),
                              chunk, timeout_ms) != HAL_OK)
        {
            return false;
        }
        offset += chunk;
    }
    return true;
}

std::size_t Stm32Uart::read(std::uint8_t *data, std::size_t capacity) noexcept
{
    if (data == nullptr || capacity == 0U)
    {
        return 0U;
    }

    // 拷贝与推进读位置在同一临界区内完成,避免槽位被覆盖。
    const InterruptMask mask;
    const core::RingView view = queue_.peek(data, capacity);
    queue_.consume_to(view.begin + static_cast<std::uint32_t>(view.size));
    return view.size;
}

core::RingView Stm32Uart::peek(std::uint8_t *data, std::size_t capacity) const noexcept
{
    const InterruptMask mask;
    return queue_.peek(data, capacity);
}

void Stm32Uart::consume_to(std::uint32_t position) noexcept
{
    const InterruptMask mask;
    queue_.consume_to(position);
}

std::size_t Stm32Uart::available() const noexcept
{
    return queue_.size();
}
}    // namespace unimux::csp::stm32

extern "C" void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    auto *uart = find_instance(huart);
    if (uart != nullptr)
    {
        uart->dispatch_rx();
    }
}

extern "C" void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    auto *uart = find_instance(huart);
    if (uart != nullptr)
    {
        uart->dispatch_error();
    }
}

#if defined(HAL_UART_RECEPTION_TOIDLE)
extern "C" void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, std::uint16_t size)
{
    auto *uart = find_instance(huart);
    if (uart != nullptr)
    {
        uart->dispatch_rx_event(size);
    }
}
#endif
