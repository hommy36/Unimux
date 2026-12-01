#include "STM32/Hal1/stm32_spi.hpp"
#include "STM32/stm32_interrupt.hpp"
#include "STM32/Hal1/stm32_pin.hpp"
#include <cstring>

namespace unimux::csp::stm32
{
namespace
{
// HAL 的 Size 参数是 uint16_t,超过就分批传输,片选期间不断开。
constexpr std::size_t MAX_HAL_SIZE = 0xFFFFU;

// 只接收时发送的填充字节。
constexpr std::uint8_t READ_FILL = 0xFFU;

constexpr std::size_t READ_CHUNK = 32U;

constexpr std::size_t MAX_INSTANCES = 4U;

// H7 的缓存行是 32 字节。
constexpr std::size_t CACHE_LINE = 32U;

// DMA 暂存缓冲放 RAM_D2:避开 DMA 访问不到的 DTCM,并按缓存行对齐。
alignas(CACHE_LINE) std::uint8_t dma_tx[MAX_INSTANCES][Stm32Spi::DMA_STAGE_SIZE]
    __attribute__((section(".dma_buffer")));
alignas(CACHE_LINE) std::uint8_t dma_rx[MAX_INSTANCES][Stm32Spi::DMA_STAGE_SIZE]
    __attribute__((section(".dma_buffer")));

// HAL 回调只给句柄,靠这张表反查实例。
Stm32Spi *registry[MAX_INSTANCES]{};

void cs_write(GPIO_TypeDef *port, std::uint16_t pin, bool high) noexcept
{
    if (port != nullptr)
    {
        HAL_GPIO_WritePin(port, pin, high ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }
}

bool decode_cs(Pin cs, GPIO_TypeDef *&port, std::uint16_t &pin) noexcept
{
    if (cs == NO_CS)
    {
        port = nullptr;
        pin = 0U;
        return true;
    }
    port = detail::to_port(cs);
    pin = detail::to_pin_mask(cs);
    return port != nullptr;
}

std::size_t cache_length(std::size_t size) noexcept
{
    return (size + CACHE_LINE - 1U) & ~(CACHE_LINE - 1U);
}

void cache_clean(const void *address, std::size_t size) noexcept
{
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1)
    if ((SCB->CCR & SCB_CCR_DC_Msk) != 0U)
    {
        SCB_CleanDCache_by_Addr(reinterpret_cast<std::uint32_t *>(const_cast<void *>(address)),
                                static_cast<std::int32_t>(cache_length(size)));
    }
#else
    static_cast<void>(address);
    static_cast<void>(size);
#endif
}

void cache_invalidate(const void *address, std::size_t size) noexcept
{
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1)
    if ((SCB->CCR & SCB_CCR_DC_Msk) != 0U)
    {
        SCB_InvalidateDCache_by_Addr(reinterpret_cast<std::uint32_t *>(const_cast<void *>(address)),
                                     static_cast<std::int32_t>(cache_length(size)));
    }
#else
    static_cast<void>(address);
    static_cast<void>(size);
#endif
}

// 轮询事务期间保持片选低,离开作用域自动恢复高。
class ChipSelectGuard
{
public:
    ChipSelectGuard(GPIO_TypeDef *port, std::uint16_t pin) noexcept
        : port_{port}, pin_{pin}
    {
        cs_write(port_, pin_, false);
    }

    ~ChipSelectGuard()
    {
        cs_write(port_, pin_, true);
    }

    ChipSelectGuard(const ChipSelectGuard &) = delete;
    ChipSelectGuard &operator=(const ChipSelectGuard &) = delete;

private:
    GPIO_TypeDef *port_;
    std::uint16_t pin_;
};
}    // namespace

Stm32Spi::Stm32Spi(SPI_HandleTypeDef &handle, SpiMode mode) noexcept
    : handle_{handle}, mode_{mode}
{
    const InterruptMask mask;
    for (std::size_t index = 0U; index < MAX_INSTANCES; ++index)
    {
        if (registry[index] == nullptr)
        {
            registry[index] = this;
            slot_ = static_cast<std::uint8_t>(index);
            break;
        }
    }
}

Stm32Spi::~Stm32Spi() noexcept
{
    const InterruptMask mask;
    if (slot_ < MAX_INSTANCES)
    {
        registry[slot_] = nullptr;
    }
}

bool Stm32Spi::is_ready() const noexcept
{
    return handle_.Instance != nullptr;
}

bool Stm32Spi::claim_idle() noexcept
{
    const InterruptMask mask;
    if (state_ != State::Idle)
    {
        return false;
    }
    state_ = State::Pending;
    return true;
}

void Stm32Spi::release_idle() noexcept
{
    const InterruptMask mask;
    state_ = State::Idle;
}

bool Stm32Spi::is_busy() const noexcept
{
    const InterruptMask mask;
    return state_ != State::Idle;
}

bool Stm32Spi::transfer(const SpiRequest &request, std::uint32_t timeout_ms) noexcept
{
    if (!is_ready() || handle_.Init.DataSize != SPI_DATASIZE_8BIT)
    {
        return false;
    }
    if (request.size == 0U)
    {
        return true;
    }
    if (request.tx == nullptr && request.rx == nullptr)
    {
        return false;
    }
    // 阻塞传输不能在中断里做,也不适合在关中断状态下做。
    if (__get_IPSR() != 0U || __get_PRIMASK() != 0U)
    {
        return false;
    }

    if (mode_ == SpiMode::Dma)
    {
        if (timeout_ms == 0U || !submit(request, SpiCompletion{}))
        {
            return false;
        }
        return wait_dma(timeout_ms);
    }

    if (!decode_cs(request.cs, cs_port_, cs_pin_))
    {
        return false;
    }
    if (!claim_idle())
    {
        return false;
    }
    const StateRelease release{*this};
    return transfer_polling(request, timeout_ms);
}

bool Stm32Spi::transfer_polling(const SpiRequest &request, std::uint32_t timeout_ms) noexcept
{
    const ChipSelectGuard chip_select{cs_port_, cs_pin_};

    // 只接收:用固定的 0xFF 缓冲分块发送。
    std::uint8_t fill[READ_CHUNK];
    for (std::size_t index = 0U; index < READ_CHUNK; ++index)
    {
        fill[index] = READ_FILL;
    }

    const std::uint8_t *tx = request.tx;
    std::uint8_t *rx = request.rx;
    std::size_t remaining = request.size;

    while (remaining > 0U)
    {
        const std::size_t limit = (tx == nullptr) ? READ_CHUNK : MAX_HAL_SIZE;
        const std::size_t chunk = remaining < limit ? remaining : limit;
        const auto hal_size = static_cast<std::uint16_t>(chunk);

        HAL_StatusTypeDef status = HAL_ERROR;
        if (tx != nullptr && rx != nullptr)
        {
            status = HAL_SPI_TransmitReceive(&handle_, const_cast<std::uint8_t *>(tx), rx,
                                             hal_size, timeout_ms);
            tx += chunk;
            rx += chunk;
        }
        else if (tx != nullptr)
        {
            status = HAL_SPI_Transmit(&handle_, const_cast<std::uint8_t *>(tx), hal_size,
                                      timeout_ms);
            tx += chunk;
        }
        else
        {
            status = HAL_SPI_TransmitReceive(&handle_, fill, rx, hal_size, timeout_ms);
            rx += chunk;
        }

        if (status != HAL_OK)
        {
            return false;
        }
        remaining -= chunk;
    }
    return true;
}

bool Stm32Spi::submit(const SpiRequest &request, SpiCompletion done) noexcept
{
    if (mode_ != SpiMode::Dma)
    {
        return false;
    }
    if (!is_ready() || handle_.Init.DataSize != SPI_DATASIZE_8BIT)
    {
        return false;
    }
    if (request.size == 0U || request.size > DMA_STAGE_SIZE)
    {
        return false;
    }
    if (request.tx == nullptr && request.rx == nullptr)
    {
        return false;
    }
    if (slot_ >= MAX_INSTANCES || handle_.hdmatx == nullptr || handle_.hdmarx == nullptr)
    {
        return false;
    }
    // 提交只允许在任务上下文,回调里请改用信号量通知任务。
    if (__get_IPSR() != 0U || __get_PRIMASK() != 0U)
    {
        return false;
    }

    GPIO_TypeDef *cs_port = nullptr;
    std::uint16_t cs_pin = 0U;
    if (!decode_cs(request.cs, cs_port, cs_pin))
    {
        return false;
    }

    if (!claim_idle())
    {
        return false;
    }

    std::uint8_t *tx_stage = dma_tx[slot_];
    std::uint8_t *rx_stage = dma_rx[slot_];

    if (request.tx != nullptr)
    {
        std::memcpy(tx_stage, request.tx, request.size);
    }
    else
    {
        std::memset(tx_stage, READ_FILL, request.size);
    }
    cache_clean(tx_stage, request.size);
    // 接收前失效,避免旧脏行在 DMA 写入后被回写覆盖。
    cache_invalidate(rx_stage, request.size);

    {
        const InterruptMask mask;
        active_ = request;
        done_ = done;
        cs_port_ = cs_port;
        cs_pin_ = cs_pin;
        is_dma_ok_ = false;
    }

    cs_write(cs_port_, cs_pin_, false);
    if (HAL_SPI_TransmitReceive_DMA(&handle_, tx_stage, rx_stage,
                                    static_cast<std::uint16_t>(request.size)) != HAL_OK)
    {
        cs_write(cs_port_, cs_pin_, true);
        const InterruptMask mask;
        done_ = SpiCompletion{};
        state_ = State::Idle;
        return false;
    }
    return true;
}

bool Stm32Spi::wait_dma(std::uint32_t timeout_ms) noexcept
{
    const std::uint32_t start = HAL_GetTick();
    for (;;)
    {
        {
            const InterruptMask mask;
            if (state_ == State::Idle)
            {
                break;
            }
        }
        if ((HAL_GetTick() - start) > timeout_ms)
        {
            abort();
            return false;
        }
        __WFI();
    }
    __DMB();
    return is_dma_ok_;
}

bool Stm32Spi::abort() noexcept
{
    if (mode_ != SpiMode::Dma)
    {
        return false;
    }
    if (__get_IPSR() != 0U || __get_PRIMASK() != 0U)
    {
        return false;
    }

    {
        const InterruptMask mask;
        if (state_ == State::Idle)
        {
            return true;
        }
        state_ = State::Aborting;
    }

    HAL_SPI_Abort(&handle_);
    // H7 的 DMA 流停止后不会自动回到 READY,需要重新初始化。
    if (handle_.hdmatx != nullptr)
    {
        HAL_DMA_Init(handle_.hdmatx);
    }
    if (handle_.hdmarx != nullptr)
    {
        HAL_DMA_Init(handle_.hdmarx);
    }
    cs_write(cs_port_, cs_pin_, true);

    const InterruptMask mask;
    done_ = SpiCompletion{};
    is_dma_ok_ = false;
    state_ = State::Idle;
    return true;
}

void Stm32Spi::finish_dma(bool is_ok) noexcept
{
    {
        const InterruptMask mask;
        if (state_ != State::Pending)
        {
            return;
        }
    }

    const SpiRequest request = active_;
    if (is_ok && request.rx != nullptr && slot_ < MAX_INSTANCES)
    {
        cache_invalidate(dma_rx[slot_], request.size);
        std::memcpy(request.rx, dma_rx[slot_], request.size);
    }
    cs_write(cs_port_, cs_pin_, true);
    is_dma_ok_ = is_ok;

    SpiCompletion done{};
    {
        const InterruptMask mask;
        done = done_;
        done_ = SpiCompletion{};
        __DMB();
        state_ = State::Idle;
    }

    if (done.is_valid())
    {
        done(is_ok);
    }
}

void Stm32Spi::dispatch_complete(SPI_HandleTypeDef *handle) noexcept
{
    for (auto *instance : registry)
    {
        if (instance != nullptr && &instance->handle_ == handle)
        {
            instance->finish_dma(true);
            return;
        }
    }
}

void Stm32Spi::dispatch_error(SPI_HandleTypeDef *handle) noexcept
{
    for (auto *instance : registry)
    {
        if (instance != nullptr && &instance->handle_ == handle)
        {
            instance->finish_dma(false);
            return;
        }
    }
}
}    // namespace unimux::csp::stm32

extern "C" void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)    // NOLINT
{
    unimux::csp::stm32::Stm32Spi::dispatch_complete(hspi);
}

extern "C" void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi)    // NOLINT
{
    unimux::csp::stm32::Stm32Spi::dispatch_error(hspi);
}
