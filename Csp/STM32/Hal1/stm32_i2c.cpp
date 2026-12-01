#include "STM32/Hal1/stm32_i2c.hpp"
#include "STM32/stm32_interrupt.hpp"
#include <cstring>

namespace unimux::csp::stm32
{
namespace
{
// HAL 的 Size 参数是 uint16_t,超过就分批传输。
constexpr std::size_t MAX_HAL_SIZE = 0xFFFFU;

constexpr std::size_t MAX_INSTANCES = 4U;

// H7 的缓存行是 32 字节。
constexpr std::size_t CACHE_LINE = 32U;

// DMA 暂存缓冲放 RAM_D2:避开 DMA 访问不到的 DTCM,并按缓存行对齐。
alignas(CACHE_LINE) std::uint8_t dma_tx[MAX_INSTANCES][Stm32I2c::DMA_STAGE_SIZE]
    __attribute__((section(".dma_buffer")));
alignas(CACHE_LINE) std::uint8_t dma_rx[MAX_INSTANCES][Stm32I2c::DMA_STAGE_SIZE]
    __attribute__((section(".dma_buffer")));

// HAL 回调只给句柄,靠这张表反查实例。
Stm32I2c *registry[MAX_INSTANCES]{};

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
}    // namespace

Stm32I2c::Stm32I2c(I2C_HandleTypeDef &handle) noexcept
    : handle_{handle}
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

Stm32I2c::~Stm32I2c() noexcept
{
    const InterruptMask mask;
    if (slot_ < MAX_INSTANCES)
    {
        registry[slot_] = nullptr;
    }
}

bool Stm32I2c::can_start(std::uint8_t address) const noexcept
{
    // 阻塞事务依赖 SysTick 计时,关中断时超时永远不会到。
    return handle_.Instance != nullptr && address <= 0x7FU &&
           __get_IPSR() == 0U && __get_PRIMASK() == 0U &&
           state_ == State::Idle && handle_.State == HAL_I2C_STATE_READY;
}

bool Stm32I2c::claim_idle() noexcept
{
    const InterruptMask mask;
    if (state_ != State::Idle)
    {
        return false;
    }
    state_ = State::Pending;
    return true;
}

bool Stm32I2c::write(std::uint8_t address, const std::uint8_t *data,
                     std::size_t size, std::uint32_t timeout_ms) noexcept
{
    if (data == nullptr || size == 0U || !can_start(address))
    {
        return false;
    }

    const std::uint16_t hal_address = static_cast<std::uint16_t>(address) << 1U;
    std::size_t offset = 0U;
    while (offset < size)
    {
        const std::size_t remaining = size - offset;
        const std::uint16_t chunk = remaining > MAX_HAL_SIZE
                                        ? static_cast<std::uint16_t>(MAX_HAL_SIZE)
                                        : static_cast<std::uint16_t>(remaining);
        if (HAL_I2C_Master_Transmit(&handle_, hal_address,
                                    const_cast<std::uint8_t *>(data + offset),
                                    chunk, timeout_ms) != HAL_OK)
        {
            return false;
        }
        offset += chunk;
    }
    return true;
}

bool Stm32I2c::read(std::uint8_t address, std::uint8_t *data,
                    std::size_t size, std::uint32_t timeout_ms) noexcept
{
    if (data == nullptr || size == 0U || !can_start(address))
    {
        return false;
    }

    const std::uint16_t hal_address = static_cast<std::uint16_t>(address) << 1U;
    std::size_t offset = 0U;
    while (offset < size)
    {
        const std::size_t remaining = size - offset;
        const std::uint16_t chunk = remaining > MAX_HAL_SIZE
                                        ? static_cast<std::uint16_t>(MAX_HAL_SIZE)
                                        : static_cast<std::uint16_t>(remaining);
        if (HAL_I2C_Master_Receive(&handle_, hal_address, data + offset, chunk,
                                   timeout_ms) != HAL_OK)
        {
            return false;
        }
        offset += chunk;
    }
    return true;
}

bool Stm32I2c::write_read(std::uint8_t address, const std::uint8_t *tx,
                          std::size_t tx_size, std::uint8_t *rx,
                          std::size_t rx_size, std::uint32_t timeout_ms) noexcept
{
    if (rx == nullptr || rx_size == 0U || rx_size > MAX_HAL_SIZE || !can_start(address))
    {
        return false;
    }

    const std::uint16_t hal_address = static_cast<std::uint16_t>(address) << 1U;
    if (tx_size == 0U)
    {
        return HAL_I2C_Master_Receive(&handle_, hal_address, rx,
                                      static_cast<std::uint16_t>(rx_size), timeout_ms) == HAL_OK;
    }
    if (tx == nullptr || tx_size > 2U)
    {
        return false;
    }

    // HAL 的阻塞组合事务只支持 1 或 2 字节子地址,足够覆盖寄存器和 EEPROM。
    const std::uint16_t mem_address = tx_size == 1U
                                          ? static_cast<std::uint16_t>(tx[0])
                                          : static_cast<std::uint16_t>((static_cast<std::uint16_t>(tx[0]) << 8U) |
                                                                       static_cast<std::uint16_t>(tx[1]));
    const std::uint16_t mem_size = tx_size == 1U ? I2C_MEMADD_SIZE_8BIT : I2C_MEMADD_SIZE_16BIT;
    return HAL_I2C_Mem_Read(&handle_, hal_address, mem_address, mem_size, rx,
                            static_cast<std::uint16_t>(rx_size), timeout_ms) == HAL_OK;
}

bool Stm32I2c::recover() noexcept
{
    if (handle_.Instance == nullptr || __get_IPSR() != 0U || __get_PRIMASK() != 0U)
    {
        return false;
    }
    if (HAL_I2C_DeInit(&handle_) != HAL_OK)
    {
        return false;
    }
    return HAL_I2C_Init(&handle_) == HAL_OK;
}

bool Stm32I2c::submit(const I2cRequest &request, I2cCompletion done) noexcept
{
    if (handle_.Instance == nullptr || request.address > 0x7FU || slot_ >= MAX_INSTANCES)
    {
        return false;
    }
    // 提交只允许在任务上下文,回调里请改用信号量通知任务。
    if (__get_IPSR() != 0U || __get_PRIMASK() != 0U)
    {
        return false;
    }

    const bool is_write = request.rx == nullptr || request.rx_size == 0U;
    std::uint16_t mem_address = 0U;
    std::uint16_t mem_size = 0U;

    if (is_write)
    {
        if (request.tx == nullptr || request.tx_size == 0U ||
            request.tx_size > DMA_STAGE_SIZE || handle_.hdmatx == nullptr)
        {
            return false;
        }
    }
    else
    {
        if (request.rx_size > DMA_STAGE_SIZE || handle_.hdmarx == nullptr)
        {
            return false;
        }
        if (request.tx_size != 0U)
        {
            if (request.tx == nullptr || request.tx_size > 2U)
            {
                return false;
            }
            mem_address = request.tx_size == 1U
                              ? static_cast<std::uint16_t>(request.tx[0])
                              : static_cast<std::uint16_t>(
                                    (static_cast<std::uint16_t>(request.tx[0]) << 8U) |
                                    static_cast<std::uint16_t>(request.tx[1]));
            mem_size = request.tx_size == 1U ? I2C_MEMADD_SIZE_8BIT : I2C_MEMADD_SIZE_16BIT;
        }
    }

    if (!claim_idle())
    {
        return false;
    }

    std::uint8_t *tx_stage = dma_tx[slot_];
    std::uint8_t *rx_stage = dma_rx[slot_];

    if (is_write)
    {
        std::memcpy(tx_stage, request.tx, request.tx_size);
        cache_clean(tx_stage, request.tx_size);
    }
    else
    {
        // 接收前失效,避免旧脏行在 DMA 写入后被回写覆盖。
        cache_invalidate(rx_stage, request.rx_size);
    }

    {
        const InterruptMask mask;
        active_ = request;
        done_ = done;
        address_ = static_cast<std::uint16_t>(request.address) << 1U;
    }

    HAL_StatusTypeDef status = HAL_ERROR;
    if (is_write)
    {
        status = HAL_I2C_Master_Transmit_DMA(&handle_, address_, tx_stage,
                                             static_cast<std::uint16_t>(request.tx_size));
    }
    else if (request.tx_size == 0U)
    {
        status = HAL_I2C_Master_Receive_DMA(&handle_, address_, rx_stage,
                                            static_cast<std::uint16_t>(request.rx_size));
    }
    else
    {
        status = HAL_I2C_Mem_Read_DMA(&handle_, address_, mem_address, mem_size, rx_stage,
                                      static_cast<std::uint16_t>(request.rx_size));
    }

    if (status != HAL_OK)
    {
        const InterruptMask mask;
        done_ = I2cCompletion{};
        state_ = State::Idle;
        return false;
    }
    return true;
}

bool Stm32I2c::abort() noexcept
{
    if (__get_IPSR() != 0U || __get_PRIMASK() != 0U)
    {
        return false;
    }

    {
        const InterruptMask mask;
        if (state_ == State::Idle || state_ == State::Aborting)
        {
            return true;
        }
        state_ = State::Aborting;
    }

    if (HAL_I2C_Master_Abort_IT(&handle_, address_) != HAL_OK)
    {
        const InterruptMask mask;
        if (state_ == State::Aborting)
        {
            state_ = State::Pending;
        }
        return false;
    }
    return true;
}

bool Stm32I2c::is_busy() const noexcept
{
    const InterruptMask mask;
    return state_ != State::Idle;
}

Stm32I2c *Stm32I2c::find(I2C_HandleTypeDef *handle) noexcept
{
    for (auto *instance : registry)
    {
        if (instance != nullptr && &instance->handle_ == handle)
        {
            return instance;
        }
    }
    return nullptr;
}

void Stm32I2c::finish(bool is_ok) noexcept
{
    State state = State::Idle;
    {
        const InterruptMask mask;
        state = state_;
    }
    if (state == State::Idle)
    {
        return;
    }

    const I2cRequest request = active_;
    if (is_ok && request.rx != nullptr && request.rx_size > 0U && slot_ < MAX_INSTANCES)
    {
        cache_invalidate(dma_rx[slot_], request.rx_size);
        std::memcpy(request.rx, dma_rx[slot_], request.rx_size);
    }

    I2cCompletion done{};
    {
        const InterruptMask mask;
        done = done_;
        done_ = I2cCompletion{};
        __DMB();
        state_ = State::Idle;
    }

    // 中止流程不通知调用方,与 SpiAsync::abort 一致。
    if (state != State::Aborting && done.is_valid())
    {
        done(is_ok);
    }
}

void Stm32I2c::dispatch_tx_complete(I2C_HandleTypeDef *handle) noexcept
{
    Stm32I2c *instance = find(handle);
    if (instance != nullptr)
    {
        instance->finish(true);
    }
}

void Stm32I2c::dispatch_rx_complete(I2C_HandleTypeDef *handle) noexcept
{
    Stm32I2c *instance = find(handle);
    if (instance != nullptr)
    {
        instance->finish(true);
    }
}

void Stm32I2c::dispatch_mem_rx_complete(I2C_HandleTypeDef *handle) noexcept
{
    Stm32I2c *instance = find(handle);
    if (instance != nullptr)
    {
        instance->finish(true);
    }
}

void Stm32I2c::dispatch_error(I2C_HandleTypeDef *handle) noexcept
{
    Stm32I2c *instance = find(handle);
    if (instance != nullptr)
    {
        instance->finish(false);
    }
}

void Stm32I2c::dispatch_abort(I2C_HandleTypeDef *handle) noexcept
{
    Stm32I2c *instance = find(handle);
    if (instance != nullptr)
    {
        instance->finish(false);
    }
}
}    // namespace unimux::csp::stm32

extern "C" void HAL_I2C_MasterTxCpltCallback(I2C_HandleTypeDef *hi2c)    // NOLINT
{
    unimux::csp::stm32::Stm32I2c::dispatch_tx_complete(hi2c);
}

extern "C" void HAL_I2C_MasterRxCpltCallback(I2C_HandleTypeDef *hi2c)    // NOLINT
{
    unimux::csp::stm32::Stm32I2c::dispatch_rx_complete(hi2c);
}

extern "C" void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c)    // NOLINT
{
    unimux::csp::stm32::Stm32I2c::dispatch_mem_rx_complete(hi2c);
}

extern "C" void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)    // NOLINT
{
    unimux::csp::stm32::Stm32I2c::dispatch_error(hi2c);
}

extern "C" void HAL_I2C_AbortCpltCallback(I2C_HandleTypeDef *hi2c)    // NOLINT
{
    unimux::csp::stm32::Stm32I2c::dispatch_abort(hi2c);
}
