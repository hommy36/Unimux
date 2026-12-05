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
 * @brief 提供 STM32 HAL2 I2C 端口的具体实现。
================================================================================
 */
#include "Platform/STM32/Hal2/stm32_i2c.hpp"
#include "Platform/STM32/stm32_interrupt.hpp"
#include <algorithm>
#include <array>
#include <limits>

#if USE_HAL_I2C_MODULE
namespace unimux::pal::stm32
{
namespace
{
constexpr std::size_t MAX_INSTANCES = 4U;

alignas(32) std::uint8_t dma_tx[MAX_INSTANCES][Stm32I2c::DMA_STAGE_SIZE];
alignas(32) std::uint8_t dma_rx[MAX_INSTANCES][Stm32I2c::DMA_STAGE_SIZE];

Stm32I2c *registry[MAX_INSTANCES]{};

core::Status error_from_hal(const hal_i2c_handle_t &bus, hal_status_t status) noexcept
{
    using core::Source;
    using core::StatusCode;

    if (status == HAL_BUSY)
    {
        return {StatusCode::Busy, Source::Pal, static_cast<std::uint16_t>(status)};
    }
    if (status == HAL_TIMEOUT)
    {
        return {StatusCode::Timeout, Source::Pal, static_cast<std::uint16_t>(status)};
    }
    // 从机 NACK 属于设备无应答，和总线电气故障分开报。
    if ((bus.last_error_codes & HAL_I2C_ERROR_AF) != 0U)
    {
        return {StatusCode::NotReady, Source::Pal,
                static_cast<std::uint16_t>(bus.last_error_codes & 0xFFU)};
    }
    return {StatusCode::PlatformError, Source::Pal,
            static_cast<std::uint16_t>(bus.last_error_codes & 0xFFU)};
}
}    // namespace

Stm32I2c::Stm32I2c(hal_i2c_handle_t &bus, Reinitialize reinitialize) noexcept
    : bus_{bus}, reinitialize_{reinitialize}
{
    const InterruptMask lock;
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

Stm32I2c::~Stm32I2c()
{
    if (state_ == State::Pending || state_ == State::Aborting)
    {
        (void)HAL_I2C_MASTER_Abort_IT(&bus_, address_ << 1U);
    }
    const InterruptMask lock;
    if (slot_ < MAX_INSTANCES)
    {
        registry[slot_] = nullptr;
    }
}

Stm32I2c *Stm32I2c::find(hal_i2c_handle_t *handle) noexcept
{
    for (auto *instance : registry)
    {
        if (instance != nullptr && &instance->bus_ == handle)
        {
            return instance;
        }
    }
    return nullptr;
}

core::Status Stm32I2c::check_request(std::uint8_t address) const noexcept
{
    using core::Source;
    using core::StatusCode;

    if (address > 0x7FU || HAL_I2C_GetState(&bus_) == HAL_I2C_STATE_RESET)
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }
    if (is_blocking_forbidden_context())
    {
        return {StatusCode::InvalidContext, Source::Pal};
    }
    return core::Ok;
}

bool Stm32I2c::can_start() const noexcept
{
    return state_ == State::Idle && HAL_I2C_GetState(&bus_) == HAL_I2C_STATE_IDLE;
}

bool Stm32I2c::claim(State target) noexcept
{
    const InterruptMask lock;
    if (state_ != State::Idle)
    {
        return false;
    }
    state_ = target;
    return true;
}

void Stm32I2c::release_idle() noexcept
{
    const InterruptMask lock;
    // 只释放自己抢下的 Blocking/Pending；被 recover() 接管(Recovering)时不能覆盖。
    if (state_ == State::Blocking || state_ == State::Pending)
    {
        state_ = State::Idle;
    }
}

core::Status Stm32I2c::write(std::uint8_t address, const std::uint8_t *data,
                             std::size_t size, core::Duration timeout) noexcept
{
    using core::Source;
    using core::StatusCode;

    if (data == nullptr || size == 0U || size > std::numeric_limits<std::uint32_t>::max())
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }
    const auto request_status = check_request(address);
    if (!request_status)
    {
        return request_status;
    }
    if (!can_start() || !claim(State::Blocking))
    {
        return {StatusCode::Busy, Source::Pal};
    }

    const hal_status_t status = HAL_I2C_MASTER_Transmit(
        &bus_, static_cast<std::uint32_t>(address) << 1U, data,
        static_cast<std::uint32_t>(size), core::to_ms(timeout));
    release_idle();
    return status == HAL_OK ? core::Ok : error_from_hal(bus_, status);
}

core::Status Stm32I2c::read(std::uint8_t address, std::uint8_t *data,
                            std::size_t size, core::Duration timeout) noexcept
{
    using core::Source;
    using core::StatusCode;

    if (data == nullptr || size == 0U || size > std::numeric_limits<std::uint32_t>::max())
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }
    const auto request_status = check_request(address);
    if (!request_status)
    {
        return request_status;
    }
    if (!can_start() || !claim(State::Blocking))
    {
        return {StatusCode::Busy, Source::Pal};
    }

    const hal_status_t status = HAL_I2C_MASTER_Receive(
        &bus_, static_cast<std::uint32_t>(address) << 1U, data,
        static_cast<std::uint32_t>(size), core::to_ms(timeout));
    release_idle();
    return status == HAL_OK ? core::Ok : error_from_hal(bus_, status);
}

core::Status Stm32I2c::write_read(std::uint8_t address, const std::uint8_t *tx,
                                  std::size_t tx_size, std::uint8_t *rx,
                                  std::size_t rx_size, core::Duration timeout) noexcept
{
    using core::Source;
    using core::StatusCode;

    if (tx_size == 0U)
    {
        return read(address, rx, rx_size, timeout);
    }
    if (rx_size == 0U)
    {
        return write(address, tx, tx_size, timeout);
    }
    if (tx == nullptr || rx == nullptr || tx_size > 2U ||
        rx_size > std::numeric_limits<std::uint32_t>::max())
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }
    const auto request_status = check_request(address);
    if (!request_status)
    {
        return request_status;
    }
    if (!can_start() || !claim(State::Blocking))
    {
        return {StatusCode::Busy, Source::Pal};
    }

    const auto reg = tx_size == 1U ? static_cast<std::uint32_t>(tx[0])
                                   : (static_cast<std::uint32_t>(tx[0]) << 8U) | tx[1];
    const auto mem_size =
        tx_size == 1U ? HAL_I2C_MEM_ADDR_8BIT : HAL_I2C_MEM_ADDR_16BIT;
    const hal_status_t status = HAL_I2C_MASTER_MemRead(
        &bus_, static_cast<std::uint32_t>(address) << 1U, reg, mem_size, rx,
        static_cast<std::uint32_t>(rx_size), core::to_ms(timeout));
    release_idle();
    return status == HAL_OK ? core::Ok : error_from_hal(bus_, status);
}

core::Status Stm32I2c::recover() noexcept
{
    using core::Source;
    using core::StatusCode;

    if (reinitialize_ == nullptr)
    {
        return {StatusCode::Unsupported, Source::Pal};
    }
    if (is_blocking_forbidden_context())
    {
        return {StatusCode::InvalidContext, Source::Pal};
    }
    if (!claim(State::Recovering))
    {
        return {StatusCode::Busy, Source::Pal};
    }
    const bool ok = reinitialize_(bus_);
    {
        const InterruptMask lock;
        if (state_ == State::Recovering)
        {
            state_ = State::Idle;
        }
    }
    return ok ? core::Ok : core::Status{StatusCode::PlatformError, Source::Pal};
}

core::Status Stm32I2c::submit(const I2cRequest &request, I2cCompletion callback) noexcept
{
    using core::Source;
    using core::StatusCode;

    if (request.address > 0x7FU || (request.tx_size == 0U && request.rx_size == 0U) ||
        (request.tx_size > 0U && request.tx == nullptr) ||
        (request.rx_size > 0U && request.rx == nullptr) ||
        (request.rx_size > 0U && request.tx_size > 2U) ||
        request.tx_size > DMA_STAGE_SIZE || request.rx_size > DMA_STAGE_SIZE)
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }
    const auto request_status = check_request(request.address);
    if (!request_status)
    {
        return request_status;
    }
    if (!can_start() || !claim(State::Pending))
    {
        return {StatusCode::Busy, Source::Pal};
    }

#if defined(USE_HAL_I2C_DMA) && (USE_HAL_I2C_DMA == 1)
    if ((request.tx_size > 0U && bus_.hdma_tx == nullptr) ||
        (request.rx_size > 0U && bus_.hdma_rx == nullptr))
    {
        release_idle();
        return {StatusCode::Unsupported, Source::Pal};
    }

#if defined(USE_HAL_I2C_REGISTER_CALLBACKS) && (USE_HAL_I2C_REGISTER_CALLBACKS == 1)
    if (HAL_I2C_MASTER_RegisterTxCpltCallback(
            &bus_, [](hal_i2c_handle_t *handle) { dispatch_tx_complete(handle); }) != HAL_OK ||
        HAL_I2C_MASTER_RegisterRxCpltCallback(
            &bus_, [](hal_i2c_handle_t *handle) { dispatch_rx_complete(handle); }) != HAL_OK ||
        HAL_I2C_MASTER_RegisterMemRxCpltCallback(
            &bus_, [](hal_i2c_handle_t *handle) { dispatch_mem_rx_complete(handle); }) != HAL_OK ||
        HAL_I2C_RegisterErrorCallback(
            &bus_, [](hal_i2c_handle_t *handle) { dispatch_error(handle); }) != HAL_OK ||
        HAL_I2C_RegisterAbortCpltCallback(
            &bus_, [](hal_i2c_handle_t *handle) { dispatch_abort(handle); }) != HAL_OK)
    {
        release_idle();
        return {StatusCode::PlatformError, Source::Pal};
    }
#endif

    if (request.tx_size > 0U)
    {
        std::copy_n(request.tx, request.tx_size, dma_tx[slot_]);
    }
    {
        const InterruptMask lock;
        active_ = request;
        address_ = static_cast<std::uint16_t>(request.address);
        done_callback_ = callback;
    }

    const auto address = static_cast<std::uint32_t>(request.address) << 1U;
    hal_status_t status;
    if (request.tx_size == 0U)
    {
        status = HAL_I2C_MASTER_Receive_DMA(&bus_, address, dma_rx[slot_],
                                            static_cast<std::uint32_t>(request.rx_size));
    }
    else if (request.rx_size == 0U)
    {
        status = HAL_I2C_MASTER_Transmit_DMA(&bus_, address, dma_tx[slot_],
                                             static_cast<std::uint32_t>(request.tx_size));
    }
    else
    {
        const auto reg = request.tx_size == 1U
                             ? static_cast<std::uint32_t>(request.tx[0])
                             : (static_cast<std::uint32_t>(request.tx[0]) << 8U) | request.tx[1];
        const auto mem_size =
            request.tx_size == 1U ? HAL_I2C_MEM_ADDR_8BIT : HAL_I2C_MEM_ADDR_16BIT;
        status = HAL_I2C_MASTER_MemRead_DMA(&bus_, address, reg, mem_size, dma_rx[slot_],
                                            static_cast<std::uint32_t>(request.rx_size));
    }
    if (status != HAL_OK)
    {
        const InterruptMask lock;
        done_callback_ = I2cCompletion{};
        active_.rx = nullptr;
        state_ = State::Idle;
        return error_from_hal(bus_, status);
    }
    return core::Ok;
#else
    (void)callback;
    release_idle();
    return {StatusCode::Unsupported, Source::Pal};
#endif
}

core::Status Stm32I2c::abort() noexcept
{
    using core::Source;
    using core::StatusCode;

    if (is_blocking_forbidden_context())
    {
        return {StatusCode::InvalidContext, Source::Pal};
    }

    {
        const InterruptMask lock;
        if (state_ == State::Idle)
        {
            return core::Ok;
        }
        if (state_ == State::Blocking || state_ == State::Recovering ||
            state_ == State::Aborting)
        {
            return {StatusCode::Busy, Source::Pal};
        }
        state_ = State::Aborting;
    }

#if defined(USE_HAL_I2C_DMA) && (USE_HAL_I2C_DMA == 1)
    if (HAL_I2C_MASTER_Abort_IT(&bus_, static_cast<std::uint32_t>(address_) << 1U) == HAL_OK)
    {
        return core::Ok;
    }
#endif
    {
        const InterruptMask lock;
        state_ = State::Pending;
    }
    return {StatusCode::PlatformError, Source::Pal};
}

bool Stm32I2c::is_busy() const noexcept
{
    const InterruptMask lock;
    return state_ != State::Idle;
}

void Stm32I2c::finish(core::Status status, bool notify) noexcept
{
    I2cCompletion callback{};
    {
        const InterruptMask lock;
        if (state_ != State::Pending && state_ != State::Aborting)
        {
            return;
        }
        if (notify && status.is_ok() && active_.rx != nullptr && slot_ < MAX_INSTANCES)
        {
            std::copy_n(dma_rx[slot_], active_.rx_size, active_.rx);
        }
        if (notify)
        {
            callback = done_callback_;
        }
        done_callback_ = I2cCompletion{};
        active_.rx = nullptr;
        state_ = State::Idle;
    }
    if (callback.is_valid())
    {
        // in_isr 现场判定：完成回调通常在 DMA 中断里触发。
        callback(in_interrupt_context(), status);
    }
}

void Stm32I2c::dispatch_tx_complete(hal_i2c_handle_t *handle) noexcept
{
    if (auto *instance = find(handle))
    {
        instance->finish(core::Ok, true);
    }
}

void Stm32I2c::dispatch_rx_complete(hal_i2c_handle_t *handle) noexcept
{
    if (auto *instance = find(handle))
    {
        instance->finish(core::Ok, true);
    }
}

void Stm32I2c::dispatch_mem_rx_complete(hal_i2c_handle_t *handle) noexcept
{
    if (auto *instance = find(handle))
    {
        instance->finish(core::Ok, true);
    }
}

void Stm32I2c::dispatch_error(hal_i2c_handle_t *handle) noexcept
{
    if (auto *instance = find(handle))
    {
        instance->finish({core::StatusCode::PlatformError, core::Source::Pal}, true);
    }
}

void Stm32I2c::dispatch_abort(hal_i2c_handle_t *handle) noexcept
{
    if (auto *instance = find(handle))
    {
        instance->finish({core::StatusCode::PlatformError, core::Source::Pal}, false);
    }
}
}    // namespace unimux::pal::stm32

#if defined(USE_HAL_I2C_DMA) && (USE_HAL_I2C_DMA == 1) && \
    (!defined(USE_HAL_I2C_REGISTER_CALLBACKS) || (USE_HAL_I2C_REGISTER_CALLBACKS == 0))
extern "C" void HAL_I2C_MASTER_TxCpltCallback(hal_i2c_handle_t *hi2c)
{
    unimux::pal::stm32::Stm32I2c::dispatch_tx_complete(hi2c);
}

extern "C" void HAL_I2C_MASTER_RxCpltCallback(hal_i2c_handle_t *hi2c)
{
    unimux::pal::stm32::Stm32I2c::dispatch_rx_complete(hi2c);
}

extern "C" void HAL_I2C_MASTER_MemRxCpltCallback(hal_i2c_handle_t *hi2c)
{
    unimux::pal::stm32::Stm32I2c::dispatch_mem_rx_complete(hi2c);
}

extern "C" void HAL_I2C_ErrorCallback(hal_i2c_handle_t *hi2c)
{
    unimux::pal::stm32::Stm32I2c::dispatch_error(hi2c);
}

extern "C" void HAL_I2C_AbortCpltCallback(hal_i2c_handle_t *hi2c)
{
    unimux::pal::stm32::Stm32I2c::dispatch_abort(hi2c);
}
#endif
#endif
