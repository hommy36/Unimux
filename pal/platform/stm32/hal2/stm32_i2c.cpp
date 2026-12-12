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
#include "unimux/pal/platform/stm32/hal2/stm32_i2c.hpp"
#include "unimux/pal/platform/stm32/stm32_dcache.hpp"
#include "unimux/pal/platform/stm32/stm32_interrupt.hpp"
#include <algorithm>
#include <array>
#include <limits>

#if USE_HAL_I2C_MODULE
namespace unimux::pal::stm32
{
namespace
{
constexpr std::size_t MAX_INSTANCES = 4U;

alignas(32) std::uint8_t dma_tx[MAX_INSTANCES][STM32I2C::DMA_STAGE_SIZE];
alignas(32) std::uint8_t dma_rx[MAX_INSTANCES][STM32I2C::DMA_STAGE_SIZE];

STM32I2C *registry[MAX_INSTANCES]{};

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

STM32I2C::STM32I2C(hal_i2c_handle_t &bus, Reinitialize reinitialize) noexcept
    : bus_{bus}, reinitialize_{reinitialize}
{
    // 同一个 HAL 句柄只能包装一次:先查重再注册回调。重复注册会把先注册实例的回调覆盖掉
    // (派发按句柄查表,永远只找得到第一个),两个对象还会抢同一个外设。
    // slot_ 保持无效,所有接口明确失败(见 check_request)。
    if (find(&bus_) != nullptr)
    {
        return;
    }
    // HAL 回调只在构造时注册一次。以前每次 submit() 都注册一遍(这里要注册 5 个),
    // 那等于每次传输都在 HAL 层做多次 __HAL_LOCK;submit 允许在中断里调用之后,
    // 这个开销就落到了 ISR 里,必须搬出来。
#if defined(USE_HAL_I2C_REGISTER_CALLBACKS) && (USE_HAL_I2C_REGISTER_CALLBACKS == 1)
    const bool tx_ok = HAL_I2C_MASTER_RegisterTxCpltCallback(
                           &bus_, [](hal_i2c_handle_t *handle) { dispatch_tx_complete(handle); }) ==
                       HAL_OK;
    const bool rx_ok = HAL_I2C_MASTER_RegisterRxCpltCallback(
                           &bus_, [](hal_i2c_handle_t *handle) { dispatch_rx_complete(handle); }) ==
                       HAL_OK;
    const bool mem_rx_ok = HAL_I2C_MASTER_RegisterMemRxCpltCallback(
                               &bus_,
                               [](hal_i2c_handle_t *handle) { dispatch_mem_rx_complete(handle); }) ==
                           HAL_OK;
    const bool error_ok = HAL_I2C_RegisterErrorCallback(
                              &bus_, [](hal_i2c_handle_t *handle) { dispatch_error(handle); }) ==
                          HAL_OK;
    const bool abort_ok = HAL_I2C_RegisterAbortCpltCallback(
                              &bus_, [](hal_i2c_handle_t *handle) { dispatch_abort(handle); }) ==
                          HAL_OK;
    callbacks_ready_ = tx_ok && rx_ok && mem_rx_ok && error_ok && abort_ok;
#endif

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

STM32I2C::~STM32I2C()
{
    {
        const InterruptMask lock;
        if (slot_ < MAX_INSTANCES)
        {
            registry[slot_] = nullptr;
        }
    }
    if (state_ == State::Pending || state_ == State::Aborting)
    {
        (void)HAL_I2C_MASTER_Abort_IT(&bus_, address_ << 1U);
    }
}

STM32I2C *STM32I2C::find(hal_i2c_handle_t *handle) noexcept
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

core::Status STM32I2C::check_request(std::uint8_t address) const noexcept
{
    using core::Source;
    using core::StatusCode;

    // 句柄被别的实例先注册走(或注册表已满)时本对象没有槽位:不能让它再驱动同一个外设,
    // 更不能用无效槽号去索引 DMA 暂存区。
    if (slot_ >= MAX_INSTANCES)
    {
        return {StatusCode::NotInitialized, Source::Pal};
    }
    if (address > 0x7FU || HAL_I2C_GetState(&bus_) == HAL_I2C_STATE_RESET)
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }
    return core::Ok;
}

bool STM32I2C::can_start() const noexcept
{
    return state_ == State::Idle && HAL_I2C_GetState(&bus_) == HAL_I2C_STATE_IDLE;
}

bool STM32I2C::claim(State target) noexcept
{
    const InterruptMask lock;
    if (state_ != State::Idle)
    {
        return false;
    }
    state_ = target;
    return true;
}

void STM32I2C::release_idle() noexcept
{
    const InterruptMask lock;
    // 只释放自己抢下的 Blocking/Pending；被 recover() 接管(Recovering)时不能覆盖。
    if (state_ == State::Blocking || state_ == State::Pending)
    {
        state_ = State::Idle;
    }
}

core::Status STM32I2C::write(std::uint8_t address, const std::uint8_t *data,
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
    // 阻塞传输靠 HAL 内部的 tick 计时;中断里 tick 可能冻结,超时永不退出。
    // 上下文检查从 check_request() 移到这里,好让 submit() 也能在中断里用。
    if (is_blocking_forbidden_context())
    {
        return {StatusCode::InvalidContext, Source::Pal};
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

core::Status STM32I2C::read(std::uint8_t address, std::uint8_t *data,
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
    // 阻塞传输靠 HAL 内部的 tick 计时;中断里 tick 可能冻结,超时永不退出。
    // 上下文检查从 check_request() 移到这里,好让 submit() 也能在中断里用。
    if (is_blocking_forbidden_context())
    {
        return {StatusCode::InvalidContext, Source::Pal};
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

core::Status STM32I2C::write_read(std::uint8_t address, const std::uint8_t *tx,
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
    // 阻塞传输靠 HAL 内部的 tick 计时;中断里 tick 可能冻结,超时永不退出。
    // 上下文检查从 check_request() 移到这里,好让 submit() 也能在中断里用。
    if (is_blocking_forbidden_context())
    {
        return {StatusCode::InvalidContext, Source::Pal};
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

core::Status STM32I2C::recover() noexcept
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
    bool was_pending = false;
    std::uint16_t pending_address = 0U;
    I2CCompletion pending_callback{};
    {
        const InterruptMask lock;
        if (state_ == State::Blocking || state_ == State::Recovering || state_ == State::Aborting)
        {
            return {StatusCode::Busy, Source::Pal};
        }
        was_pending = (state_ == State::Pending);
        if (was_pending)
        {
            pending_address = address_;
            pending_callback = done_callback_;
            done_callback_ = {};
            active_ = {};
        }
        state_ = State::Recovering;
    }
    if (was_pending)
    {
        (void)HAL_I2C_MASTER_Abort_IT(&bus_, pending_address << 1U);
    }
    const bool ok = reinitialize_(bus_);
#if defined(USE_HAL_I2C_REGISTER_CALLBACKS) && (USE_HAL_I2C_REGISTER_CALLBACKS == 1)
    if (ok)
    {
        const bool tx_ok = HAL_I2C_MASTER_RegisterTxCpltCallback(
                               &bus_, [](hal_i2c_handle_t *handle) { dispatch_tx_complete(handle); }) ==
                           HAL_OK;
        const bool rx_ok = HAL_I2C_MASTER_RegisterRxCpltCallback(
                               &bus_, [](hal_i2c_handle_t *handle) { dispatch_rx_complete(handle); }) ==
                           HAL_OK;
        const bool mem_rx_ok = HAL_I2C_MASTER_RegisterMemRxCpltCallback(
                                   &bus_,
                                   [](hal_i2c_handle_t *handle) { dispatch_mem_rx_complete(handle); }) ==
                               HAL_OK;
        const bool error_ok = HAL_I2C_RegisterErrorCallback(
                                  &bus_, [](hal_i2c_handle_t *handle) { dispatch_error(handle); }) ==
                              HAL_OK;
        const bool abort_ok = HAL_I2C_RegisterAbortCpltCallback(
                                  &bus_, [](hal_i2c_handle_t *handle) { dispatch_abort(handle); }) ==
                              HAL_OK;
        callbacks_ready_ = tx_ok && rx_ok && mem_rx_ok && error_ok && abort_ok;
    }
#endif
    {
        const InterruptMask lock;
        if (state_ == State::Recovering)
        {
            state_ = State::Idle;
        }
    }
    if (was_pending && pending_callback.is_valid())
    {
        pending_callback(false, {StatusCode::Cancelled, Source::Pal});
    }
    return ok ? core::Ok : core::Status{StatusCode::PlatformError, Source::Pal};
}

core::Status STM32I2C::submit(const I2CRequest &request, I2CCompletion callback) noexcept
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
    // 回调在构造时注册一次(见构造函数)。没注册成功就不要发:
    // 异步永远等不到完成通知,发出去只会永久占用总线状态。
    if (!callbacks_ready_)
    {
        return {StatusCode::PlatformError, Source::Pal};
    }
    // 允许在中断里提交:这条路径只有寄存器写入与 HAL_I2C_Master_*_DMA
    // (HAL 内部判忙即返回,不自旋),没有 tick 等待。
    // 也允许在完成回调里再提交——finish() 在 fire 用户回调之前已经把 state_ 归 Idle。
    // 从抢占成功到启动 DMA 必须整段关中断:claim() 之后状态已经不是 Idle,abort()
    // 能在这个窗口把状态改成 Aborting 并清掉回调,而这里随后还会启动 DMA,
    // 结果是一条没人收尾的在途传输——总线状态永久停在占用。
    // 掩码因此提到 claim() 之前,一直持有到 DMA 启动与失败清理结束;
    // claim() / release_idle() 内部再取一次掩码是安全嵌套。
    const InterruptMask lock;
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

    if (request.tx_size > 0U)
    {
        std::copy_n(request.tx, request.tx_size, dma_tx[slot_]);
    }
    active_ = request;
    address_ = static_cast<std::uint16_t>(request.address);
    done_callback_ = callback;

    const auto address = static_cast<std::uint32_t>(request.address) << 1U;
    hal_status_t status;
    if (request.tx_size == 0U)
    {
        status = HAL_I2C_MASTER_Receive_DMA(&bus_, address, dma_rx[slot_],
                                            static_cast<std::uint32_t>(request.rx_size));
    }
    else if (request.rx_size == 0U)
    {
        clean_dcache(dma_tx[slot_], request.tx_size);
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
        done_callback_ = nullptr;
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

core::Status STM32I2C::abort() noexcept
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
        if (state_ == State::Aborting)
        {
            state_ = State::Pending;
        }
    }
    return {StatusCode::PlatformError, Source::Pal};
}

bool STM32I2C::is_busy() const noexcept
{
    const InterruptMask lock;
    return state_ != State::Idle;
}

void STM32I2C::finish(core::Status status, bool notify) noexcept
{
    I2CCompletion callback{};
    {
        const InterruptMask lock;
        if (state_ != State::Pending && state_ != State::Aborting)
        {
            return;
        }
        if (notify && status.is_ok() && active_.rx != nullptr && slot_ < MAX_INSTANCES)
        {
            invalidate_dcache(dma_rx[slot_], active_.rx_size);
            std::copy_n(dma_rx[slot_], active_.rx_size, active_.rx);
        }
        if (notify)
        {
            callback = done_callback_;
        }
        done_callback_ = nullptr;
        active_.rx = nullptr;
        state_ = State::Idle;
    }
    if (callback.is_valid())
    {
        // in_isr 现场判定：完成回调通常在 DMA 中断里触发。
        callback(in_interrupt_context(), status);
    }
}

void STM32I2C::dispatch_tx_complete(hal_i2c_handle_t *handle) noexcept
{
    if (auto *instance = find(handle))
    {
        instance->finish(core::Ok, true);
    }
}

void STM32I2C::dispatch_rx_complete(hal_i2c_handle_t *handle) noexcept
{
    if (auto *instance = find(handle))
    {
        instance->finish(core::Ok, true);
    }
}

void STM32I2C::dispatch_mem_rx_complete(hal_i2c_handle_t *handle) noexcept
{
    if (auto *instance = find(handle))
    {
        instance->finish(core::Ok, true);
    }
}

void STM32I2C::dispatch_error(hal_i2c_handle_t *handle) noexcept
{
    if (auto *instance = find(handle))
    {
        instance->finish({core::StatusCode::PlatformError, core::Source::Pal}, true);
    }
}

void STM32I2C::dispatch_abort(hal_i2c_handle_t *handle) noexcept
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
    unimux::pal::stm32::STM32I2C::dispatch_tx_complete(hi2c);
}

extern "C" void HAL_I2C_MASTER_RxCpltCallback(hal_i2c_handle_t *hi2c)
{
    unimux::pal::stm32::STM32I2C::dispatch_rx_complete(hi2c);
}

extern "C" void HAL_I2C_MASTER_MemRxCpltCallback(hal_i2c_handle_t *hi2c)
{
    unimux::pal::stm32::STM32I2C::dispatch_mem_rx_complete(hi2c);
}

extern "C" void HAL_I2C_ErrorCallback(hal_i2c_handle_t *hi2c)
{
    unimux::pal::stm32::STM32I2C::dispatch_error(hi2c);
}

extern "C" void HAL_I2C_AbortCpltCallback(hal_i2c_handle_t *hi2c)
{
    unimux::pal::stm32::STM32I2C::dispatch_abort(hi2c);
}
#endif
#endif
