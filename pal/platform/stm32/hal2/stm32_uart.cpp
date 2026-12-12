/**
================================================================================

          ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
          ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
          ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
          ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
          ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
           ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
last update: 2026-12-07
================================================================================
 * @brief 提供 STM32 HAL2 UART 端口的具体实现。
================================================================================
 */
#include "unimux/pal/platform/stm32/hal2/stm32_uart.hpp"
#include "unimux/pal/platform/stm32/stm32_dcache.hpp"
#include "unimux/pal/platform/stm32/stm32_interrupt.hpp"
#include <algorithm>
#include <array>
#include <cstring>

#if USE_HAL_UART_MODULE
namespace unimux::pal::stm32
{
namespace
{
constexpr std::size_t MAX_INSTANCES = 8U;
std::array<STM32UART *, MAX_INSTANCES> instances{};

constexpr std::size_t MAX_HAL_SIZE = 0xFFFFU;
}    // namespace

STM32UART *STM32UART::find(hal_uart_handle_t *uart) noexcept
{
    for (auto *instance : instances)
    {
        if (instance != nullptr && &instance->uart_ == uart)
        {
            return instance;
        }
    }
    return nullptr;
}

STM32UART::STM32UART(hal_uart_handle_t &uart, UARTMode mode) noexcept : uart_{uart}, mode_{mode}
{
    const InterruptMask lock;
    if (find(&uart_) != nullptr)
    {
        return;
    }
    for (std::size_t index = 0U; index < MAX_INSTANCES; ++index)
    {
        if (instances[index] == nullptr)
        {
            instances[index] = this;
            slot_ = static_cast<std::uint8_t>(index);
            break;
        }
    }
}

STM32UART::~STM32UART()
{
    {
        const InterruptMask lock;
        if (slot_ < MAX_INSTANCES)
        {
            instances[slot_] = nullptr;
        }
    }
    (void)stop_rx();
    // 在途发送不会再有完成回调，必须停掉，否则外设停在 TX ACTIVE。
    if (HAL_UART_GetTxState(&uart_) == HAL_UART_TX_STATE_ACTIVE)
    {
        (void)HAL_UART_AbortTransmit(&uart_);
    }

    const InterruptMask lock;
    tx_head_ = 0U;
    tx_tail_ = 0U;
    tx_count_ = 0U;
}

core::Status STM32UART::ensure_callbacks_registered() noexcept
{
#if defined(USE_HAL_UART_REGISTER_CALLBACKS) && (USE_HAL_UART_REGISTER_CALLBACKS == 1)
    if (!callbacks_registered_)
    {
        hal_status_t callback_status = HAL_OK;
        if (HAL_UART_RegisterRxHalfCpltCallback(&uart_, rx_half) != HAL_OK)
        {
            callback_status = HAL_ERROR;
        }
        else if (HAL_UART_RegisterRxCpltCallback(
                     &uart_, [](hal_uart_handle_t *handle, std::uint32_t size,
                                hal_uart_rx_event_types_t event)
                             { rx_complete(handle, size, event); }) != HAL_OK)
        {
            callback_status = HAL_ERROR;
        }
        else if (HAL_UART_RegisterErrorCallback(&uart_, rx_error) != HAL_OK)
        {
            callback_status = HAL_ERROR;
        }
        else if (HAL_UART_RegisterTxCpltCallback(&uart_, tx_event) != HAL_OK)
        {
            callback_status = HAL_ERROR;
        }
        if (callback_status != HAL_OK)
        {
            return {core::StatusCode::PlatformError, core::Source::Pal,
                    static_cast<std::uint16_t>(callback_status)};
        }
        callbacks_registered_ = true;
    }
#endif
    return core::Ok;
}

/**
 * @brief 启动串口接收。
 * @note 已经启动时返回 Ok:原实现这里返回的是 true,属于幂等成功而不是失败,所以不映射成 Busy。
 * @return core::Status 状态
 */
core::Status STM32UART::start_rx() noexcept
{
    using core::Source;
    using core::StatusCode;

    const InterruptMask lock;
    // 当前实例没注册进注册表,启动不了。
    // 这里没有 HAL 返回码,detail 留 0。
    if (find(&uart_) != this)
    {
        return {StatusCode::PlatformError, Source::Pal, 0U};
    }
    // 已经启动:幂等成功,原实现返回 true,保持同样的语义。
    if (is_started_)
    {
        return core::Ok;
    }
    // 外设状态不对(没配好)或者 9 位数据位无校验(硬件不支持),都起不了接收。
    if (HAL_UART_GetState(&uart_) != HAL_UART_STATE_CONFIGURED ||
        (HAL_UART_GetWordLength(&uart_) == HAL_UART_WORD_LENGTH_9_BIT &&
         HAL_UART_GetParity(&uart_) == HAL_UART_PARITY_NONE))
    {
        return {StatusCode::PlatformError, Source::Pal, 0U};
    }

    if (mode_ == UARTMode::DMA)
    {
#if USE_HAL_UART_DMA
#if defined(USE_HAL_DMA_LINKEDLIST) && (USE_HAL_DMA_LINKEDLIST == 1)
        if (uart_.hdma_rx == nullptr ||
            uart_.hdma_rx->xfer_mode != HAL_DMA_XFER_MODE_DIRECT)
        {
            return {StatusCode::PlatformError, Source::Pal, 0U};
        }
#else
        if (uart_.hdma_rx == nullptr)
        {
            return {StatusCode::PlatformError, Source::Pal, 0U};
        }
#endif
#else
        // 工程没开 UART DMA:DMA 模式不支持。
        return {StatusCode::Unsupported, Source::Pal};
#endif
    }

    const core::Status cb_status = ensure_callbacks_registered();
    if (!cb_status.is_ok())
    {
        return cb_status;
    }

    queue_.clear();
    is_started_ = true;
    // rearm_rx() 已经把 HAL 失败折成 PlatformError(HAL 返回码),DMA 不支持时是 Unsupported。
    const core::Status rearm_status = rearm_rx();
    if (!rearm_status.is_ok())
    {
        is_started_ = false;
        return rearm_status;
    }
    return core::Ok;
}

/**
 * @brief 停止串口接收。
 * @note 未启动时调用是幂等的,返回 Ok。
 * @return core::Status 状态
 */
core::Status STM32UART::stop_rx() noexcept
{
    using core::Source;
    using core::StatusCode;

    {
        const InterruptMask lock;
        // 未启动时 stop_rx() 是幂等的
        if (!is_started_)
        {
            return core::Ok;
        }
        is_started_ = false;
    }
    const hal_status_t status = HAL_UART_AbortReceive(&uart_);
    if (status != HAL_OK)
    {
        return {StatusCode::PlatformError, Source::Pal,
                static_cast<std::uint16_t>(status)};
    }
    return core::Ok;
}

/**
 * @brief 启动接收(Ports 契约),内部转调 start_rx()。
 * @return core::Status 状态
 */
core::Status STM32UART::start() noexcept
{
    return start_rx();
}

/**
 * @brief 停止接收(Ports 契约),内部转调 stop_rx()。
 * @return core::Status 状态
 */
core::Status STM32UART::stop() noexcept
{
    return stop_rx();
}

void STM32UART::set_event_hook(core::EventHook hook) noexcept
{
    // 运行期改绑安全：写侧关中断赋值，中断侧在临界区内取副本、临界区外调用。
    const InterruptMask mask;
    event_hook_ = hook;
}

core::Status STM32UART::rearm_rx() noexcept
{
    using core::Source;
    using core::StatusCode;

    if (mode_ == UARTMode::Interrupt)
    {
        const hal_status_t status = HAL_UART_Receive_IT(&uart_, &byte_, 1U);
        return status == HAL_OK
                   ? core::Ok
                   : core::Status{StatusCode::PlatformError, Source::Pal,
                                  static_cast<std::uint16_t>(status)};
    }

#if USE_HAL_UART_DMA
    const hal_status_t status = HAL_UART_ReceiveToIdle_DMA(
        &uart_, dma_rx_.data(), static_cast<std::uint32_t>(dma_rx_.size()));
    return status == HAL_OK
               ? core::Ok
               : core::Status{StatusCode::PlatformError, Source::Pal,
                              static_cast<std::uint16_t>(status)};
#else
    return {StatusCode::Unsupported, Source::Pal};
#endif
}

void STM32UART::track_rearm(core::Status status) noexcept
{
    if (status.is_ok())
    {
        is_started_ = true;
        return;
    }
    // 重挂失败后接收就停了，计数留给任务侧发现。
    is_started_ = false;
    rx_restart_fail_count_ = rx_restart_fail_count_ + 1U;
}

void STM32UART::rx_complete(hal_uart_handle_t *uart, std::uint32_t size,
                            hal_uart_rx_event_types_t event) noexcept
{
    auto *self = find(uart);
    if (self == nullptr)
    {
        return;
    }

    // 临界区只保护队列、状态与重挂;用户钩子在临界区外触发,
    // 钩子耗时不再计入中断屏蔽时间。
    core::EventHook hook{};
    bool has_data = false;
    {
        const InterruptMask lock;
        if (!self->is_started_)
        {
            return;
        }

        if (self->mode_ == UARTMode::Interrupt)
        {
            (void)self->queue_.push(self->byte_);
            has_data = true;
        }
        else
        {
#if USE_HAL_UART_DMA
            // direct DMA：TC/IDLE 回调给出本次收到的字节数，拷走后重新挂载。
            (void)event;
            const std::size_t received = size < DMA_RX_SIZE ? size : DMA_RX_SIZE;
            invalidate_dcache(self->dma_rx_.data(), received);
            for (std::size_t index = 0U; index < received; ++index)
            {
                (void)self->queue_.push(self->dma_rx_[index]);
            }
            has_data = received > 0U;
#else
            (void)size;
            (void)event;
#endif
        }

        self->track_rearm(self->rearm_rx());
        hook = self->event_hook_;
    }

    if (has_data)
    {
        // 接收缓冲有新字节：钩子只负责「来读了」，字节仍留在环形缓冲里。
        hook.fire(in_interrupt_context());
    }
}

void STM32UART::rx_half(hal_uart_handle_t *uart) noexcept
{
    // direct 模式只在 TC/IDLE 收尾，半传输不处理。
    (void)uart;
}

void STM32UART::rx_error(hal_uart_handle_t *uart) noexcept
{
    auto *self = find(uart);
    if (self == nullptr)
    {
        return;
    }

    core::EventHook hook{};
    {
        const InterruptMask lock;
        // 先把接收补挂回去再通知:告诉上层「缓冲已就绪且接收已恢复」比反过来稳。
        if (self->is_started_ && HAL_UART_GetRxState(uart) == HAL_UART_RX_STATE_IDLE)
        {
            self->track_rearm(self->rearm_rx());
        }
        hook = self->event_hook_;
    }
    // 出错也走钩子：接收可能已丢字节，交给上层决定要不要重读。
    hook.fire(in_interrupt_context());
}
void STM32UART::tx_event(hal_uart_handle_t *uart) noexcept
{
    core::EventHook hook{};
    {
        const InterruptMask lock;
        auto *self = find(uart);
        if (self == nullptr || self->tx_count_ == 0U)
        {
            return;
        }
        self->tx_head_ = static_cast<std::uint8_t>((self->tx_head_ + 1U) % TX_SLOTS);
        --self->tx_count_;
        // 启动下一帧要和任务侧的 write() 串行,所以留在临界区里。
        // 启动失败时 start_tx() 已丢掉队头帧:继续试剩下的,否则队列非空却没有在途发送,
        // 也不会再有完成中断,队列会永久停摆。TX_SLOTS 是上界,不会在中断里死循环。
        while (self->tx_count_ != 0U && !self->start_tx().is_ok())
        {
        }
        hook = self->event_hook_;
    }
    // 一段发送完成：钩子只负责通知，字节流本身已经由硬件搬走。
    hook.fire(in_interrupt_context());
}

core::Status STM32UART::start_tx() noexcept
{
    using core::Source;
    using core::StatusCode;

    auto &buffer = tx_stage_[tx_head_];
    const std::size_t size = tx_size_[tx_head_];

    bool use_dma = false;
#if USE_HAL_UART_DMA
    use_dma = mode_ == UARTMode::DMA && uart_.hdma_tx != nullptr;
#endif

    hal_status_t status;
#if USE_HAL_UART_DMA
    if (use_dma)
    {
        clean_dcache(buffer.data(), size);
        status = HAL_UART_Transmit_DMA(&uart_, buffer.data(),
                                       static_cast<std::uint32_t>(size));
    }
    else
#endif
    {
        status = HAL_UART_Transmit_IT(&uart_, buffer.data(),
                                      static_cast<std::uint32_t>(size));
    }

    if (status != HAL_OK)
    {
        // 启动失败这一帧不会再有完成中断，直接丢弃，否则队列永远卡在队头;只丢这一帧,调用方必须继续排空剩余帧。
        tx_head_ = static_cast<std::uint8_t>((tx_head_ + 1U) % TX_SLOTS);
        --tx_count_;
        tx_drop_count_ = tx_drop_count_ + 1U;
        return {StatusCode::PlatformError, Source::Pal, static_cast<std::uint16_t>(status)};
    }
    return core::Ok;
}

core::Status STM32UART::write(const std::uint8_t *data, std::size_t size) noexcept
{
    using core::Source;
    using core::StatusCode;

    if (data == nullptr || size == 0U ||
        (HAL_UART_GetWordLength(&uart_) == HAL_UART_WORD_LENGTH_9_BIT &&
         HAL_UART_GetParity(&uart_) == HAL_UART_PARITY_NONE))
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }
    if (size > TX_SLOT_SIZE)
    {
        return {StatusCode::OutOfRange, Source::Pal};
    }

    const InterruptMask lock;
    // 只发不收(未调 start_rx)时也必须确保 TxCpltCallback 已注册,否则发满 TX_SLOTS 后永久卡死
    const core::Status cb_status = ensure_callbacks_registered();
    if (!cb_status.is_ok())
    {
        return cb_status;
    }
    if (tx_count_ >= TX_SLOTS)
    {
        return {StatusCode::Busy, Source::Pal};
    }
    std::memcpy(tx_stage_[tx_tail_].data(), data, size);
    tx_size_[tx_tail_] = static_cast<std::uint16_t>(size);
    tx_tail_ = static_cast<std::uint8_t>((tx_tail_ + 1U) % TX_SLOTS);
    ++tx_count_;
    if (tx_count_ == 1U)
    {
        return start_tx();
    }
    return core::Ok;
}

core::Status STM32UART::write_blocking(const std::uint8_t *data, std::size_t size,
                                       core::Duration timeout) noexcept
{
    using core::Source;
    using core::StatusCode;

    if (data == nullptr || size == 0U ||
        (HAL_UART_GetWordLength(&uart_) == HAL_UART_WORD_LENGTH_9_BIT &&
         HAL_UART_GetParity(&uart_) == HAL_UART_PARITY_NONE))
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }
    if (is_blocking_forbidden_context())
    {
        return {StatusCode::InvalidContext, Source::Pal};
    }

    const std::uint32_t timeout_ms = core::to_ms(timeout);
    const std::uint32_t start = HAL_GetTick();
    // 先等在队帧发完，否则和异步队列抢同一个外设。
    while (tx_pending() != 0U)
    {
        if ((HAL_GetTick() - start) >= timeout_ms)
        {
            return {StatusCode::Timeout, Source::Pal};
        }
    }

    std::size_t offset = 0U;
    while (offset < size)
    {
        const std::uint32_t elapsed = HAL_GetTick() - start;
        if (timeout_ms > 0U && elapsed >= timeout_ms)
        {
            return {StatusCode::Timeout, Source::Pal};
        }
        const std::uint32_t left_ms = timeout_ms > elapsed ? (timeout_ms - elapsed) : 0U;
        const std::size_t remaining = size - offset;
        const auto chunk = static_cast<std::uint32_t>(
            remaining > MAX_HAL_SIZE ? MAX_HAL_SIZE : remaining);
        if (HAL_UART_Transmit(&uart_, data + offset, chunk, left_ms) != HAL_OK)
        {
            return {StatusCode::PlatformError, Source::Pal};
        }
        offset += chunk;
    }
    return core::Ok;
}

std::size_t STM32UART::tx_pending() const noexcept
{
    const InterruptMask lock;
    std::size_t pending = 0U;
    for (std::uint8_t index = 0U; index < tx_count_; ++index)
    {
        pending += tx_size_[(tx_head_ + index) % TX_SLOTS];
    }
    return pending;
}

std::uint32_t STM32UART::tx_drop_count() const noexcept
{
    const InterruptMask lock;
    return tx_drop_count_;
}

bool STM32UART::is_running() const noexcept
{
    const InterruptMask lock;
    return is_started_;
}

std::uint32_t STM32UART::rx_restart_fail_count() const noexcept
{
    const InterruptMask lock;
    return rx_restart_fail_count_;
}

core::Result<std::size_t> STM32UART::read(std::uint8_t *data, std::size_t capacity) noexcept
{
    if (data == nullptr || capacity == 0U)
    {
        return {core::StatusCode::InvalidArgument, core::Source::Pal};
    }
    const InterruptMask lock;
    const core::RingView view = queue_.peek(data, capacity);
    queue_.consume_to(view.begin + static_cast<std::uint32_t>(view.size));
    if (view.size == 0U)
    {
        return {core::StatusCode::NotReady, core::Source::Pal};
    }
    return view.size;
}

core::Result<std::size_t> STM32UART::peek(std::uint8_t *data, std::size_t capacity) const noexcept
{
    using core::Source;
    using core::StatusCode;

    if (data == nullptr || capacity == 0U)
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }
    const InterruptMask lock;
    return queue_.peek(data, capacity).size;
}

void STM32UART::consume(std::size_t count) noexcept
{
    if (count == 0U)
    {
        return;
    }
    const InterruptMask lock;
    queue_.consume_to(queue_.front_position() + static_cast<std::uint32_t>(count));
}

std::size_t STM32UART::read_available() const noexcept
{
    const InterruptMask lock;
    return queue_.size();
}
}    // namespace unimux::pal::stm32

#if !defined(USE_HAL_UART_REGISTER_CALLBACKS) || (USE_HAL_UART_REGISTER_CALLBACKS == 0)
extern "C" void HAL_UART_TxCpltCallback(hal_uart_handle_t *uart)
{
    unimux::pal::stm32::STM32UART::tx_event(uart);
}

extern "C" void HAL_UART_RxCpltCallback(hal_uart_handle_t *uart, std::uint32_t size,
                                        hal_uart_rx_event_types_t event)
{
    unimux::pal::stm32::STM32UART::rx_complete(uart, size, event);
}

extern "C" void HAL_UART_RxHalfCpltCallback(hal_uart_handle_t *uart)
{
    unimux::pal::stm32::STM32UART::rx_half(uart);
}

extern "C" void HAL_UART_ErrorCallback(hal_uart_handle_t *uart)
{
    unimux::pal::stm32::STM32UART::rx_error(uart);
}
#endif
#endif
