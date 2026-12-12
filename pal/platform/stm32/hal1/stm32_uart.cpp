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
 * @brief 提供 STM32 HAL1 串口传输的接口。
================================================================================
 */
#include "unimux/pal/platform/stm32/hal1/stm32_uart.hpp"
#include "unimux/pal/platform/stm32/stm32_interrupt.hpp"
#include <cstring>

namespace
{
constexpr std::size_t MAX_INSTANCES = 8U;
constexpr std::size_t CACHE_LINE_SIZE = 32U;
using unimux::pal::stm32::STM32UART;

// DMA 缓冲区:有 D-Cache 的系列由链接脚本放进 .dma_buffer 段,并按缓存行对齐
#if defined(UNIMUX_DMA_BUFFER_SECTION)
alignas(CACHE_LINE_SIZE) std::uint8_t dma_rx[MAX_INSTANCES][STM32UART::DMA_RX_SIZE] UNIMUX_DMA_BUFFER_SECTION;
alignas(CACHE_LINE_SIZE) std::uint8_t dma_tx[MAX_INSTANCES][STM32UART::TX_SLOTS][STM32UART::TX_SLOT_SIZE] UNIMUX_DMA_BUFFER_SECTION;
#else
alignas(CACHE_LINE_SIZE) std::uint8_t dma_rx[MAX_INSTANCES][STM32UART::DMA_RX_SIZE];
alignas(CACHE_LINE_SIZE) std::uint8_t dma_tx[MAX_INSTANCES][STM32UART::TX_SLOTS][STM32UART::TX_SLOT_SIZE];
#endif

/**
 * @brief 使 DMA 接收缓冲区无效。
 * @param buffer DMA 接收缓冲区指针。
 */
void invalidate_dma_rx(std::uint8_t *buffer) noexcept
{
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
    if ((SCB->CCR & SCB_CCR_DC_Msk) != 0U)
    {
        SCB_InvalidateDCache_by_Addr(reinterpret_cast<std::uint32_t *>(buffer),
                                     STM32UART::DMA_RX_SIZE);
    }
#else
    (void)buffer;
#endif
}

/**
 * @brief 清理 DMA 发送缓冲区。
 * @param buffer DMA 发送缓冲区指针。
 * @param size DMA 发送缓冲区大小。
 */
void clean_dma_tx(std::uint8_t *buffer, std::size_t size) noexcept
{
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
    if ((SCB->CCR & SCB_CCR_DC_Msk) != 0U)
    {
        const std::size_t length = (size + CACHE_LINE_SIZE - 1U) & ~(CACHE_LINE_SIZE - 1U);
        SCB_CleanDCache_by_Addr(reinterpret_cast<std::uint32_t *>(buffer),
                                static_cast<std::int32_t>(length));
    }
#else
    (void)buffer;
    (void)size;
#endif
}

// 全局实例数组
unimux::pal::stm32::STM32UART *g_instances[MAX_INSTANCES]{};
}    // namespace

namespace unimux::pal::stm32
{
/**
 * @brief 查找指定句柄的串口实例。
 * @param handle UART 句柄指针。
 * @return STM32UART* 找到的串口实例指针，或 nullptr。
 */
STM32UART *STM32UART::find(UART_HandleTypeDef *handle) noexcept
{
    for (std::size_t i = 0U; i < MAX_INSTANCES; ++i)
    {
        if (g_instances[i] != nullptr && &g_instances[i]->handle_ == handle)
        {
            return g_instances[i];
        }
    }
    return nullptr;
}

/**
 * @brief 构造函数。
 * @param handle UART 句柄。
 * @param mode 串口模式。
 */
STM32UART::STM32UART(UART_HandleTypeDef &handle, UARTMode mode) noexcept
    : handle_{handle}, mode_{mode}, slot_{MAX_INSTANCES}
{
    const InterruptMask mask;
    if (find(&handle_) != nullptr)
    {
        return;
    }
    for (std::size_t i = 0U; i < MAX_INSTANCES; i++)
    {
        if (g_instances[i] == nullptr)
        {
            g_instances[i] = this;
            slot_ = i;
            break;
        }
    }
}

/**
 * @brief 析构函数。
 */
STM32UART::~STM32UART()
{
    // 先在关中断下从注册表摘除,避免停止外设期间中断访问析构中的实例
    {
        const InterruptMask mask;
        if (slot_ < MAX_INSTANCES)
        {
            g_instances[slot_] = nullptr;
        }
    }
    (void)stop_rx();
    // 在途发送不会再有完成回调,必须停掉,否则外设停在 BUSY_TX
    if (handle_.Instance != nullptr)
    {
        (void)HAL_UART_AbortTransmit(&handle_);
    }
    const InterruptMask mask;
    tx_head_ = 0U;
    tx_tail_ = 0U;
    tx_count_ = 0U;
}

/**
 * @brief 启动接收。
 * @note 已经启动时返回 Ok:原实现返回 true,属于幂等成功而不是失败,所以不映射成 Busy。
 * @return core::Status 状态
 */
core::Status STM32UART::start_rx() noexcept
{
    using core::Source;
    using core::StatusCode;

    const InterruptMask mask;
    // 已经启动:幂等成功,原实现返回 true,保持同样的语义。
    if (is_started_)
    {
        return core::Ok;
    }
    // 句柄无效或实例没注册成功。
    // 这里没有 HAL 返回码,detail 留 0。
    if (handle_.Instance == nullptr || slot_ >= MAX_INSTANCES ||
        (handle_.Init.WordLength == UART_WORDLENGTH_9B && handle_.Init.Parity == UART_PARITY_NONE))
    {
        return {StatusCode::PlatformError, Source::Pal, 0U};
    }
    queue_.clear();
    is_started_ = true;
    // rearm_rx() 已经把 HAL 失败折成 PlatformError(HAL 返回码),DMA 不支持时是 Unsupported。
    const core::Status status = rearm_rx();
    if (!status.is_ok())
    {
        is_started_ = false;
        return status;
    }
    return core::Ok;
}

/**
 * @brief 停止接收。
 * @note 未启动时调用是幂等的,返回 Ok。
 * @return core::Status 状态
 */
core::Status STM32UART::stop_rx() noexcept
{
    {
        const InterruptMask mask;
        // 未启动时 stop_rx() 是幂等的
        if (!is_started_)
        {
            return core::Ok;
        }
        is_started_ = false;
    }
    const HAL_StatusTypeDef status = HAL_UART_AbortReceive(&handle_);
    if (status != HAL_OK)
    {
        return {core::StatusCode::PlatformError, core::Source::Pal,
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

/**
 * @brief 重新启动接收。
 * @return core::Status 状态
 */
core::Status STM32UART::rearm_rx() noexcept
{
    using core::Source;
    using core::StatusCode;

    if (mode_ == UARTMode::Interrupt)
    {
        auto status = HAL_UART_Receive_IT(&handle_, &rx_byte_, 1U);
        return status == HAL_OK ? core::Ok : core::Status{StatusCode::PlatformError, Source::Pal, static_cast<std::uint16_t>(status)};
    }
#if defined(HAL_UART_RECEPTION_TOIDLE)
    if (handle_.hdmarx == nullptr)
    {
        return {StatusCode::Unsupported, Source::Pal};
    }
#if defined(DMA_SINC_FIXED)
    // GPDMA (H5/U5): 外设地址固定、内存递增、字节宽度。
    if (handle_.hdmarx->Init.Direction != DMA_PERIPH_TO_MEMORY ||
        handle_.hdmarx->Init.SrcInc != DMA_SINC_FIXED ||
        handle_.hdmarx->Init.DestInc != DMA_DINC_INCREMENTED ||
        handle_.hdmarx->Init.SrcDataWidth != DMA_SRC_DATAWIDTH_BYTE ||
        handle_.hdmarx->Init.DestDataWidth != DMA_DEST_DATAWIDTH_BYTE)
    {
        return {StatusCode::Unsupported, Source::Pal};
    }
#elif defined(DMA_MDATAALIGN_BYTE)
    // 经典 DMA (F4/H7): Normal 模式、字节对齐、内存递增。
    if (handle_.hdmarx->Init.Mode != DMA_NORMAL ||
        handle_.hdmarx->Init.MemDataAlignment != DMA_MDATAALIGN_BYTE ||
        handle_.hdmarx->Init.PeriphDataAlignment != DMA_PDATAALIGN_BYTE ||
        handle_.hdmarx->Init.MemInc != DMA_MINC_ENABLE)
    {
        return {StatusCode::Unsupported, Source::Pal};
    }
#else
    return {StatusCode::Unsupported, Source::Pal};
#endif

    auto *stage = dma_rx[slot_];
    invalidate_dma_rx(stage);
    auto status = HAL_UARTEx_ReceiveToIdle_DMA(&handle_, stage, DMA_RX_SIZE);
    if (status != HAL_OK)
    {
        return {StatusCode::PlatformError, Source::Pal, static_cast<std::uint16_t>(status)};
    }
    __HAL_DMA_DISABLE_IT(handle_.hdmarx, DMA_IT_HT);
    return core::Ok;
#else
    return {StatusCode::Unsupported, Source::Pal};
#endif
}

/**
 * @brief 记录接收重挂结果
 * @param status 重挂状态
 */
void STM32UART::track_rearm(core::Status status) noexcept
{
    if (status.is_ok())
    {
        is_started_ = true;
        return;
    }
    // 重挂失败后接收就停了,计数留给任务侧发现
    is_started_ = false;
    ++rx_restart_fail_count_;
}

bool STM32UART::is_running() const noexcept
{
    const InterruptMask mask;
    return is_started_;
}

std::uint32_t STM32UART::rx_restart_fail_count() const noexcept
{
    const InterruptMask mask;
    return rx_restart_fail_count_;
}

void STM32UART::on_rx() noexcept
{
    core::EventHook hook{};
    bool notify = false;
    {
        // RingBuffer::push() 覆写模式修改 head_ 与 tail_,必须在临界区内执行
        const InterruptMask mask;
        if (is_started_ && mode_ == UARTMode::Interrupt)
        {
            (void)queue_.push(rx_byte_);
            track_rearm(rearm_rx());
            hook = event_hook_;
            notify = true;
        }
    }
    if (notify)
    {
        // 接收缓冲有新字节:钩子只负责「来读了」,字节仍留在缓冲里
        hook.fire(in_interrupt_context());
    }
}

void STM32UART::on_rx_event(std::uint16_t size) noexcept
{
#if defined(HAL_UART_RECEPTION_TOIDLE)
    std::size_t received = 0U;
    core::EventHook hook{};
    {
        const InterruptMask mask;
        if (!is_started_ || mode_ != UARTMode::DMA ||
            HAL_UARTEx_GetRxEventType(&handle_) == HAL_UART_RXEVENT_HT)
        {
            return;
        }
        auto *stage = dma_rx[slot_];
        invalidate_dma_rx(stage);
        received = size < DMA_RX_SIZE ? size : DMA_RX_SIZE;
        for (std::size_t index = 0U; index < received; ++index)
        {
            (void)queue_.push(stage[index]);
        }
        track_rearm(rearm_rx());
        hook = event_hook_;
    }
    if (received > 0U)
    {
        // 接收缓冲有新字节:钩子只负责「来读了」,字节仍留在缓冲里
        hook.fire(in_interrupt_context());
    }
#else
    (void)size;
#endif
}

void STM32UART::on_error() noexcept
{
    core::EventHook hook{};
    {
        const InterruptMask mask;
        if (is_started_ && handle_.RxState == HAL_UART_STATE_READY)
        {
            track_rearm(rearm_rx());
        }
        hook = event_hook_;
    }
    // 出错:通知钩子
    hook.fire(in_interrupt_context());
}

core::Status STM32UART::write(const std::uint8_t *data, std::size_t size) noexcept
{
    using core::Source;
    using core::StatusCode;

    if (data == nullptr || size == 0U || handle_.Instance == nullptr || slot_ >= MAX_INSTANCES ||
        (handle_.Init.WordLength == UART_WORDLENGTH_9B && handle_.Init.Parity == UART_PARITY_NONE))
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }
    if (size > TX_SLOT_SIZE)
    {
        return {StatusCode::OutOfRange, Source::Pal};
    }

    {
        // 查忙、入队、启动必须在同一临界区:HAL 的 __HAL_LOCK 不能在任务与中断之间竞争
        const InterruptMask mask;
        if (tx_count_ >= TX_SLOTS)
        {
            return {StatusCode::Busy, Source::Pal};
        }
        std::memcpy(dma_tx[slot_][tx_tail_], data, size);
        tx_size_[tx_tail_] = static_cast<std::uint16_t>(size);
        tx_tail_ = static_cast<std::uint8_t>((tx_tail_ + 1U) % TX_SLOTS);
        ++tx_count_;
        if (tx_count_ == 1U)
        {
            // 关中断期间 ISR 进不来,启动发送不会和任何上下文抢 HAL 锁
            return start_tx();
        }
    }
    return core::Ok;    // 已有帧在发,排到队尾即可
}

core::Status STM32UART::write_blocking(const std::uint8_t *data, std::size_t size,
                                       core::Duration timeout) noexcept
{
    using core::Source;
    using core::StatusCode;

    if (data == nullptr || size == 0U || handle_.Instance == nullptr || slot_ >= MAX_INSTANCES ||
        (handle_.Init.WordLength == UART_WORDLENGTH_9B && handle_.Init.Parity == UART_PARITY_NONE))
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }
    if (is_blocking_forbidden_context())
    {
        return {StatusCode::InvalidContext, Source::Pal};
    }

    const std::uint32_t timeout_ms = core::to_ms(timeout);
    const std::uint32_t start = HAL_GetTick();
    // 先等在队帧发完,否则和异步队列抢同一个外设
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
        const std::uint16_t chunk = remaining > 0xFFFFU
                                        ? static_cast<std::uint16_t>(0xFFFFU)
                                        : static_cast<std::uint16_t>(remaining);
        if (HAL_UART_Transmit(&handle_, const_cast<std::uint8_t *>(data + offset),
                              chunk, left_ms) != HAL_OK)
        {
            return {StatusCode::PlatformError, Source::Pal};
        }
        offset += chunk;
    }
    return core::Ok;
}

std::size_t STM32UART::tx_pending() const noexcept
{
    const InterruptMask mask;
    std::size_t pending = 0U;
    for (std::uint8_t index = 0U; index < tx_count_; ++index)
    {
        pending += tx_size_[(tx_head_ + index) % TX_SLOTS];
    }
    return pending;
}

core::Status STM32UART::start_tx() noexcept
{
    using core::Source;
    using core::StatusCode;

    std::uint8_t *buffer = dma_tx[slot_][tx_head_];
    const std::size_t size = tx_size_[tx_head_];
    clean_dma_tx(buffer, size);

    const auto length = static_cast<std::uint16_t>(size);
    // 发送也按 mode_ 选通道,DMA 句柄没配时才退回中断
    const bool use_dma = mode_ == UARTMode::DMA && handle_.hdmatx != nullptr;
    const HAL_StatusTypeDef status = use_dma
                                         ? HAL_UART_Transmit_DMA(&handle_, buffer, length)
                                         : HAL_UART_Transmit_IT(&handle_, buffer, length);
    if (status != HAL_OK)
    {
        // 启动失败这一帧不会再有完成中断,直接丢弃,否则队列永远卡在队头;只丢这一帧,调用方必须继续排空剩余帧
        const InterruptMask mask;
        tx_head_ = static_cast<std::uint8_t>((tx_head_ + 1U) % TX_SLOTS);
        --tx_count_;
        ++tx_drop_count_;
        return {StatusCode::PlatformError, Source::Pal, static_cast<std::uint16_t>(status)};
    }
    return core::Ok;
}

std::uint32_t STM32UART::tx_drop_count() const noexcept
{
    const InterruptMask mask;
    return tx_drop_count_;
}

void STM32UART::on_tx() noexcept
{
    core::EventHook hook{};
    {
        const InterruptMask mask;
        if (tx_count_ == 0U)
        {
            return;
        }
        tx_head_ = static_cast<std::uint8_t>((tx_head_ + 1U) % TX_SLOTS);
        --tx_count_;
        // HAL 在调用本回调前已把 gState 置回 READY,这里可以接着启动下一帧。
        // 启动失败时 start_tx() 已丢掉队头帧:继续试剩下的,否则队列非空却没有在途发送,
        // 也不会再有完成中断,队列会永久停摆。TX_SLOTS 是上界,不会在中断里死循环。
        while (tx_count_ != 0U && !start_tx().is_ok())
        {
        }
        hook = event_hook_;
    }
    // 发送完成:通知钩子
    hook.fire(in_interrupt_context());
}

core::Result<std::size_t> STM32UART::read(std::uint8_t *data, std::size_t capacity) noexcept
{
    if (data == nullptr || capacity == 0U)
    {
        return {core::StatusCode::InvalidArgument, core::Source::Pal};
    }

    // 拷贝与推进读位置在同一临界区内完成,避免槽位被覆盖。
    const InterruptMask mask;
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
    const InterruptMask mask;
    return queue_.peek(data, capacity).size;
}

void STM32UART::consume(std::size_t count) noexcept
{
    if (count == 0U)
    {
        return;
    }
    const InterruptMask mask;
    queue_.consume_to(queue_.front_position() + static_cast<std::uint32_t>(count));
}

void STM32UART::dispatch_rx(UART_HandleTypeDef *handle) noexcept
{
    STM32UART *uart = find(handle);
    if (uart != nullptr)
    {
        uart->on_rx();
    }
}

void STM32UART::dispatch_rx_event(UART_HandleTypeDef *handle, std::uint16_t size) noexcept
{
    STM32UART *uart = find(handle);
    if (uart != nullptr)
    {
        uart->on_rx_event(size);
    }
}

void STM32UART::dispatch_tx(UART_HandleTypeDef *handle) noexcept
{
    STM32UART *uart = find(handle);
    if (uart != nullptr)
    {
        uart->on_tx();
    }
}

void STM32UART::dispatch_error(UART_HandleTypeDef *handle) noexcept
{
    STM32UART *uart = find(handle);
    if (uart != nullptr)
    {
        uart->on_error();
    }
}

std::size_t STM32UART::read_available() const noexcept
{
    // 写指针由接收中断推进,读长度也要和它取同一时刻的值
    const InterruptMask mask;
    return queue_.size();
}

/**
 * @brief 绑定事件钩子:接收缓冲有新字节、发送完成或出错时触发。
 * @note 字节仍留在环形缓冲里,用 read() / peek() 取——钩子只负责「来读了」。
 * @note 运行期改绑安全:写侧关中断赋值,中断侧在临界区内取副本、临界区外调用。
 *       改绑后旧钩子可能仍在执行最后一次调用。
 * @param hook 钩子,空钩子表示不通知
 */
void STM32UART::set_event_hook(core::EventHook hook) noexcept
{
    const InterruptMask mask;
    event_hook_ = hook;
}
}    // namespace unimux::pal::stm32

extern "C" void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    unimux::pal::stm32::STM32UART::dispatch_tx(huart);
}

extern "C" void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    unimux::pal::stm32::STM32UART::dispatch_rx(huart);
}

extern "C" void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    unimux::pal::stm32::STM32UART::dispatch_error(huart);
}

#if defined(HAL_UART_RECEPTION_TOIDLE)
extern "C" void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, std::uint16_t size)
{
    unimux::pal::stm32::STM32UART::dispatch_rx_event(huart, size);
}
#endif
