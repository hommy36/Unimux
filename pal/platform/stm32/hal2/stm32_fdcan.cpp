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
 * @brief 提供 STM32 HAL2 FDCAN 端口的具体实现。
================================================================================
 */
#include "unimux/pal/platform/stm32/hal2/stm32_fdcan.hpp"
#include "unimux/pal/platform/stm32/stm32_interrupt.hpp"
#include <algorithm>
#include <array>
#include <optional>

#if USE_HAL_FDCAN_MODULE
namespace unimux::pal::stm32
{
namespace
{
constexpr std::size_t MAX_INSTANCES = 2U;
STM32FDCAN *registry[MAX_INSTANCES]{};

// FD 的 DLC 编码，0~8 与字节数一致，9~15 分别对应 12/16/20/24/32/48/64。
constexpr std::uint8_t FD_DLC_BYTES[16] = {0U, 1U, 2U, 3U, 4U, 5U, 6U, 7U,
                                           8U, 12U, 16U, 20U, 24U, 32U, 48U, 64U};

std::optional<hal_fdcan_data_length_code_t> size_to_dlc(std::size_t size) noexcept
{
    switch (size)
    {
        case 0U:
        case 1U:
        case 2U:
        case 3U:
        case 4U:
        case 5U:
        case 6U:
        case 7U:
        case 8U:
            return static_cast<hal_fdcan_data_length_code_t>(size);
        case 12U:
            return HAL_FDCAN_DATA_LEN_FDCAN_12_BYTE;
        case 16U:
            return HAL_FDCAN_DATA_LEN_FDCAN_16_BYTE;
        case 20U:
            return HAL_FDCAN_DATA_LEN_FDCAN_20_BYTE;
        case 24U:
            return HAL_FDCAN_DATA_LEN_FDCAN_24_BYTE;
        case 32U:
            return HAL_FDCAN_DATA_LEN_FDCAN_32_BYTE;
        case 48U:
            return HAL_FDCAN_DATA_LEN_FDCAN_48_BYTE;
        case 64U:
            return HAL_FDCAN_DATA_LEN_FDCAN_64_BYTE;
        default:
            return std::nullopt;
    }
}

core::Status transmit(hal_fdcan_handle_t &can, const hal_fdcan_tx_header_t &header,
                      const std::uint8_t *data, core::Duration timeout) noexcept
{
    using core::Source;
    using core::StatusCode;

    if (timeout > core::Duration::zero() && is_blocking_forbidden_context())
    {
        return {StatusCode::InvalidContext, Source::Pal};
    }

    const std::uint32_t timeout_ms = core::to_ms(timeout);
    const std::uint32_t start = HAL_GetTick();
    for (;;)
    {
        {
            const InterruptMask lock;
            if (HAL_FDCAN_GetTxFifoFreeLevel(&can) != HAL_FDCAN_TX_FIFO_FREE_LEVEL_0)
            {
                const hal_status_t status = HAL_FDCAN_ReqTransmitMsgFromFIFOQ(&can, &header, data);
                return status == HAL_OK
                           ? core::Ok
                           : core::Status{StatusCode::PlatformError, Source::Pal,
                                          static_cast<std::uint16_t>(status)};
            }
        }
        if (HAL_GetTick() - start >= timeout_ms)
        {
            return {timeout_ms == 0U ? StatusCode::Busy : StatusCode::Timeout, Source::Pal};
        }
    }
}
}    // namespace

STM32FDCAN::STM32FDCAN(hal_fdcan_handle_t &can) noexcept : can_{can}
{
    const InterruptMask lock;
    if (find(&can_) != nullptr)
    {
        return;
    }
    for (std::size_t index = 0U; index < MAX_INSTANCES; ++index)
    {
        if (registry[index] == nullptr)
        {
            registry[index] = this;
            slot_ = static_cast<std::uint8_t>(index);
            return;
        }
    }
}

STM32FDCAN::~STM32FDCAN() noexcept
{
    // 析构时走 stop():中断位和 start() 用的是同一组,不会漏关。
    (void)stop();

    const InterruptMask lock;
    if (slot_ < MAX_INSTANCES)
    {
        registry[slot_] = nullptr;
    }
}

STM32FDCAN *STM32FDCAN::find(hal_fdcan_handle_t *handle) noexcept
{
    for (auto *instance : registry)
    {
        if (instance != nullptr && &instance->can_ == handle)
        {
            return instance;
        }
    }
    return nullptr;
}

/**
 * @brief 启动 CAN 端口:拉起外设并使能接收中断
 * @note 已经启动时返回 Ok:原实现这里返回的是 true,属于幂等成功而不是失败,所以不映射成 Busy。
 * @return core::Status 状态
 */
core::Status STM32FDCAN::start() noexcept
{
    using core::Source;
    using core::StatusCode;

    // 已经启动:幂等成功,原实现返回 true,保持同样的语义。
    if (started_)
    {
        return core::Ok;
    }
    // 当前实例没注册进注册表,启动不了。
    // 这里没有 HAL 返回码,detail 留 0。
    if (find(&can_) != this)
    {
        return {StatusCode::PlatformError, Source::Pal, 0U};
    }
    const hal_status_t start_status = HAL_FDCAN_Start(&can_);
    if (start_status != HAL_OK)
    {
        return {StatusCode::PlatformError, Source::Pal,
                static_cast<std::uint16_t>(start_status)};
    }

#if defined(USE_HAL_FDCAN_REGISTER_CALLBACKS) && (USE_HAL_FDCAN_REGISTER_CALLBACKS == 1)
    hal_status_t callback_status = HAL_OK;
    if (HAL_FDCAN_RegisterRxFifo0Callback(
            &can_, [](hal_fdcan_handle_t *handle, std::uint32_t)
                   { dispatch_rx0(handle); }) != HAL_OK)
    {
        callback_status = HAL_ERROR;
    }
    else if (HAL_FDCAN_RegisterRxFifo1Callback(
                 &can_, [](hal_fdcan_handle_t *handle, std::uint32_t)
                        { dispatch_rx1(handle); }) != HAL_OK)
    {
        callback_status = HAL_ERROR;
    }
    else if (HAL_FDCAN_RegisterErrorCallback(&can_, [](hal_fdcan_handle_t *handle)
                                             { dispatch_error(handle); }) != HAL_OK)
    {
        callback_status = HAL_ERROR;
    }
    if (callback_status != HAL_OK)
    {
        (void)HAL_FDCAN_Stop(&can_);
        return {StatusCode::PlatformError, Source::Pal,
                static_cast<std::uint16_t>(callback_status)};
    }
#endif

    const hal_status_t interrupt_status =
        HAL_FDCAN_EnableInterrupts(&can_, HAL_FDCAN_IT_RX_FIFO_0_NEW_MSG |
                                               HAL_FDCAN_IT_RX_FIFO_1_NEW_MSG |
                                               HAL_FDCAN_IT_BUS_OFF |
                                               HAL_FDCAN_IT_ERROR_PASSIVE);
    if (interrupt_status != HAL_OK)
    {
        (void)HAL_FDCAN_Stop(&can_);
        return {StatusCode::PlatformError, Source::Pal,
                static_cast<std::uint16_t>(interrupt_status)};
    }
    started_ = true;
    return core::Ok;
}

/**
 * @brief 停止接收:关闭 FIFO 中断通知
 * @note 关闭与 start() 里使能完全一致的那组中断,并把外设停回可再次 start() 的状态。
 * @note stop() 之后收发都不可用:发送返回 NotInitialized,需要重新 start() 才能继续。
 * @note 未启动时调用是幂等的,返回 Ok。
 * @return core::Status 状态
 */
core::Status STM32FDCAN::stop() noexcept
{
    using core::Source;
    using core::StatusCode;

    // 未启动时 stop() 是幂等的
    if (!started_)
    {
        return core::Ok;
    }
    // 关闭与 start() 里使能的同一组中断
    const hal_status_t interrupt_status =
        HAL_FDCAN_DisableInterrupts(&can_, HAL_FDCAN_IT_RX_FIFO_0_NEW_MSG |
                                                HAL_FDCAN_IT_RX_FIFO_1_NEW_MSG |
                                                HAL_FDCAN_IT_BUS_OFF |
                                                HAL_FDCAN_IT_ERROR_PASSIVE);
    if (interrupt_status != HAL_OK)
    {
        return {StatusCode::PlatformError, Source::Pal,
                static_cast<std::uint16_t>(interrupt_status)};
    }
    // 停外设:HAL_FDCAN_Start 要求句柄是 IDLE 状态,停过之后 start() 才拉得起来
    const hal_status_t stop_status = HAL_FDCAN_Stop(&can_);
    if (stop_status != HAL_OK)
    {
        return {StatusCode::PlatformError, Source::Pal,
                static_cast<std::uint16_t>(stop_status)};
    }
    started_ = false;
    return core::Ok;
}

void STM32FDCAN::set_rx_callback(RXCallback callback) noexcept
{
    // 运行期改绑安全：写侧关中断赋值，中断侧在临界区内取副本、临界区外调用。
    const InterruptMask mask;
    rx_callback_ = callback;
}

void STM32FDCAN::set_fd_rx_callback(FDRXCallback callback) noexcept
{
    const InterruptMask mask;
    fd_rx_callback_ = callback;
}

void STM32FDCAN::set_event_hook(core::EventHook hook) noexcept
{
    const InterruptMask mask;
    event_hook_ = hook;
}

core::Status STM32FDCAN::send(const CANFrame &frame, core::Duration timeout) noexcept
{
    using core::Source;
    using core::StatusCode;

    if (!frame.id.is_valid() || frame.size > sizeof(frame.data) ||
        timeout < core::Duration::zero())
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }
    if (!started_)
    {
        return {StatusCode::NotInitialized, Source::Pal};
    }

    hal_fdcan_tx_header_t header{};
    header.b.identifier = frame.id.value;
    header.b.identifier_type =
        frame.id.is_extended ? HAL_FDCAN_ID_EXTENDED : HAL_FDCAN_ID_STANDARD;
    header.b.data_length = static_cast<hal_fdcan_data_length_code_t>(frame.size);
    header.b.frame_type = HAL_FDCAN_FRAME_DATA;
    header.b.error_state_indicator = HAL_FDCAN_ERROR_STATE_IND_ACTIVE;
    header.b.bit_rate_switch = HAL_FDCAN_BIT_RATE_SWITCH_OFF;
    header.b.frame_format = HAL_FDCAN_HEADER_FRAME_FORMAT_CAN;
    header.b.event_fifo_control = HAL_FDCAN_TX_EVENTS_FIFO_DISCARD;
    header.b.message_marker = 0U;

    return transmit(can_, header, frame.data, timeout);
}

core::Status STM32FDCAN::send(const CANFDFrame &frame, core::Duration timeout) noexcept
{
    using core::Source;
    using core::StatusCode;

    if (!frame.id.is_valid() || frame.size > CANFDFrame::MAX_DATA ||
        timeout < core::Duration::zero())
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }
    const auto data_length = size_to_dlc(frame.size);
    if (!data_length.has_value())
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }
    if (!started_)
    {
        return {StatusCode::NotInitialized, Source::Pal};
    }
    if (HAL_FDCAN_GetFrameFormat(&can_) == HAL_FDCAN_FRAME_FORMAT_CLASSIC_CAN)
    {
        return {StatusCode::Unsupported, Source::Pal};
    }

    hal_fdcan_tx_header_t header{};
    header.b.identifier = frame.id.value;
    header.b.identifier_type =
        frame.id.is_extended ? HAL_FDCAN_ID_EXTENDED : HAL_FDCAN_ID_STANDARD;
    header.b.data_length = *data_length;
    header.b.frame_type = HAL_FDCAN_FRAME_DATA;
    header.b.error_state_indicator = HAL_FDCAN_ERROR_STATE_IND_ACTIVE;
    header.b.bit_rate_switch =
        frame.brs ? HAL_FDCAN_BIT_RATE_SWITCH_ON : HAL_FDCAN_BIT_RATE_SWITCH_OFF;
    header.b.frame_format = HAL_FDCAN_HEADER_FRAME_FORMAT_FD_CAN;
    header.b.event_fifo_control = HAL_FDCAN_TX_EVENTS_FIFO_DISCARD;
    header.b.message_marker = 0U;

    return transmit(can_, header, frame.data, timeout);
}

core::Result<CANFrame> STM32FDCAN::receive() noexcept
{
    const InterruptMask lock;
    CANFrame frame{};
    if (queue_.pop(frame))
    {
        return frame;
    }
    if (!started_)
    {
        return {core::StatusCode::NotInitialized, core::Source::Pal};
    }
    // 中断未使能或尚未被服务时，主动把硬件 FIFO 搬进软件队列；
    // 轮询路径不通知回调（notify = false），避免与 RX 回调重复消费同一帧。
    drain_fifo(HAL_FDCAN_RX_FIFO_0, false);
    drain_fifo(HAL_FDCAN_RX_FIFO_1, false);
    if (!queue_.pop(frame))
    {
        return {core::StatusCode::NotReady, core::Source::Pal};
    }
    return frame;
}

core::Result<CANFDFrame> STM32FDCAN::receive_fd() noexcept
{
    const InterruptMask lock;
    CANFDFrame frame{};
    if (fd_queue_.pop(frame))
    {
        return frame;
    }
    if (!started_)
    {
        return {core::StatusCode::NotInitialized, core::Source::Pal};
    }
    drain_fifo(HAL_FDCAN_RX_FIFO_0, false);
    drain_fifo(HAL_FDCAN_RX_FIFO_1, false);
    if (!fd_queue_.pop(frame))
    {
        return {core::StatusCode::NotReady, core::Source::Pal};
    }
    return frame;
}

bool STM32FDCAN::is_bus_ok() const noexcept
{
    if (!started_)
    {
        return false;
    }
    hal_fdcan_protocol_status_t status{};
    return HAL_FDCAN_GetProtocolStatus(&can_, &status) == HAL_OK &&
           status.bus_off == HAL_FDCAN_BUS_OFF_FLAG_RESET &&
           status.error_status == HAL_FDCAN_ERROR_ACTIVE;
}

std::uint32_t STM32FDCAN::dropped() const noexcept
{
    return dropped_;
}

std::uint32_t STM32FDCAN::error_events() const noexcept
{
    return error_events_;
}

void STM32FDCAN::dispatch_rx0(hal_fdcan_handle_t *handle) noexcept
{
    if (auto *instance = find(handle))
    {
        // 临界区下沉到 drain_fifo 内部逐帧进出:整段排空外面套一层会把用户回调
        // 的耗时也算进中断屏蔽时间,全系统的中断延迟就被最慢的回调绑住。
        instance->drain_fifo(HAL_FDCAN_RX_FIFO_0, true);
    }
}

void STM32FDCAN::dispatch_rx1(hal_fdcan_handle_t *handle) noexcept
{
    if (auto *instance = find(handle))
    {
        instance->drain_fifo(HAL_FDCAN_RX_FIFO_1, true);
    }
}

void STM32FDCAN::dispatch_error(hal_fdcan_handle_t *handle) noexcept
{
    if (auto *instance = find(handle))
    {
        // Bus-Off 状态下发起恢复,避免总线上电干扰或短路恢复后永久卡死离线
        hal_fdcan_protocol_status_t protocol{};
        if (HAL_FDCAN_GetProtocolStatus(handle, &protocol) == HAL_OK &&
            protocol.bus_off == HAL_FDCAN_BUS_OFF_FLAG_SET)
        {
            (void)HAL_FDCAN_Recover(handle);
        }
        instance->error_events_ = instance->error_events_ + 1U;
        // 钩子副本在临界区内取,调用在临界区外,避免与 set_event_hook 并发产生撕裂读
        core::EventHook hook{};
        {
            const InterruptMask lock;
            hook = instance->event_hook_;
        }
        // 错误、bus-off 这类不带数据的事件走钩子。
        hook.fire(in_interrupt_context());
    }
}

void STM32FDCAN::push(const CANFrame &frame) noexcept
{
    const InterruptMask lock;
    if (!queue_.push(frame))
    {
        dropped_ = dropped_ + 1U;
    }
}

void STM32FDCAN::push(const CANFDFrame &frame) noexcept
{
    const InterruptMask lock;
    if (!fd_queue_.push(frame))
    {
        dropped_ = dropped_ + 1U;
    }
}

void STM32FDCAN::drain_fifo(hal_fdcan_rx_location_t fifo, bool notify) noexcept
{
    std::uint32_t pending{};
    HAL_FDCAN_GetRxFifoFillLevel(&can_, fifo, &pending);
    while (pending-- > 0U)
    {
        hal_fdcan_rx_header_t header{};
        std::array<std::uint8_t, 64> payload{};
        if (HAL_FDCAN_GetReceivedMessage(&can_, fifo, &header, payload.data()) != HAL_OK)
        {
            return;
        }
        if (header.b.frame_type != HAL_FDCAN_FRAME_DATA)
        {
            continue;
        }

        const std::uint32_t dlc = static_cast<std::uint32_t>(header.b.data_length);
        if (header.b.frame_format == HAL_FDCAN_HEADER_FRAME_FORMAT_CAN)
        {
            if (dlc > 8U)
            {
                continue;
            }
            CANFrame frame{};
            frame.id = {header.b.identifier,
                        header.b.identifier_type == HAL_FDCAN_ID_EXTENDED};
            frame.size = static_cast<std::uint8_t>(dlc);
            std::copy_n(payload.begin(), frame.size, frame.data);
            // 入队与取回调副本都在临界区内完成,回调本身在临界区外执行:
            // 用户回调的耗时不计入中断屏蔽时间。
            RXCallback callback{};
            {
                const InterruptMask lock;
                push(frame);
                callback = rx_callback_;
            }
            if (notify)
            {
                callback(in_interrupt_context(), frame);
            }
            continue;
        }

        if (dlc > 15U)
        {
            continue;
        }
        CANFDFrame frame{};
        frame.id = {header.b.identifier, header.b.identifier_type == HAL_FDCAN_ID_EXTENDED};
        frame.size = FD_DLC_BYTES[dlc];
        frame.brs = header.b.bit_rate_switch == HAL_FDCAN_BIT_RATE_SWITCH_ON;
        std::copy_n(payload.begin(), frame.size, frame.data);
        FDRXCallback callback{};
        {
            const InterruptMask lock;
            push(frame);
            callback = fd_rx_callback_;
        }
        if (notify)
        {
            callback(in_interrupt_context(), frame);
        }
    }
}
}    // namespace unimux::pal::stm32

#if !defined(USE_HAL_FDCAN_REGISTER_CALLBACKS) || (USE_HAL_FDCAN_REGISTER_CALLBACKS == 0)
extern "C" void HAL_FDCAN_RxFifo0Callback(hal_fdcan_handle_t *hfdcan, std::uint32_t)
{
    unimux::pal::stm32::STM32FDCAN::dispatch_rx0(hfdcan);
}

extern "C" void HAL_FDCAN_RxFifo1Callback(hal_fdcan_handle_t *hfdcan, std::uint32_t)
{
    unimux::pal::stm32::STM32FDCAN::dispatch_rx1(hfdcan);
}

extern "C" void HAL_FDCAN_ErrorCallback(hal_fdcan_handle_t *hfdcan)
{
    unimux::pal::stm32::STM32FDCAN::dispatch_error(hfdcan);
}
#endif
#endif
