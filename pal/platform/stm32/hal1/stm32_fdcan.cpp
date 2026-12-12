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
 * @brief 提供 STM32 HAL1 FDCAN 的具体实现。
================================================================================
 */
#include "unimux/pal/platform/stm32/hal1/stm32_fdcan.hpp"
#include "unimux/pal/platform/stm32/stm32_interrupt.hpp"
#include <algorithm>
#include <optional>

#if defined(FDCAN1) || defined(FDCAN2) || defined(FDCAN3)

namespace
{
using unimux::pal::stm32::InterruptMask;

// 根据被定义的 FDCAN 定义具体允许实例数量
#if defined(FDCAN3)
constexpr std::size_t MAX_INSTANCES = 3U;
#elif defined(FDCAN2)
constexpr std::size_t MAX_INSTANCES = 2U;
#else
constexpr std::size_t MAX_INSTANCES = 1U;
#endif

unimux::pal::stm32::STM32FDCAN *g_instances[MAX_INSTANCES]{};    // 实例注册表
FDCAN_HandleTypeDef *g_handles[MAX_INSTANCES]{};                 // 句柄注册表

/**
 * @brief 根据句柄查找实例
 * @param handle 要查找的句柄
 * @return unimux::pal::stm32::STM32FDCAN* 实例指针
 * @return nullptr 未找到
 */
unimux::pal::stm32::STM32FDCAN *find_instance(FDCAN_HandleTypeDef *handle) noexcept
{
    for (std::size_t i = 0U; i < MAX_INSTANCES; ++i)
    {
        if (g_handles[i] == handle)
        {
            return g_instances[i];
        }
    }
    return nullptr;
}

// FD 的 DLC 编码，0~8 与字节数一致，9~15 分别对应 12/16/20/24/32/48/64
constexpr std::uint8_t FD_DLC_BYTES[16] = {0U, 1U, 2U, 3U, 4U, 5U, 6U, 7U,
                                           8U, 12U, 16U, 20U, 24U, 32U, 48U, 64U};

/**
 * @brief 把字节数换算成 HAL 的 DataLength
 * @param size 字节数，必须是 CAN FD 规范长度(0~8、12、16、20、24、32、48、64)
 * @return std::optional<std::uint32_t> 成功返回 DataLength，非法长度返回 std::nullopt
 */
constexpr std::optional<std::uint32_t> size_to_dlc(std::size_t size) noexcept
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
            return static_cast<std::uint32_t>(size) * FDCAN_DLC_BYTES_1;
        case 12U:
            return 9U * FDCAN_DLC_BYTES_1;
        case 16U:
            return 10U * FDCAN_DLC_BYTES_1;
        case 20U:
            return 11U * FDCAN_DLC_BYTES_1;
        case 24U:
            return 12U * FDCAN_DLC_BYTES_1;
        case 32U:
            return 13U * FDCAN_DLC_BYTES_1;
        case 48U:
            return 14U * FDCAN_DLC_BYTES_1;
        case 64U:
            return 15U * FDCAN_DLC_BYTES_1;
        default:
            return std::nullopt;    // 非 CAN FD 规范长度
    }
}
}    // namespace

namespace unimux::pal::stm32
{
/**
 * @brief 构造函数
 * @param handle FDCAN 句柄
 */
STM32FDCAN::STM32FDCAN(FDCAN_HandleTypeDef &handle) noexcept
    : handle_{handle}
{
    const InterruptMask mask;
    if (find_instance(&handle_) != nullptr)
    {
        return;
    }
    // 句柄未注册就将其注册到实例
    for (std::size_t i = 0U; i < MAX_INSTANCES; i++)
    {
        if (g_instances[i] == nullptr)
        {
            g_instances[i] = this;
            g_handles[i] = &handle_;
            return;
        }
    }
    // 注册表满:保留对象,但 start() 会失败。
}

/**
 * @brief 析构函数
 */
STM32FDCAN::~STM32FDCAN() noexcept
{
    // 先停外设并关中断通知,再从全局注册表摘除,避免窗口期内电平触发 RX FIFO 中断无限重入
    if (is_started_)
    {
        (void)stop();
    }
    const InterruptMask mask;
    for (std::size_t i = 0U; i < MAX_INSTANCES; i++)
    {
        if (g_instances[i] == this)
        {
            g_instances[i] = nullptr;
            g_handles[i] = nullptr;
        }
    }
}

/**
 * @brief 启动 CAN FD 模块
 * @note 已经启动时返回 Ok:原实现这里返回的是 true,属于幂等成功而不是失败,所以不映射成 Busy。
 * @return core::Status 状态
 */
core::Status STM32FDCAN::start() noexcept
{
    using core::Source;
    using core::StatusCode;

    // 已经启动:幂等成功,原实现返回 true,保持同样的语义。
    if (is_started_)
    {
        return core::Ok;
    }
    // 句柄为空或当前实例与注册实例不符,启动不了。
    // 这里没有 HAL 返回码,detail 留 0。
    if (handle_.Instance == nullptr || find_instance(&handle_) != this)
    {
        return {StatusCode::PlatformError, Source::Pal, 0U};
    }
    const HAL_StatusTypeDef start_status = HAL_FDCAN_Start(&handle_);
    if (start_status != HAL_OK)
    {
        return {StatusCode::PlatformError, Source::Pal, static_cast<std::uint16_t>(start_status)};
    }
    // 使能 FD CAN 接收 FIFO0 新消息中断和总线离线中断和被动错误中断
    const HAL_StatusTypeDef notify_status =
        HAL_FDCAN_ActivateNotification(&handle_, FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_BUS_OFF | FDCAN_IT_ERROR_PASSIVE, 0U);
    if (notify_status != HAL_OK)
    {
        (void)HAL_FDCAN_Stop(&handle_);
        return {StatusCode::PlatformError, Source::Pal, static_cast<std::uint16_t>(notify_status)};
    }
    is_started_ = true;
    return core::Ok;
}

/**
 * @brief 停止 CAN FD 接收
 * @note 关闭与 start() 里 Activate 完全一致的那组中断通知,并把外设停回 READY。
 * @note stop() 之后收发都不可用:发送返回 NotInitialized,需要重新 start() 才能继续。
 * @return core::Status 状态
 */
core::Status STM32FDCAN::stop() noexcept
{
    using core::Source;
    using core::StatusCode;

    // 未启动时 stop() 是幂等的
    if (!is_started_)
    {
        return core::Ok;
    }
    // 关闭与 start() 里 Activate 的同一组通知项
    const HAL_StatusTypeDef notify_status =
        HAL_FDCAN_DeactivateNotification(&handle_, FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_BUS_OFF | FDCAN_IT_ERROR_PASSIVE);
    if (notify_status != HAL_OK)
    {
        return {StatusCode::PlatformError, Source::Pal, static_cast<std::uint16_t>(notify_status)};
    }
    // 停外设:HAL_FDCAN_Start 要求句柄是 READY 状态,停过之后 start() 才拉得起来
    const HAL_StatusTypeDef stop_status = HAL_FDCAN_Stop(&handle_);
    if (stop_status != HAL_OK)
    {
        return {StatusCode::PlatformError, Source::Pal, static_cast<std::uint16_t>(stop_status)};
    }
    is_started_ = false;
    return core::Ok;
}

/**
 * @brief 发送经典 CAN 帧
 * @param frame 要发送的经典 CAN 帧
 * @param timeout 发送超时时间
 * @return core::Status 发送状态
 */
core::Status STM32FDCAN::send(const CANFrame &frame, core::Duration timeout) noexcept
{
    using core::Source;
    using core::StatusCode;

    if (!frame.id.is_valid() || frame.size > 8U || timeout < core::Duration::zero())
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }
    if (!is_started_)
    {
        return {StatusCode::NotInitialized, Source::Pal};
    }

    FDCAN_TxHeaderTypeDef header{};
    header.Identifier = frame.id.value;                                                // 配置消息 ID
    header.IdType = frame.id.is_extended ? FDCAN_EXTENDED_ID : FDCAN_STANDARD_ID;      // 配置 ID 类型
    header.TxFrameType = FDCAN_DATA_FRAME;                                             // 配置帧为数据帧
    header.DataLength = static_cast<std::uint32_t>(frame.size) * FDCAN_DLC_BYTES_1;    // 配置数据长度
    header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;                                     // 配置错误状态指示器
    header.BitRateSwitch = FDCAN_BRS_OFF;                                              // 关闭可变波特率
    header.FDFormat = FDCAN_CLASSIC_CAN;                                               // 配置为经典 CAN 模式
    header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;                                    // 关闭发送事件 FIFO 控制
    header.MessageMarker = 0U;                                                         // 配置消息标记为 0

    if (timeout > core::Duration::zero() && is_blocking_forbidden_context())
    {
        return {StatusCode::InvalidContext, Source::Pal};
    }

    const std::uint32_t timeout_ms = core::to_ms(timeout);
    const std::uint32_t start = HAL_GetTick();
    while (true)
    {
        // 在临界区内原子检查空位并提交,消除多线程/中断并发 TOCTOU 竞争
        {
            const InterruptMask mask;
            if (HAL_FDCAN_GetTxFifoFreeLevel(&handle_) > 0U)
            {
                const HAL_StatusTypeDef status = HAL_FDCAN_AddMessageToTxFifoQ(
                    &handle_, &header, const_cast<std::uint8_t *>(frame.data));

                return status == HAL_OK ? core::Ok
                                        : core::Status{StatusCode::PlatformError, Source::Pal,
                                                       static_cast<std::uint16_t>(status)};
            }
        }
        // 发送超时时，非阻塞调用(timeout=0)时返回 Busy;阻塞等待模式耗尽预算后返回 Timeout
        if (HAL_GetTick() - start >= timeout_ms)
        {
            return {timeout_ms == 0U ? StatusCode::Busy : StatusCode::Timeout, Source::Pal};
        }
    }
}

/**
 * @brief 发送 CAN FD 帧
 * @param frame 要发送的 CAN FD 帧
 * @param timeout 发送超时时间
 * @return core::Status 发送状态
 */
core::Status STM32FDCAN::send(const CANFDFrame &frame, core::Duration timeout) noexcept
{
    using core::Source;
    using core::StatusCode;

    if (!frame.id.is_valid() || frame.size > CANFDFrame::MAX_DATA ||
        timeout < core::Duration::zero())
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }
    // 非规范长度无法用 DLC 表达，显式报错
    const auto data_length = size_to_dlc(frame.size);
    if (!data_length.has_value())
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }
    if (!is_started_)
    {
        return {StatusCode::NotInitialized, Source::Pal};
    }
    // CubeMX 未配置成 FD 模式时，硬件发不出 FD 帧，不做降级，直接报错
    if (handle_.Init.FrameFormat == FDCAN_FRAME_CLASSIC)
    {
        return {StatusCode::Unsupported, Source::Pal};
    }

    FDCAN_TxHeaderTypeDef header{};
    header.Identifier = frame.id.value;                                              // 配置消息 ID
    header.IdType = frame.id.is_extended ? FDCAN_EXTENDED_ID : FDCAN_STANDARD_ID;    // 配置 ID 类型
    header.TxFrameType = FDCAN_DATA_FRAME;                                           // 配置帧为数据帧
    header.DataLength = *data_length;                                                // 配置数据长度
    header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;                                   // 配置错误状态指示器
    header.BitRateSwitch = frame.brs ? FDCAN_BRS_ON : FDCAN_BRS_OFF;                 // 配置可变波特率
    header.FDFormat = FDCAN_FD_CAN;                                                  // 配置为 CAN FD 模式
    header.TxEventFifoControl = FDCAN_NO_TX_EVENTS;                                  // 关闭发送事件 FIFO 控制
    header.MessageMarker = 0U;                                                       // 配置消息标记为 0

    if (timeout > core::Duration::zero() && is_blocking_forbidden_context())
    {
        return {StatusCode::InvalidContext, Source::Pal};
    }
    const std::uint32_t timeout_ms = core::to_ms(timeout);
    const std::uint32_t start = HAL_GetTick();
    while (true)
    {
        // 在临界区内原子检查空位并提交,消除多线程/中断并发 TOCTOU 竞争
        {
            const InterruptMask mask;
            if (HAL_FDCAN_GetTxFifoFreeLevel(&handle_) > 0U)
            {
                const HAL_StatusTypeDef status = HAL_FDCAN_AddMessageToTxFifoQ(
                    &handle_, &header, const_cast<std::uint8_t *>(frame.data));
                return status == HAL_OK ? core::Ok
                                        : core::Status{StatusCode::PlatformError, Source::Pal,
                                                       static_cast<std::uint16_t>(status)};
            }
        }
        // 发送超时时，非阻塞调用(timeout=0)时返回 Busy;阻塞等待模式耗尽预算后返回 Timeout
        if (HAL_GetTick() - start >= timeout_ms)
        {
            return {timeout_ms == 0U ? StatusCode::Busy : StatusCode::Timeout, Source::Pal};
        }
    }
}

/**
 * @brief 接收经典 CAN 帧
 * @return core::Result<CANFrame> 成功时带帧;暂时没有数据返回 NotReady
 */
core::Result<CANFrame> STM32FDCAN::receive() noexcept
{
    // pop 期间屏蔽接收中断,避免槽位被覆盖。
    const InterruptMask mask;
    CANFrame frame{};
    if (!queue_.pop(frame))
    {
        return {core::StatusCode::NotReady, core::Source::Pal};
    }
    return frame;
}

/**
 * @brief 接收 CAN FD 帧
 * @return core::Result<CANFDFrame> 成功时带帧;暂时没有数据返回 NotReady
 */
core::Result<CANFDFrame> STM32FDCAN::receive_fd() noexcept
{
    const InterruptMask mask;
    CANFDFrame frame{};
    if (!fd_queue_.pop(frame))
    {
        return {core::StatusCode::NotReady, core::Source::Pal};
    }
    return frame;
}

/**
 * @brief 检查总线是否正常
 * @return bool 是否正常
 */
bool STM32FDCAN::is_bus_ok() const noexcept
{
    if (!is_started_)
    {
        return false;
    }

    FDCAN_ProtocolStatusTypeDef status{};
    if (HAL_FDCAN_GetProtocolStatus(&handle_, &status) != HAL_OK)
    {
        return false;
    }
    return status.BusOff == 0U && status.ErrorPassive == 0U;
}

/**
 * @brief 获取错误状态中断触发次数
 * @return std::uint32_t 自构造以来累计次数
 */
std::uint32_t STM32FDCAN::error_events() const noexcept
{
    return error_events_;
}

/**
 * @brief 分发接收中断处理函数
 * @param handle FDCAN 句柄
 */
void STM32FDCAN::dispatch_rx(FDCAN_HandleTypeDef *handle) noexcept
{
    STM32FDCAN *instance = find_instance(handle);
    if (instance == nullptr)
    {
        return;
    }

    // 只要FIFO 0 有数据,就一直处理。
    while (HAL_FDCAN_GetRxFifoFillLevel(handle, FDCAN_RX_FIFO0) > 0U)
    {
        FDCAN_RxHeaderTypeDef header{};
        // HAL 在返回帧头前根据 DLC 拷贝数据，接收区必须容纳最大的 DLC。
        std::uint8_t data[64]{};
        if (HAL_FDCAN_GetRxMessage(handle, FDCAN_RX_FIFO0, &header, data) != HAL_OK)
        {
            return;
        }
        if (header.RxFrameType != FDCAN_DATA_FRAME)    // 不是数据帧直接扔掉
        {
            continue;
        }

        const std::uint32_t dlc = header.DataLength / FDCAN_DLC_BYTES_1;
        if (header.FDFormat == FDCAN_CLASSIC_CAN)
        {
            if (dlc > 8U)    // 经典 CAN 帧 DLC 大于 8 直接扔掉
            {
                continue;
            }
            CANFrame frame{};
            frame.id.value = header.Identifier;
            frame.id.is_extended = header.IdType == FDCAN_EXTENDED_ID;
            frame.size = static_cast<std::uint8_t>(dlc);
            std::copy_n(data, frame.size, frame.data);
            instance->push(frame);
            // 回调副本在临界区内取,调用在临界区外:改绑不会让中断看到半份回调,
            // 用户回调的耗时不计入中断屏蔽时间。
            RXCallback callback{};
            {
                const InterruptMask mask;
                callback = instance->rx_callback_;
            }
            // 先入队再 fire:队列满时帧仍按引用传给回调,不丢数据
            callback(in_interrupt_context(), frame);
            continue;
        }

        if (dlc > 15U)    // CAN FD 帧 DLC 大于 15 直接扔掉
        {
            continue;
        }
        CANFDFrame fd_frame{};
        fd_frame.id.value = header.Identifier;
        fd_frame.id.is_extended = header.IdType == FDCAN_EXTENDED_ID;
        fd_frame.size = FD_DLC_BYTES[dlc];
        fd_frame.brs = header.BitRateSwitch == FDCAN_BRS_ON;
        std::copy_n(data, fd_frame.size, fd_frame.data);
        instance->push(fd_frame);
        // 回调副本在临界区内取,调用在临界区外
        FDRXCallback callback{};
        {
            const InterruptMask mask;
            callback = instance->fd_rx_callback_;
        }
        // 先入队再 fire:队列满时帧仍按引用传给回调,不丢数据
        callback(in_interrupt_context(), fd_frame);
    }
}

/**
 * @brief 分发错误状态处理函数
 * @param handle FDCAN 句柄
 */
void STM32FDCAN::dispatch_error(FDCAN_HandleTypeDef *handle) noexcept
{
    // 如果实例不存在，直接退出，该中断错误事件无意义。
    STM32FDCAN *instance = find_instance(handle);
    if (instance == nullptr)
    {
        return;
    }
    // 对应实例的错误状态中断次数加一
    instance->error_events_ = instance->error_events_ + 1U;
    // FDCAN 进入 Bus-Off 后硬件会置位 CCCR.INIT 并冻结外设,需软件清 INIT 启动恢复序列
    if (handle != nullptr && handle->Instance != nullptr)
    {
        FDCAN_ProtocolStatusTypeDef protocol{};
        if (HAL_FDCAN_GetProtocolStatus(handle, &protocol) == HAL_OK && protocol.BusOff != 0U)
        {
            CLEAR_BIT(handle->Instance->CCCR, FDCAN_CCCR_INIT);
        }
    }
    // 钩子副本在临界区内取,调用在临界区外
    core::EventHook hook{};
    {
        const InterruptMask mask;
        hook = instance->event_hook_;
    }
    // 错误、bus-off 这类不带数据的事件走事件钩子
    hook.fire(in_interrupt_context());
}

/**
 * @brief 写入经典 CAN 帧到接收环形缓冲
 * @param frame 要写入的经典 CAN 帧
 */
void STM32FDCAN::push(const CANFrame &frame) noexcept
{
    const InterruptMask mask;
    if (!queue_.push(frame))    // 写入失败，丢帧计数加一
    {
        dropped_ = dropped_ + 1U;
    }
}

/**
 * @brief 写入 FD CAN 帧到接收环形缓冲
 * @param frame 要写入的 FD CAN 帧
 */
void STM32FDCAN::push(const CANFDFrame &frame) noexcept
{
    const InterruptMask mask;
    if (!fd_queue_.push(frame))    // 写入失败，丢帧计数加一
    {
        dropped_ = dropped_ + 1U;
    }
}

/**
 * @brief 获取丢弃的帧数
 * @return std::uint32_t 自构造以来累计次数
 */
std::uint32_t STM32FDCAN::dropped() const noexcept
{
    return dropped_;
}

/**
 * @brief 绑定经典帧接收回调
 * @note 运行期改绑安全:写侧关中断赋值,中断侧在临界区内取副本、临界区外调用。
 *       改绑后旧回调可能仍在执行最后一次调用。
 * @param callback 回调,空回调表示不通知
 */
void STM32FDCAN::set_rx_callback(RXCallback callback) noexcept
{
    const InterruptMask mask;
    rx_callback_ = callback;
}

/**
 * @brief 绑定 FD 帧接收回调
 * @note 运行期改绑安全:写侧关中断赋值,中断侧在临界区内取副本、临界区外调用。
 *       改绑后旧回调可能仍在执行最后一次调用。
 * @param callback 回调,空回调表示不通知
 */
void STM32FDCAN::set_fd_rx_callback(FDRXCallback callback) noexcept
{
    const InterruptMask mask;
    fd_rx_callback_ = callback;
}

/**
 * @brief 绑定不带数据的事件钩子:错误、bus-off 等
 * @note 运行期改绑安全:写侧关中断赋值,中断侧在临界区内取副本、临界区外调用。
 *       改绑后旧钩子可能仍在执行最后一次调用。
 * @param hook 钩子,空钩子表示不通知
 */
void STM32FDCAN::set_event_hook(core::EventHook hook) noexcept
{
    const InterruptMask mask;
    event_hook_ = hook;
}
}    // namespace unimux::pal::stm32

/**
 * @brief 接收中断处理函数
 * @param hfdcan FDCAN 句柄
 * @param RxFifo0ITs 接收 FIFO 0 中断时间戳
 */
extern "C" void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, std::uint32_t RxFifo0ITs)
{
    (void)RxFifo0ITs;
    unimux::pal::stm32::STM32FDCAN::dispatch_rx(hfdcan);
}

/**
 * @brief 错误状态中断函数
 * @param hfdcan FDCAN 句柄
 * @param ErrorStatusITs 错误状态中断时间戳
 */
extern "C" void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hfdcan, std::uint32_t ErrorStatusITs)
{
    (void)ErrorStatusITs;
    unimux::pal::stm32::STM32FDCAN::dispatch_error(hfdcan);
}

#endif    // FDCAN
