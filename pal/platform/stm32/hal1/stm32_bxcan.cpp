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
 * @brief 提供 STM32 HAL1 bxCAN 的具体实现。
 * @note 部分版本 HAL 库有 bug，CAN邮箱需有两个空位才能稳定发送数据。
 * @note 如果遇到发送失败，请尝试改为 HAL_CAN_GetTxMailboxesFreeLevel(&handle_) > 1U。
================================================================================
 */
#include "unimux/pal/platform/stm32/hal1/stm32_bxcan.hpp"
#include "unimux/pal/platform/stm32/stm32_interrupt.hpp"
#include <algorithm>

#if (defined(CAN1) || defined(CAN)) && !defined(FDCAN1)

namespace
{
using unimux::pal::stm32::InterruptMask;

// 根据被定义的 CAN 外设定义具体允许实例数量
#if defined(CAN3)
constexpr std::size_t MAX_INSTANCES = 3U;
#elif defined(CAN2)
constexpr std::size_t MAX_INSTANCES = 2U;
#else
constexpr std::size_t MAX_INSTANCES = 1U;
#endif

unimux::pal::stm32::STM32BxCAN *g_instances[MAX_INSTANCES]{};    // 实例注册表
CAN_HandleTypeDef *g_handles[MAX_INSTANCES]{};                  // 句柄注册表

/**
 * @brief 根据句柄查找实例
 * @param handle 要查找的句柄
 * @return unimux::pal::stm32::STM32BxCAN* 实例指针
 * @return nullptr 未找到
 */
unimux::pal::stm32::STM32BxCAN *find_instance(CAN_HandleTypeDef *handle) noexcept
{
    for (std::size_t i = 0U; i < MAX_INSTANCES; i++)
    {
        if (g_handles[i] == handle)
        {
            return g_instances[i];
        }
    }
    return nullptr;
}
}    // namespace

namespace unimux::pal::stm32
{
/**
 * @brief 构造函数
 * @param handle CAN 句柄
 */
STM32BxCAN::STM32BxCAN(CAN_HandleTypeDef &handle) noexcept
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
STM32BxCAN::~STM32BxCAN() noexcept
{
    // 先停外设并关中断通知,再从全局注册表摘除,避免窗口期内电平触发 RX FIFO 中断找不到实例导致无限重入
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
 * @brief 启动 CAN 模块
 * @note 已经启动时返回 Ok:原实现这里返回的是 true,属于幂等成功而不是失败,所以不映射成 Busy。
 * @return core::Status 状态
 */
core::Status STM32BxCAN::start() noexcept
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
    const HAL_StatusTypeDef start_status = HAL_CAN_Start(&handle_);
    if (start_status != HAL_OK)
    {
        return {StatusCode::PlatformError, Source::Pal, static_cast<std::uint16_t>(start_status)};
    }
    // 使能接收 FIFO0 新消息、总线关闭、被动错误及总错误中断(按 RM0090 必须同时开 CAN_IT_ERROR/ERRIE)
    const HAL_StatusTypeDef notify_status = HAL_CAN_ActivateNotification(
        &handle_,
        CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_BUSOFF | CAN_IT_ERROR_PASSIVE | CAN_IT_ERROR);
    if (notify_status != HAL_OK)
    {
        (void)HAL_CAN_Stop(&handle_);
        return {StatusCode::PlatformError, Source::Pal, static_cast<std::uint16_t>(notify_status)};
    }
    is_started_ = true;
    return core::Ok;
}

/**
 * @brief 停止 CAN 接收
 * @note 关闭与 start() 里 Activate 完全一致的那组中断通知,并把外设停回 READY。
 * @note stop() 之后收发都不可用:发送返回 NotInitialized,需要重新 start() 才能继续。
 * @return core::Status 状态
 */
core::Status STM32BxCAN::stop() noexcept
{
    using core::Source;
    using core::StatusCode;

    // 未启动时 stop() 是幂等的
    if (!is_started_)
    {
        return core::Ok;
    }
    // 关闭与 start() 里 Activate 的同一组通知项
    const HAL_StatusTypeDef notify_status = HAL_CAN_DeactivateNotification(
        &handle_,
        CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_BUSOFF | CAN_IT_ERROR_PASSIVE | CAN_IT_ERROR);
    if (notify_status != HAL_OK)
    {
        return {StatusCode::PlatformError, Source::Pal, static_cast<std::uint16_t>(notify_status)};
    }
    // 停外设:HAL_CAN_Start 要求句柄是 READY 状态,停过之后 start() 才拉得起来
    const HAL_StatusTypeDef stop_status = HAL_CAN_Stop(&handle_);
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
core::Status STM32BxCAN::send(const CANFrame &frame, core::Duration timeout) noexcept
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

    CAN_TxHeaderTypeDef header{};
    header.RTR = CAN_RTR_DATA;                                      // 配置为数据帧
    header.IDE = frame.id.is_extended ? CAN_ID_EXT : CAN_ID_STD;    // 配置帧 ID 类型
    header.DLC = frame.size;                                        // 配置数据长度
    header.TransmitGlobalTime = DISABLE;                            // 关闭发送时间戳
    // 标准帧与扩展帧分别填写对应的 ID 字段
    if (frame.id.is_extended)
    {
        header.ExtId = frame.id.value;
        header.StdId = 0U;
    }
    else
    {
        header.StdId = frame.id.value;
        header.ExtId = 0U;
    }

    if (timeout > core::Duration::zero() && is_blocking_forbidden_context())
    {
        return {StatusCode::InvalidContext, Source::Pal};
    }

    const std::uint32_t timeout_ms = core::to_ms(timeout);
    const std::uint32_t start = HAL_GetTick();
    while (true)
    {
        // 在临界区内原子检查空邮箱并提交,消除多线程/中断并发 TOCTOU 竞争
        {
            const InterruptMask mask;
            if (HAL_CAN_GetTxMailboxesFreeLevel(&handle_) > 0U)
            {
                std::uint32_t mailbox = 0U;
                const HAL_StatusTypeDef status = HAL_CAN_AddTxMessage(
                    &handle_, &header, const_cast<std::uint8_t *>(frame.data), &mailbox);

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
core::Result<CANFrame> STM32BxCAN::receive() noexcept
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
 * @brief 检查总线是否正常
 * @return bool 是否正常
 */
bool STM32BxCAN::is_bus_ok() const noexcept
{
    if (!is_started_ || handle_.Instance == nullptr)
    {
        return false;
    }

    // 直接读取硬件错误状态寄存器 ESR(实时反映 BOFF/EPVF),
    // 避免读 HAL 粘滞 ErrorCode 导致总线恢复后永久返回 false。
    const std::uint32_t esr = handle_.Instance->ESR;
    return (esr & (CAN_ESR_BOFF | CAN_ESR_EPVF)) == 0U;
}

/**
 * @brief 获取错误状态中断触发次数
 * @return std::uint32_t 自构造以来累计次数
 */
std::uint32_t STM32BxCAN::error_events() const noexcept
{
    return error_events_;
}

/**
 * @brief 获取接收缓冲丢弃的帧数
 * @return std::uint32_t 自构造以来累计次数
 */
std::uint32_t STM32BxCAN::dropped() const noexcept
{
    return dropped_;
}

/**
 * @brief 分发接收中断处理函数
 * @param handle CAN 句柄
 */
void STM32BxCAN::dispatch_rx(CAN_HandleTypeDef *handle) noexcept
{
    STM32BxCAN *instance = find_instance(handle);
    if (instance == nullptr)
    {
        return;
    }

    // 只要 FIFO0 有数据,就一直处理。
    while (HAL_CAN_GetRxFifoFillLevel(handle, CAN_RX_FIFO0) > 0U)
    {
        CAN_RxHeaderTypeDef header{};
        // HAL 会按 DLC 拷贝数据,DLC 可能大于 8,接收区必须容纳最大的 DLC。
        std::uint8_t data[16]{};
        if (HAL_CAN_GetRxMessage(handle, CAN_RX_FIFO0, &header, data) != HAL_OK)
        {
            return;
        }
        if (header.RTR != CAN_RTR_DATA || header.DLC > 8U)    // 远程帧或超长帧直接扔掉
        {
            continue;
        }
        CANFrame frame{};
        frame.id.is_extended = header.IDE == CAN_ID_EXT;
        frame.id.value = frame.id.is_extended ? header.ExtId : header.StdId;
        frame.size = static_cast<std::uint8_t>(header.DLC);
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
    }
}

/**
 * @brief 分发错误状态处理函数
 * @param handle CAN 句柄
 */
void STM32BxCAN::dispatch_error(CAN_HandleTypeDef *handle) noexcept
{
    // 如果实例不存在，直接退出，该中断错误事件无意义。
    STM32BxCAN *instance = find_instance(handle);
    if (instance == nullptr)
    {
        return;
    }
    // 对应实例的错误状态中断次数加一
    instance->error_events_ = instance->error_events_ + 1U;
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
void STM32BxCAN::push(const CANFrame &frame) noexcept
{
    const InterruptMask mask;
    if (!queue_.push(frame))    // 写入失败，丢帧计数加一
    {
        dropped_ = dropped_ + 1U;
    }
}

/**
 * @brief 绑定经典帧接收回调
 * @note 运行期改绑安全:写侧关中断赋值,中断侧在临界区内取副本、临界区外调用。
 *       改绑后旧回调可能仍在执行最后一次调用。
 * @param callback 回调,空回调表示不通知
 */
void STM32BxCAN::set_rx_callback(RXCallback callback) noexcept
{
    const InterruptMask mask;
    rx_callback_ = callback;
}

/**
 * @brief 绑定不带数据的事件钩子:错误、bus-off 等
 * @note 运行期改绑安全:写侧关中断赋值,中断侧在临界区内取副本、临界区外调用。
 *       改绑后旧钩子可能仍在执行最后一次调用。
 * @param hook 钩子,空钩子表示不通知
 */
void STM32BxCAN::set_event_hook(core::EventHook hook) noexcept
{
    const InterruptMask mask;
    event_hook_ = hook;
}
}    // namespace unimux::pal::stm32

/**
 * @brief 接收中断处理函数
 * @param hcan CAN 句柄
 */
extern "C" void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    unimux::pal::stm32::STM32BxCAN::dispatch_rx(hcan);
}

/**
 * @brief 错误状态中断函数
 * @param hcan CAN 句柄
 */
extern "C" void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *hcan)
{
    unimux::pal::stm32::STM32BxCAN::dispatch_error(hcan);
}

#endif    // CAN1
