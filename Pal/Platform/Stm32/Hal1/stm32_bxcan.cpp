/**
================================================================================

          ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
          ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
          ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
          ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
          ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
           ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
last update: 2026-11-27
================================================================================
 * @brief 提供 STM32 HAL1 bxCAN 的具体实现。
 * @note 部分版本 HAL 库有 bug，CAN邮箱需有两个空位才能稳定发送数据。
 * @note 如果遇到发送失败，请尝试改为 HAL_CAN_GetTxMailboxesFreeLevel(&handle_) > 1U。
================================================================================
 */
#include "Platform/STM32/Hal1/stm32_bxcan.hpp"
#include "Platform/STM32/stm32_interrupt.hpp"
#include <algorithm>

#if defined(CAN1) && !defined(FDCAN1)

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

unimux::pal::stm32::Stm32BxCan *g_instances[MAX_INSTANCES]{};    // 实例注册表
CAN_HandleTypeDef *g_handles[MAX_INSTANCES]{};                  // 句柄注册表

/**
 * @brief 根据句柄查找实例
 * @param handle 要查找的句柄
 * @return unimux::pal::stm32::Stm32BxCan* 实例指针
 * @return nullptr 未找到
 */
unimux::pal::stm32::Stm32BxCan *find_instance(CAN_HandleTypeDef *handle) noexcept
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
Stm32BxCan::Stm32BxCan(CAN_HandleTypeDef &handle) noexcept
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
Stm32BxCan::~Stm32BxCan() noexcept
{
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
 * @return true 成功
 * @return false 失败
 */
bool Stm32BxCan::start() noexcept
{
    if (is_started_)
    {
        return true;
    }
    // 句柄为空或当前实例与注册实例不符，返回 false
    if (handle_.Instance == nullptr || find_instance(&handle_) != this)
    {
        return false;
    }
    if (HAL_CAN_Start(&handle_) != HAL_OK)
    {
        return false;
    }
    // 使能接收 FIFO0 新消息、总线关闭和被动错误中断
    if (HAL_CAN_ActivateNotification(
            &handle_, CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_BUSOFF | CAN_IT_ERROR_PASSIVE) != HAL_OK)
    {
        (void)HAL_CAN_Stop(&handle_);
        return false;
    }
    is_started_ = true;
    return true;
}

/**
 * @brief 发送经典 CAN 帧
 * @param frame 要发送的经典 CAN 帧
 * @param timeout 发送超时时间
 * @return core::Status 发送状态
 */
core::Status Stm32BxCan::send(const CanFrame &frame, core::Duration timeout) noexcept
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
        // 等待发送邮箱有空位
        if (HAL_CAN_GetTxMailboxesFreeLevel(&handle_) > 0U)
        {
            std::uint32_t mailbox = 0U;
            const HAL_StatusTypeDef status = HAL_CAN_AddTxMessage(
                &handle_, &header, const_cast<std::uint8_t *>(frame.data), &mailbox);

            return status == HAL_OK ? core::Ok
                                    : core::Status{StatusCode::PlatformError, Source::Pal,
                                                   static_cast<std::uint16_t>(status)};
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
 * @return core::Result<CanFrame> 成功时带帧;暂时没有数据返回 NotReady
 */
core::Result<CanFrame> Stm32BxCan::receive() noexcept
{
    // pop 期间屏蔽接收中断,避免槽位被覆盖。
    const InterruptMask mask;
    CanFrame frame{};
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
bool Stm32BxCan::is_bus_ok() const noexcept
{
    if (!is_started_)
    {
        return false;
    }

    const std::uint32_t error = HAL_CAN_GetError(&handle_);
    return (error & (HAL_CAN_ERROR_BOF | HAL_CAN_ERROR_EPV)) == 0U;
}

/**
 * @brief 获取错误状态中断触发次数
 * @return std::uint32_t 自构造以来累计次数
 */
std::uint32_t Stm32BxCan::error_events() const noexcept
{
    return error_events_;
}

/**
 * @brief 获取接收缓冲丢弃的帧数
 * @return std::uint32_t 自构造以来累计次数
 */
std::uint32_t Stm32BxCan::dropped() const noexcept
{
    return dropped_;
}

/**
 * @brief 分发接收中断处理函数
 * @param handle CAN 句柄
 */
void Stm32BxCan::dispatch_rx(CAN_HandleTypeDef *handle) noexcept
{
    Stm32BxCan *instance = find_instance(handle);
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
        CanFrame frame{};
        frame.id.is_extended = header.IDE == CAN_ID_EXT;
        frame.id.value = frame.id.is_extended ? header.ExtId : header.StdId;
        frame.size = static_cast<std::uint8_t>(header.DLC);
        std::copy_n(data, frame.size, frame.data);
        instance->push(frame);
        // 先入队再 fire:队列满时帧仍按引用传给回调,不丢数据
        instance->rx_callback_(in_interrupt_context(), frame);
    }
}

/**
 * @brief 分发错误状态处理函数
 * @param handle CAN 句柄
 */
void Stm32BxCan::dispatch_error(CAN_HandleTypeDef *handle) noexcept
{
    // 如果实例不存在，直接退出，该中断错误事件无意义。
    Stm32BxCan *instance = find_instance(handle);
    if (instance == nullptr)
    {
        return;
    }
    // 对应实例的错误状态中断次数加一
    instance->error_events_ = instance->error_events_ + 1U;
    // 错误、bus-off 这类不带数据的事件走事件钩子
    instance->event_hook_.fire(in_interrupt_context());
}

/**
 * @brief 写入经典 CAN 帧到接收环形缓冲
 * @param frame 要写入的经典 CAN 帧
 */
void Stm32BxCan::push(const CanFrame &frame) noexcept
{
    if (!queue_.push(frame))    // 写入失败，丢帧计数加一
    {
        dropped_ = dropped_ + 1U;
    }
}

/**
 * @brief 绑定经典帧接收回调
 * @note 只允许在启动外设之前绑定;运行期改绑需要平台临界区保护,本轮不做。
 * @param callback 回调,空回调表示不通知
 */
void Stm32BxCan::set_rx_callback(RxCallback callback) noexcept
{
    rx_callback_ = callback;
}

/**
 * @brief 绑定不带数据的事件钩子:错误、bus-off 等
 * @note 只允许在启动外设之前绑定;运行期改绑需要平台临界区保护,本轮不做。
 * @param hook 钩子,空钩子表示不通知
 */
void Stm32BxCan::set_event_hook(core::EventHook hook) noexcept
{
    event_hook_ = hook;
}
}    // namespace unimux::pal::stm32

/**
 * @brief 接收中断处理函数
 * @param hcan CAN 句柄
 */
extern "C" void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    unimux::pal::stm32::Stm32BxCan::dispatch_rx(hcan);
}

/**
 * @brief 错误状态中断函数
 * @param hcan CAN 句柄
 */
extern "C" void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *hcan)
{
    unimux::pal::stm32::Stm32BxCan::dispatch_error(hcan);
}

#endif    // CAN1
