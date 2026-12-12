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
 * @brief 提供 STM32 HAL1 USB CDC 虚拟串口的接口。
================================================================================
 */
#include "unimux/pal/platform/stm32/hal1/stm32_usb_cdc.hpp"
#include "unimux/pal/platform/stm32/stm32_dcache.hpp"
#include "unimux/pal/platform/stm32/stm32_interrupt.hpp"
#include "unimux/pal/platform/stm32/hal1/stm32_usb_cdc_hook.h"
#include <cstring>

namespace unimux::pal::stm32
{
namespace
{
constexpr std::size_t MAX_INSTANCES = 2U;

using unimux::pal::stm32::STM32USBCDC;

STM32USBCDC *registry[MAX_INSTANCES]{};

// 发送暂存区的生命周期独立于 C++ 包装对象:实例销毁时,在途传输仍需要一个有效缓冲。
// 放进 .dma_buffer 段保证 H7/F7 USB OTG HS 内置 DMA 可访问。
#if defined(UNIMUX_DMA_BUFFER_SECTION)
alignas(32) std::uint8_t
    tx_stage[MAX_INSTANCES][STM32USBCDC::TX_SLOTS][STM32USBCDC::TX_SLOT_SIZE]
    UNIMUX_DMA_BUFFER_SECTION{};
#else
alignas(32) std::uint8_t
    tx_stage[MAX_INSTANCES][STM32USBCDC::TX_SLOTS][STM32USBCDC::TX_SLOT_SIZE]{};
#endif

USBD_CDC_HandleTypeDef *cdc_state(const USBD_HandleTypeDef &handle) noexcept
{
    return static_cast<USBD_CDC_HandleTypeDef *>(handle.pClassData);
}
}    // namespace

STM32USBCDC::STM32USBCDC(USBD_HandleTypeDef &handle) noexcept
    : handle_{handle}
{
    const InterruptMask mask;
    if (find(&handle_) != nullptr)
    {
        return;
    }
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

STM32USBCDC::~STM32USBCDC() noexcept
{
    const InterruptMask mask;
    tx_head_ = 0U;
    tx_tail_ = 0U;
    tx_count_ = 0U;
    zlp_pending_ = false;
    if (slot_ < MAX_INSTANCES)
    {
        registry[slot_] = nullptr;
    }
}

core::Status STM32USBCDC::write(const std::uint8_t *data, std::size_t size) noexcept
{
    using core::Source;
    using core::StatusCode;

    if (data == nullptr || size == 0U)
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }
    if (size > TX_SLOT_SIZE)
    {
        return {StatusCode::OutOfRange, Source::Pal};
    }

    const InterruptMask mask;
    // 未枚举或主机关了串口时不能发:IN 传输要主机发令牌才会完成,否则只会堆队列
    if (slot_ >= MAX_INSTANCES || !dtr_ || handle_.dev_state != USBD_STATE_CONFIGURED ||
        cdc_state(handle_) == nullptr)
    {
        return {StatusCode::NotReady, Source::Pal};
    }
    if (tx_count_ >= TX_SLOTS)
    {
        return {StatusCode::Busy, Source::Pal};
    }

    std::memcpy(tx_stage[slot_][tx_tail_], data, size);
    tx_size_[tx_tail_] = static_cast<std::uint16_t>(size);
    tx_tail_ = static_cast<std::uint8_t>((tx_tail_ + 1U) % TX_SLOTS);
    ++tx_count_;
    if (tx_count_ != 1U)
    {
        return core::Ok;    // 已有帧在发,排到队尾即可
    }
    return start_tx();
}

core::Status STM32USBCDC::write_blocking(const std::uint8_t *data, std::size_t size,
                                         core::Duration timeout) noexcept
{
    using core::Source;
    using core::StatusCode;

    if (data == nullptr || size == 0U)
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }
    if (is_blocking_forbidden_context())
    {
        return {StatusCode::InvalidContext, Source::Pal};
    }

    const std::uint32_t timeout_ms = core::to_ms(timeout);
    const std::uint32_t start = HAL_GetTick();
    // 先等队列排空,避免和异步队列抢同一个 IN 端点
    while (tx_pending() != 0U)
    {
        if ((HAL_GetTick() - start) >= timeout_ms)
        {
            return {StatusCode::Timeout, Source::Pal};
        }
    }

    const core::Status status = write(data, size);
    if (!status.is_ok() || timeout_ms == 0U)
    {
        return status;    // timeout 为 0 表示只提交,不等主机取走
    }

    while (tx_pending() != 0U)
    {
        if ((HAL_GetTick() - start) >= timeout_ms)
        {
            return {StatusCode::Timeout, Source::Pal};
        }
    }
    return core::Ok;
}

std::size_t STM32USBCDC::tx_pending() const noexcept
{
    const InterruptMask mask;
    std::size_t pending = 0U;
    for (std::uint8_t index = 0U; index < tx_count_; ++index)
    {
        pending += tx_size_[(tx_head_ + index) % TX_SLOTS];
    }
    return pending;
}

core::Status STM32USBCDC::send_packet(std::uint8_t *buffer, std::size_t size) noexcept
{
    using core::Source;
    using core::StatusCode;

    if (size > 0U)
    {
        clean_dcache(buffer, size);
    }
    // detail 记录失败阶段:0x01 设置发送缓冲,0x02 启动发送。
    if (USBD_CDC_SetTxBuffer(&handle_, buffer, static_cast<std::uint16_t>(size)) != USBD_OK)
    {
        return {StatusCode::PlatformError, Source::Pal, 0x01U};
    }
    if (USBD_CDC_TransmitPacket(&handle_) != USBD_OK)
    {
        return {StatusCode::PlatformError, Source::Pal, 0x02U};
    }
    return core::Ok;
}

core::Status STM32USBCDC::start_tx() noexcept
{
    const core::Status status = send_packet(tx_stage[slot_][tx_head_], tx_size_[tx_head_]);
    if (!status.is_ok())
    {
        // 启动失败这一帧不会再有完成中断,直接丢弃,否则队列永远卡在队头
        advance_head();
    }
    return status;
}

void STM32USBCDC::advance_head() noexcept
{
    if (tx_count_ == 0U)
    {
        return;
    }
    tx_head_ = static_cast<std::uint8_t>((tx_head_ + 1U) % TX_SLOTS);
    --tx_count_;
}

void STM32USBCDC::on_transmit_cplt() noexcept
{
    const InterruptMask mask;
    if (tx_count_ == 0U)
    {
        return;
    }

    if (zlp_pending_)
    {
        // 零长包发完,这一帧才算彻底结束
        zlp_pending_ = false;
        advance_head();
    }
    else if (tx_size_[tx_head_] != 0U && (tx_size_[tx_head_] % PACKET_SIZE) == 0U)
    {
        // 整包结尾必须补零长包,否则主机的 read 收不到帧尾
        zlp_pending_ = true;
        if (send_packet(tx_stage[slot_][tx_head_], 0U).is_ok())
        {
            return;
        }
        zlp_pending_ = false;
        advance_head();
    }
    else
    {
        advance_head();
    }

    while (tx_count_ != 0U)
    {
        if (start_tx().is_ok())
        {
            break;
        }
    }
}

void STM32USBCDC::on_control_line_state(bool dtr) noexcept
{
    const InterruptMask mask;
    dtr_ = dtr;
    if (!dtr)
    {
        // 主机关了串口:清队列,重连后不会把陈旧数据发出去
        tx_head_ = 0U;
        tx_tail_ = 0U;
        tx_count_ = 0U;
        zlp_pending_ = false;
    }
}

void STM32USBCDC::on_receive(const std::uint8_t *data, std::size_t size) noexcept
{
    if (data == nullptr || size == 0U)
    {
        return;
    }
    const InterruptMask mask;
    for (std::size_t index = 0U; index < size; ++index)
    {
        (void)queue_.push(data[index]);
    }
}

core::Result<std::size_t> STM32USBCDC::read(std::uint8_t *data, std::size_t capacity) noexcept
{
    if (data == nullptr || capacity == 0U)
    {
        return {core::StatusCode::InvalidArgument, core::Source::Pal};
    }
    const InterruptMask mask;
    const core::RingView view = queue_.peek(data, capacity);
    queue_.consume_to(view.begin + static_cast<std::uint32_t>(view.size));
    if (view.size == 0U)
    {
        return {core::StatusCode::NotReady, core::Source::Pal};
    }
    return view.size;
}

core::Result<std::size_t> STM32USBCDC::peek(std::uint8_t *data, std::size_t capacity) const noexcept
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

void STM32USBCDC::consume(std::size_t count) noexcept
{
    if (count == 0U)
    {
        return;
    }
    const InterruptMask mask;
    queue_.consume_to(queue_.front_position() + static_cast<std::uint32_t>(count));
}

std::size_t STM32USBCDC::read_available() const noexcept
{
    const InterruptMask mask;
    return queue_.size();
}

STM32USBCDC *STM32USBCDC::find(USBD_HandleTypeDef *handle) noexcept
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

void STM32USBCDC::dispatch_receive(USBD_HandleTypeDef *handle, const std::uint8_t *data,
                                   std::size_t size) noexcept
{
    STM32USBCDC *instance = find(handle);
    if (instance != nullptr)
    {
        instance->on_receive(data, size);
    }
}

void STM32USBCDC::dispatch_transmit_cplt(USBD_HandleTypeDef *handle) noexcept
{
    STM32USBCDC *instance = find(handle);
    if (instance != nullptr)
    {
        instance->on_transmit_cplt();
    }
}

void STM32USBCDC::dispatch_control_line_state(USBD_HandleTypeDef *handle, bool dtr) noexcept
{
    STM32USBCDC *instance = find(handle);
    if (instance != nullptr)
    {
        instance->on_control_line_state(dtr);
    }
}
}    // namespace unimux::pal::stm32

extern "C" void UnimuxUSBCDC_Receive(USBD_HandleTypeDef *handle, const uint8_t *data,
                                     uint32_t size)
{
    unimux::pal::stm32::STM32USBCDC::dispatch_receive(
        handle, data, static_cast<std::size_t>(size));
}

extern "C" void UnimuxUSBCDC_TransmitCplt(USBD_HandleTypeDef *handle)
{
    unimux::pal::stm32::STM32USBCDC::dispatch_transmit_cplt(handle);
}

extern "C" void UnimuxUSBCDC_ControlLineState(USBD_HandleTypeDef *handle, uint8_t dtr)
{
    unimux::pal::stm32::STM32USBCDC::dispatch_control_line_state(handle, dtr != 0U);
}
