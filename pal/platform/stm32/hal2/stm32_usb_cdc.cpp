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
 * @brief 提供 STM32 HAL2 USB CDC 虚拟串口 端口的具体实现。
================================================================================
 */
#include "unimux/pal/platform/stm32/hal2/stm32_usb_cdc.hpp"
#include "unimux/pal/platform/stm32/stm32_interrupt.hpp"
#include "stm32_hal.h"
#include <array>
#include <cstring>

#if !defined(UX_DEVICE_STANDALONE)
#error "UNIMUX_STM32_USB_CDC requires USBX Device Standalone"
#endif

namespace unimux::pal::stm32
{
namespace
{
constexpr std::size_t MAX_INSTANCES = 2U;

STM32USBCDC *registry[MAX_INSTANCES]{};

// 发送暂存区的生命周期独立于 C++ 包装对象:对象销毁时,在途传输仍需要有效缓冲。
alignas(32) std::array<std::array<UCHAR, STM32USBCDC::TX_SLOT_SIZE>, STM32USBCDC::TX_SLOTS>
    tx_stage[MAX_INSTANCES]{};
}    // namespace

STM32USBCDC::~STM32USBCDC() noexcept
{
    const InterruptMask lock;
    instance_ = nullptr;
    dtr_ = false;
    clear_tx();
    rx_.clear();
    if (slot_ < MAX_INSTANCES)
    {
        registry[slot_] = nullptr;
        slot_ = 0xFFU;
    }
}

void STM32USBCDC::activate(UX_SLAVE_CLASS_CDC_ACM &instance) noexcept
{
    if (instance_ != nullptr && instance_ != &instance)
    {
        return;
    }
    instance_ = &instance;
    if (slot_ >= MAX_INSTANCES)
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
    dtr_ = instance.ux_slave_class_cdc_acm_data_dtr_state != 0U;
    clear_tx();
    rx_.clear();
}

void STM32USBCDC::deactivate(const UX_SLAVE_CLASS_CDC_ACM &instance) noexcept
{
    if (instance_ == &instance)
    {
        const InterruptMask lock;
        instance_ = nullptr;
        dtr_ = false;
        clear_tx();
        rx_.clear();
        if (slot_ < MAX_INSTANCES)
        {
            registry[slot_] = nullptr;
            slot_ = 0xFFU;
        }
    }
}

void STM32USBCDC::clear_tx() noexcept
{
    tx_head_ = 0U;
    tx_tail_ = 0U;
    tx_count_ = 0U;
    in_flight_ = false;
    zlp_pending_ = false;
}

void STM32USBCDC::advance_head() noexcept
{
    if (tx_count_ == 0U)
    {
        return;
    }
    tx_head_ = static_cast<std::uint8_t>((tx_head_ + 1U) % TX_SLOTS);
    --tx_count_;
    if (tx_count_ == 0U)
    {
        tx_head_ = 0U;
        tx_tail_ = 0U;
    }
}

core::Status STM32USBCDC::advance_tx() noexcept
{
    using core::Source;
    using core::StatusCode;

    if (instance_ == nullptr || slot_ >= MAX_INSTANCES || !in_flight_ || tx_count_ == 0U)
    {
        return {StatusCode::NotReady, Source::Pal};
    }

    const std::size_t size = tx_size_[tx_head_];
    ULONG written{};
    const auto state = ux_device_class_cdc_acm_write_run(
        instance_, tx_stage[slot_][tx_head_].data(), static_cast<ULONG>(size), &written);
    if (state == UX_STATE_WAIT)
    {
        return {StatusCode::Busy, Source::Pal};
    }

    in_flight_ = false;
    if (state == UX_STATE_NEXT && written == size)
    {
        // 整包结尾必须补零长包，否则主机的 read 收不到帧尾。
        if (size != 0U && (size % PACKET_SIZE) == 0U)
        {
            zlp_pending_ = true;
        }
        else
        {
            advance_head();
        }
        return core::Ok;
    }

    // 启动失败这一帧不会再有完成通知，直接丢弃，否则队列永远卡在队头。
    advance_head();
    return {StatusCode::PlatformError, Source::Pal, static_cast<std::uint16_t>(state)};
}

core::Status STM32USBCDC::start_tx() noexcept
{
    using core::Source;
    using core::StatusCode;

    if (instance_ == nullptr || slot_ >= MAX_INSTANCES || tx_count_ == 0U || in_flight_)
    {
        return {StatusCode::NotReady, Source::Pal};
    }
    in_flight_ = true;
    const core::Status status = advance_tx();
    if (status.code == StatusCode::Busy)
    {
        return core::Ok;    // 已交给 USBX，等待后续 poll() 推进
    }
    if (!status.is_ok())
    {
        in_flight_ = false;
    }
    return status;
}

core::Status STM32USBCDC::send_zlp() noexcept
{
    using core::Source;
    using core::StatusCode;

    if (instance_ == nullptr || slot_ >= MAX_INSTANCES || tx_count_ == 0U)
    {
        return {StatusCode::NotReady, Source::Pal};
    }
    ULONG written{};
    const auto state = ux_device_class_cdc_acm_write_run(
        instance_, tx_stage[slot_][tx_head_].data(), 0U, &written);
    if (state == UX_STATE_WAIT)
    {
        return {StatusCode::Busy, Source::Pal};
    }
    return state == UX_STATE_NEXT
               ? core::Ok
               : core::Status{StatusCode::PlatformError, Source::Pal,
                              static_cast<std::uint16_t>(state)};
}

void STM32USBCDC::poll() noexcept
{
    if (instance_ == nullptr)
    {
        return;
    }

    const bool dtr = instance_->ux_slave_class_cdc_acm_data_dtr_state != 0U;
    if (dtr_ && !dtr)
    {
        // 主机关了串口:清队列,重连后不会把陈旧数据发出去。
        clear_tx();
    }
    dtr_ = dtr;

    if (in_flight_)
    {
        (void)advance_tx();
    }
    if (zlp_pending_)
    {
        const core::Status status = send_zlp();
        if (status.is_ok() || status.code != core::StatusCode::Busy)
        {
            zlp_pending_ = false;
            advance_head();
        }
    }
    if (!in_flight_ && !zlp_pending_ && tx_count_ > 0U)
    {
        (void)start_tx();
    }

    ULONG received{};
    if (ux_device_class_cdc_acm_read_run(instance_, rx_stage_.data(), rx_stage_.size(),
                                         &received) == UX_STATE_NEXT)
    {
        for (std::size_t index = 0U; index < received; ++index)
        {
            (void)rx_.push(rx_stage_[index]);
        }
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
    if (instance_ == nullptr || slot_ >= MAX_INSTANCES || !dtr_)
    {
        return {StatusCode::NotReady, Source::Pal};
    }
    if (tx_count_ >= TX_SLOTS)
    {
        return {StatusCode::Busy, Source::Pal};
    }

    std::memcpy(tx_stage[slot_][tx_tail_].data(), data, size);
    tx_size_[tx_tail_] = static_cast<std::uint16_t>(size);
    tx_tail_ = static_cast<std::uint8_t>((tx_tail_ + 1U) % TX_SLOTS);
    ++tx_count_;
    if (tx_count_ == 1U && !in_flight_ && !zlp_pending_)
    {
        return start_tx();
    }
    return core::Ok;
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
    auto pump = [this]()
    {
        if (in_flight_)
        {
            (void)advance_tx();
        }
        if (zlp_pending_)
        {
            const core::Status status = send_zlp();
            if (status.is_ok() || status.code != core::StatusCode::Busy)
            {
                zlp_pending_ = false;
                advance_head();
            }
        }
        if (!in_flight_ && !zlp_pending_ && tx_count_ > 0U)
        {
            (void)start_tx();
        }
    };

    // 先等队列排空，避免和异步队列抢同一个 IN 端点。
    while (tx_count_ != 0U)
    {
        pump();
        if ((HAL_GetTick() - start) >= timeout_ms)
        {
            return {StatusCode::Timeout, Source::Pal};
        }
    }

    const core::Status status = write(data, size);
    if (!status.is_ok() || timeout_ms == 0U)
    {
        return status;    // timeout 为 0 表示只提交，不等主机取走
    }

    while (tx_count_ != 0U)
    {
        pump();
        if ((HAL_GetTick() - start) >= timeout_ms)
        {
            return {StatusCode::Timeout, Source::Pal};
        }
    }
    return core::Ok;
}

std::size_t STM32USBCDC::tx_pending() const noexcept
{
    const InterruptMask lock;
    std::size_t pending = 0U;
    for (std::uint8_t index = 0U; index < tx_count_; ++index)
    {
        pending += tx_size_[(tx_head_ + index) % TX_SLOTS];
    }
    return pending;
}

core::Result<std::size_t> STM32USBCDC::read(std::uint8_t *data, std::size_t capacity) noexcept
{
    if (data == nullptr || capacity == 0U)
    {
        return {core::StatusCode::InvalidArgument, core::Source::Pal};
    }
    const InterruptMask lock;
    const auto view = rx_.peek(data, capacity);
    if (view.size == 0U)
    {
        return {core::StatusCode::NotReady, core::Source::Pal};
    }
    rx_.consume_to(view.begin + static_cast<std::uint32_t>(view.size));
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
    const InterruptMask lock;
    return rx_.peek(data, capacity).size;
}

void STM32USBCDC::consume(std::size_t count) noexcept
{
    if (count == 0U)
    {
        return;
    }
    const InterruptMask lock;
    rx_.consume_to(rx_.front_position() + static_cast<std::uint32_t>(count));
}

std::size_t STM32USBCDC::read_available() const noexcept
{
    const InterruptMask lock;
    return rx_.size();
}
}    // namespace unimux::pal::stm32
