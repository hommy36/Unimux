#include "STM32/Hal2/stm32_usb_cdc.hpp"
#include "stm32_hal.h"
#include <cstring>

#if !defined(UX_DEVICE_STANDALONE)
#error "UNIMUX_STM32_USBX_CDC requires USBX Device Standalone"
#endif

namespace unimux::csp::stm32
{
void Stm32UsbCdc::activate(UX_SLAVE_CLASS_CDC_ACM &instance) noexcept
{
    instance_ = &instance;
    tx_size_ = 0U;
    rx_.clear();
}

void Stm32UsbCdc::deactivate(const UX_SLAVE_CLASS_CDC_ACM &instance) noexcept
{
    if (instance_ == &instance)
    {
        instance_ = nullptr;
        tx_size_ = 0U;
        rx_.clear();
    }
}

core::Status Stm32UsbCdc::advance_tx() noexcept
{
    using enum core::StatusCode;
    if (!instance_)
        return {NotReady, core::Source::Csp};
    ULONG written{};
    const auto state = ux_device_class_cdc_acm_write_run(instance_, tx_stage_.data(), tx_size_, &written);
    if (state == UX_STATE_WAIT)
        return {Busy, core::Source::Csp};

    const auto expected = tx_size_;
    tx_size_ = 0U;
    // detail 记录 UX 状态码,区分"没轮到"与"写少了"。
    return state == UX_STATE_NEXT && written == expected
               ? core::Ok
               : core::Status{PlatformError, core::Source::Csp,
                              static_cast<std::uint8_t>(state)};
}

void Stm32UsbCdc::poll() noexcept
{
    if (!instance_)
        return;
    if (tx_size_ != 0U)
        (void)advance_tx();

    ULONG received{};
    if (ux_device_class_cdc_acm_read_run(instance_, rx_stage_.data(), rx_stage_.size(), &received) == UX_STATE_NEXT)
    {
        for (std::size_t index = 0; index < received; ++index)
            (void)rx_.push(rx_stage_[index]);
    }
}

core::Status Stm32UsbCdc::write(core::ByteView data, core::Duration timeout) noexcept
{
    using enum core::StatusCode;
    constexpr auto source = core::Source::Csp;
    if (data.empty() || data.size() > tx_stage_.size() || timeout < core::Duration::zero())
        return {InvalidArgument, source};
    if (!instance_ || __get_IPSR() || __get_PRIMASK())
        return {NotReady, source};

    if (tx_size_ && advance_tx().code == Busy)
        return {Busy, source};

    std::memcpy(tx_stage_.data(), data.data(), data.size());
    tx_size_ = static_cast<ULONG>(data.size());
    const auto start = HAL_GetTick();
    for (;;)
    {
        const auto status = advance_tx();
        if (status.code != Busy)
            return status;
        if (std::chrono::milliseconds{HAL_GetTick() - start} >= timeout)
            return {Timeout, source};
    }
}

std::size_t Stm32UsbCdc::read(std::uint8_t *data, std::size_t capacity) noexcept
{
    const auto view = peek(data, capacity);
    consume_to(view.begin + static_cast<std::uint32_t>(view.size));
    return view.size;
}

core::RingView Stm32UsbCdc::peek(std::uint8_t *data, std::size_t capacity) const noexcept
{
    return rx_.peek(data, capacity);
}

void Stm32UsbCdc::consume_to(std::uint32_t position) noexcept
{
    rx_.consume_to(position);
}

std::size_t Stm32UsbCdc::available() const noexcept
{
    return rx_.size();
}
}    // namespace unimux::csp::stm32
