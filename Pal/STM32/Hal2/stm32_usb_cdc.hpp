#pragma once
#include "Ports/usb_cdc.hpp"
#include "ux_api.h"
#include "ux_device_class_cdc_acm.h"
#include <array>

namespace unimux::pal::stm32
{
// USBX Device Standalone. Call these methods and the activation hooks from
// the same USB service context.
class Stm32UsbCdc final : public UsbCdcPort
{
public:
    Stm32UsbCdc() = default;
    Stm32UsbCdc(const Stm32UsbCdc &) = delete;
    Stm32UsbCdc &operator=(const Stm32UsbCdc &) = delete;
    void activate(UX_SLAVE_CLASS_CDC_ACM &instance) noexcept;
    void deactivate(const UX_SLAVE_CLASS_CDC_ACM &instance) noexcept;
    void poll() noexcept;
    core::Status write(core::ByteView data, core::Duration timeout) noexcept override;
    std::size_t read(std::uint8_t *data, std::size_t capacity) noexcept override;
    core::RingView peek(std::uint8_t *data, std::size_t capacity) const noexcept override;
    void consume_to(std::uint32_t position) noexcept override;
    std::size_t available() const noexcept override;

private:
    core::Status advance_tx() noexcept;
    UX_SLAVE_CLASS_CDC_ACM *instance_{};
    std::array<UCHAR, 256> tx_stage_{};
    std::array<UCHAR, 64> rx_stage_{};
    ULONG tx_size_{};
    core::RingBuffer<std::uint8_t, 256> rx_{};
};
}    // namespace unimux::pal::stm32
