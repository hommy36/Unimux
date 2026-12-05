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
 * @brief 提供 STM32 HAL2 USB CDC 虚拟串口 端口的接口。
================================================================================
 */
#pragma once
#include "Ports/uart.hpp"
#include "ux_api.h"
#include "ux_device_class_cdc_acm.h"
#include <array>
#include <cstddef>
#include <cstdint>

namespace unimux::pal::stm32
{
// USBX Device Standalone。作为 UartPort 的一个后端,收发和物理串口同一套接口。
// 驱动是轮询式的:activate/deactivate/poll 和所有收发调用必须在同一个 USB 服务上下文里执行。
class Stm32UsbCdc final : public UartPort
{
public:
    static constexpr std::size_t TX_SLOTS = 3U;
    static constexpr std::size_t TX_SLOT_SIZE = 256U;
    static constexpr std::size_t PACKET_SIZE = 64U;
    static constexpr std::size_t RX_CAPACITY = 512U;

    Stm32UsbCdc() = default;
    Stm32UsbCdc(const Stm32UsbCdc &) = delete;
    Stm32UsbCdc &operator=(const Stm32UsbCdc &) = delete;

    void activate(UX_SLAVE_CLASS_CDC_ACM &instance) noexcept;
    void deactivate(const UX_SLAVE_CLASS_CDC_ACM &instance) noexcept;
    // 推进在途发送、补零长包并取出新收到的数据，需要周期调用。
    void poll() noexcept;

    core::Status write(const std::uint8_t *data, std::size_t size) noexcept override;
    core::Status write_blocking(const std::uint8_t *data, std::size_t size,
                                core::Duration timeout) noexcept override;
    [[nodiscard]] std::size_t tx_pending() const noexcept override;

    [[nodiscard]] core::Result<std::size_t> read(std::uint8_t *data, std::size_t capacity) noexcept override;
    [[nodiscard]] core::RingView peek(std::uint8_t *data,
                                      std::size_t capacity) const noexcept override;
    void consume_to(std::uint32_t position) noexcept override;
    [[nodiscard]] std::size_t read_available() const noexcept override;

private:
    core::Status advance_tx() noexcept;
    core::Status start_tx() noexcept;
    core::Status send_zlp() noexcept;
    void advance_head() noexcept;
    void clear_tx() noexcept;

    UX_SLAVE_CLASS_CDC_ACM *instance_{};
    std::uint8_t slot_{0xFFU};
    bool dtr_{false};

    std::uint8_t tx_head_{0U};
    std::uint8_t tx_tail_{0U};
    std::uint8_t tx_count_{0U};
    bool in_flight_{false};
    bool zlp_pending_{false};
    std::uint16_t tx_size_[TX_SLOTS]{};

    std::array<UCHAR, 64> rx_stage_{};
    core::RingBuffer<std::uint8_t, RX_CAPACITY> rx_{};
};
}    // namespace unimux::pal::stm32
