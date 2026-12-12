// ================================================================================
//
//           ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
//           ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
//           ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
//           ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
//           ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
//            ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
//
// ================================================================================

/**
 * @file stm32_usb_cdc.hpp
 * @brief 提供 STM32 HAL2 USB CDC 虚拟串口 端口的接口。
 * @date 2026-12-04
 */
#pragma once
#include "unimux/pal/ports/uart.hpp"
#include "ux_api.h"
#include "ux_device_class_cdc_acm.h"
#include <array>
#include <cstddef>
#include <cstdint>

namespace unimux::pal::stm32
{
/**
 * @brief USBX Device 独立模式下的 USB CDC 虚拟串口
 * @details 作为 UARTPort 的一个后端,收发和物理串口同一套接口。
 * @note 驱动是轮询式的:activate、deactivate、poll 与所有收发调用必须在同一个 USB 服务上下文里执行。
 */
class STM32USBCDC final : public UARTPort
{
public:
    static constexpr std::size_t TX_SLOTS = 3U;           ///< 发送队列槽位数
    static constexpr std::size_t TX_SLOT_SIZE = 256U;     ///< 每个发送槽的字节数
    static constexpr std::size_t PACKET_SIZE = 64U;       ///< 全速 Bulk 包长
    static constexpr std::size_t RX_CAPACITY = 512U;      ///< 接收环形缓冲容量

    STM32USBCDC() = default;
    ~STM32USBCDC() noexcept;
    STM32USBCDC(const STM32USBCDC &) = delete;
    STM32USBCDC &operator=(const STM32USBCDC &) = delete;

    /// USB 服务上下文里调用,接管已激活的 CDC 实例
    void activate(UX_SLAVE_CLASS_CDC_ACM &instance) noexcept;
    /// USB 服务上下文里调用,交还实例并停止收发
    void deactivate(const UX_SLAVE_CLASS_CDC_ACM &instance) noexcept;
    /// 推进在途发送、补零长包并取出新收到的数据,需要周期调用
    void poll() noexcept;

    core::Status write(const std::uint8_t *data, std::size_t size) noexcept override;
    core::Status write_blocking(const std::uint8_t *data, std::size_t size,
                                core::Duration timeout) noexcept override;
    [[nodiscard]] std::size_t tx_pending() const noexcept override;

    [[nodiscard]] core::Result<std::size_t> read(std::uint8_t *data, std::size_t capacity) noexcept override;
    [[nodiscard]] core::Result<std::size_t> peek(std::uint8_t *data,
                                      std::size_t capacity) const noexcept override;
    void consume(std::size_t count) noexcept override;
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
