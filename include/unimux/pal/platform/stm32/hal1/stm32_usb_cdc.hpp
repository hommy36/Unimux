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
#pragma once
#include "unimux/pal/ports/uart.hpp"
#include "unimux/pal/platform/stm32/hal1/stm32_hal.hpp"
#include "unimux/core/ring_buffer.hpp"
#include "usbd_cdc.h"
#include <cstddef>
#include <cstdint>

namespace unimux::pal::stm32
{
// USB CDC 虚拟串口。作为 UARTPort 的一个后端,上层和物理串口用同一套接口。
// USB 栈由 CubeMX 初始化,本类只负责收发。
class STM32USBCDC final : public UARTPort
{
public:
    static constexpr std::size_t RX_CAPACITY = 512U;

    static constexpr std::size_t TX_SLOTS = 3U;

    static constexpr std::size_t TX_SLOT_SIZE = 256U;

    // 全速 Bulk 包长。整包结尾要补零长包,否则主机的 read 收不到帧尾。
    static constexpr std::size_t PACKET_SIZE = 64U;

    // USB 句柄由板级持有，生命周期覆盖 USB 外设运行期。
    explicit STM32USBCDC(USBD_HandleTypeDef &handle) noexcept;
    ~STM32USBCDC() override;

    STM32USBCDC(const STM32USBCDC &) = delete;
    STM32USBCDC &operator=(const STM32USBCDC &) = delete;

    core::Status write(const std::uint8_t *data, std::size_t size) noexcept override;
    core::Status write_blocking(const std::uint8_t *data, std::size_t size,
                                core::Duration timeout) noexcept override;
    [[nodiscard]] std::size_t tx_pending() const noexcept override;

    [[nodiscard]] core::Result<std::size_t> read(std::uint8_t *data, std::size_t capacity) noexcept override;
    [[nodiscard]] core::Result<std::size_t> peek(std::uint8_t *data,
                                      std::size_t capacity) const noexcept override;
    void consume(std::size_t count) noexcept override;
    [[nodiscard]] std::size_t read_available() const noexcept override;

    // 主机 DTR 变化。false 表示主机关了串口,后续 write 返回 NotReady。
    void on_control_line_state(bool dtr) noexcept;

    // 接收中断里调用,把 OUT 数据写入环形缓冲。
    void on_receive(const std::uint8_t *data, std::size_t size) noexcept;

    // 发送完成中断里调用,出队并接着启动下一帧。
    void on_transmit_cplt() noexcept;

    // 供 CubeMX 的回调入口使用,按句柄找到实例。
    static void dispatch_receive(USBD_HandleTypeDef *handle, const std::uint8_t *data,
                                 std::size_t size) noexcept;
    static void dispatch_transmit_cplt(USBD_HandleTypeDef *handle) noexcept;
    static void dispatch_control_line_state(USBD_HandleTypeDef *handle, bool dtr) noexcept;

private:
    [[nodiscard]] static STM32USBCDC *find(USBD_HandleTypeDef *handle) noexcept;

    // 把队头一帧交给 USB 栈。
    core::Status start_tx() noexcept;
    core::Status send_packet(std::uint8_t *buffer, std::size_t size) noexcept;
    // 出队一帧,不启动下一帧。
    void advance_head() noexcept;

    USBD_HandleTypeDef &handle_;
    std::uint8_t slot_{0xFFU};
    bool dtr_{false};           // 主机是否打开串口
    bool zlp_pending_{false};   // 队头这一帧还在等零长包收尾

    // 发送队列:任务态写 tx_tail_,完成中断读 tx_head_,读写都在临界区内。
    std::uint8_t tx_head_{0U};
    std::uint8_t tx_tail_{0U};
    std::uint8_t tx_count_{0U};
    std::uint16_t tx_size_[TX_SLOTS]{};

    core::RingBuffer<std::uint8_t, RX_CAPACITY> queue_{};
};
}    // namespace unimux::pal::stm32
