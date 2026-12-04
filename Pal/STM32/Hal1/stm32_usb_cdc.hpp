#pragma once
#include "Ports/usb_cdc.hpp"
#include "STM32/Hal1/stm32_hal.hpp"
#include "usbd_cdc.h"
#include <cstddef>
#include <cstdint>

namespace unimux::csp::stm32
{
// USB CDC 虚拟串口实现。USB 栈由 CubeMX 初始化,本类只负责收发。
class Stm32UsbCdc final : public UsbCdcPort
{
public:
    static constexpr std::size_t RX_CAPACITY = 512U;
    static constexpr std::size_t TX_CAPACITY = 512U;

    // USB 句柄由板级持有，生命周期覆盖 USB 外设运行期。
    explicit Stm32UsbCdc(USBD_HandleTypeDef &handle) noexcept;
    ~Stm32UsbCdc() override;

    Stm32UsbCdc(const Stm32UsbCdc &) = delete;
    Stm32UsbCdc &operator=(const Stm32UsbCdc &) = delete;

    core::Status write(core::ByteView data, core::Duration timeout) noexcept override;

    std::size_t read(std::uint8_t *data, std::size_t capacity) noexcept override;
    [[nodiscard]] core::RingView peek(std::uint8_t *data,
                                      std::size_t capacity) const noexcept override;
    void consume_to(std::uint32_t position) noexcept override;
    [[nodiscard]] std::size_t available() const noexcept override;

    // 接收中断里调用,把 OUT 数据写入环形缓冲。
    void on_receive(const std::uint8_t *data, std::size_t size) noexcept;

    // 供 CDC_Receive_FS 使用,按句柄找到实例。
    static void dispatch_receive(USBD_HandleTypeDef *handle, const std::uint8_t *data,
                                 std::size_t size) noexcept;

private:
    [[nodiscard]] static Stm32UsbCdc *find(USBD_HandleTypeDef *handle) noexcept;

    USBD_HandleTypeDef &handle_;
    bool is_writing_{false};
    std::uint8_t slot_{0xFFU};
    core::RingBuffer<std::uint8_t, RX_CAPACITY> queue_{};
};
}    // namespace unimux::csp::stm32
