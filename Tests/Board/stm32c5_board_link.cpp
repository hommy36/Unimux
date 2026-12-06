#include "unimux/pal/platform/platform.hpp"
#include "unimux/pal/platform/stm32/stm32_pin_codec.hpp"
#include "unimux/device/sensor/input/rc.hpp"
#include "mx_hal_def.h"
#include <array>
#include <cstdint>

extern "C" void unimux_stm32c5_board_link_check()
{
    namespace platform = unimux::pal::platform;
    namespace stm32 = unimux::pal::stm32;
    platform::Clock clock;
    platform::GPIO gpio;
    const std::array exti_handles{mx_gpio_default_exti15_gethandle()};
    platform::EXTIPort exti{exti_handles};
    platform::UART uart{*mx_usart1_uart_gethandle(), platform::UARTMode::DMA};
    platform::SPI spi{*mx_spi1_gethandle(), gpio};
    platform::CAN can{*mx_fdcan1_gethandle()};
    platform::PWM pwm{*mx_tim8_gethandle(), HAL_TIM_CHANNEL_1};
    platform::ADC adc{*mx_adc1_gethandle()};
    unimux::device::RC rc{uart, {}};
    std::uint16_t sample{};
    unimux::pal::CANFrame frame{};
    unimux::pal::CANFDFrame fd_frame{};
    std::uint8_t buffer[4]{};
    (void)clock.init();
    (void)exti.attach(stm32::PA15, unimux::pal::Edge::Both, unimux::pal::PinPull::None,
                      unimux::pal::EXTICallback{[](bool) noexcept {}});
    (void)uart.start_rx();
    (void)rc.poll(clock.now());
    // transfer 是 SPIPort 的 protected 方法,端口对外只有 write / read / write_read
    (void)spi.write_read(nullptr,
                         {buffer, sizeof(buffer)},
                         {buffer, sizeof(buffer)},
                         unimux::core::Duration::zero());
    (void)can.start();
    (void)can.send(frame, unimux::core::Duration::zero());
    (void)can.receive();
    (void)can.send(fd_frame, unimux::core::Duration::zero());
    (void)can.receive_fd();
    (void)pwm.set_duty_ratio(0.0f);
    (void)pwm.start();
    (void)pwm.stop();
    (void)adc.read({&sample, 1U}, unimux::core::Duration::zero());

#if defined(UNIMUX_STM32_USB_CDC)
    platform::USBCDC usb;
    UX_SLAVE_CLASS_CDC_ACM cdc{};
    usb.activate(cdc);
    usb.poll();
    (void)usb.write(buffer, sizeof(buffer));
    usb.deactivate(cdc);
#endif
}

#if USE_HAL_I2C_MODULE && USE_HAL_FLASH_PROGRAM_BY_ADDR && USE_HAL_FLASH_ERASE_BY_ADDR
extern "C" void unimux_stm32c5_optional_link_check(hal_i2c_handle_t &bus, hal_flash_handle_t &storage,
                                                  std::uint32_t region, std::size_t length)
{
    namespace platform = unimux::pal::platform;
    platform::I2C i2c{bus, nullptr};
    platform::Flash flash{storage, region, length};
    std::uint8_t data[16]{};
    (void)i2c.write_read(0x50, data, 1U, data + 1, 1U, unimux::core::Duration::zero());
    // Flash 契约是偏移语义:region 起点就是偏移 0,不再传绝对地址
    (void)flash.read(0U, data, sizeof(data));
    (void)flash.erase(0U, length);
    (void)flash.write(0U, data, sizeof(data));
    (void)flash.write_unit();
}
#endif
