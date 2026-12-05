#include "Platform/platform.hpp"
#include "Platform/STM32/stm32_pin_codec.hpp"
#include "Input/rc.hpp"
#include "mx_hal_def.h"
#include <array>
#include <cstdint>

extern "C" void unimux_stm32c5_board_link_check()
{
    namespace platform = unimux::pal::platform;
    namespace stm32 = unimux::pal::stm32;
    platform::Clock clock;
    platform::Gpio gpio;
    const std::array exti_handles{mx_gpio_default_exti15_gethandle()};
    platform::Exti exti{exti_handles};
    platform::Uart uart{*mx_usart1_uart_gethandle(), platform::UartMode::Dma};
    platform::Spi spi{*mx_spi1_gethandle(), gpio};
    platform::Can can{*mx_fdcan1_gethandle()};
    platform::Pwm pwm{*mx_tim8_gethandle(), HAL_TIM_CHANNEL_1};
    platform::Adc adc{*mx_adc1_gethandle()};
    unimux::device::Rc rc{uart, {}};
    std::uint16_t sample{};
    unimux::pal::CanFrame frame{};
    unimux::pal::CanFdFrame fd_frame{};
    std::uint8_t buffer[4]{};
    (void)clock.init();
    (void)exti.attach(stm32::PA15, unimux::pal::Edge::Both, unimux::pal::PinPull::None,
                      unimux::pal::ExtiCallback{[](void *, bool) noexcept {}, nullptr});
    (void)uart.start_rx();
    (void)rc.poll(clock.now());
    const unimux::pal::SpiSegment segment{buffer, sizeof(buffer), buffer, sizeof(buffer)};
    (void)spi.transfer({unimux::pal::NO_CS, {&segment, 1U}}, unimux::core::Duration::zero());
    (void)can.start();
    (void)can.send(frame, unimux::core::Duration::zero());
    (void)can.receive();
    (void)can.send(fd_frame, unimux::core::Duration::zero());
    (void)can.receive_fd();
    (void)pwm.set_duty_ratio(0.0f);
    (void)pwm.start();
    (void)pwm.stop();
    (void)adc.read({&sample, 1U}, unimux::core::Duration::zero());

#if defined(UNIMUX_STM32_USBX_CDC)
    platform::UsbCdc usb;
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
    platform::I2c i2c{bus, nullptr};
    platform::Flash flash{storage, region, length};
    std::uint8_t data[16]{};
    (void)i2c.write_read(0x50, data, 1U, data + 1, 1U, unimux::core::Duration::zero());
    (void)flash.read(region, data, sizeof(data));
    (void)flash.erase(region, length);
    (void)flash.write(region, data, sizeof(data));
    (void)flash.write_unit();
}
#endif
