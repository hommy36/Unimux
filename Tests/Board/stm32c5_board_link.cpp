#include "Platform/platform.hpp"
#include "STM32/stm32_pin.hpp"
#include "Input/rc.hpp"
#include "mx_hal_def.h"

extern "C" void unimux_stm32c5_board_link_check()
{
    namespace thm = unimux;
    namespace platform = thm::bsp::platform;
    namespace stm32 = thm::bsp::stm32;
    platform::Clock clock;
    platform::Gpio gpio;
    const std::array exti_handles{mx_gpio_default_exti15_gethandle()};
    platform::Exti exti{exti_handles};
    platform::Uart uart{*mx_usart1_uart_gethandle(), platform::UartRxMode::CircularDmaIdle};
    platform::Spi spi{*mx_spi1_gethandle(), gpio};
    platform::Can can{*mx_fdcan1_gethandle()};
    platform::Pwm pwm{*mx_tim8_gethandle(), HAL_TIM_CHANNEL_1};
    platform::Adc adc{*mx_adc1_gethandle()};
    thm::device::Rc rc{uart, {}};
    std::uint16_t sample{};
    thm::bsp::CanFrame frame{};
    (void)clock.init();
    (void)exti.attach(stm32::PA15, thm::bsp::Edge::Both, thm::bsp::PinPull::None, [](void *) {}, nullptr);
    (void)uart.start();
    (void)rc.poll(clock.now());
    (void)spi.transfer({}, 0U);
    (void)can.start();
    (void)can.send(frame, thm::core::Duration::zero());
    (void)can.receive(frame);
    (void)pwm.set_duty_ratio(0.0f);
    (void)pwm.start();
    pwm.stop();
    (void)adc.read(&sample, 1U, 1U);

#if defined(UNIMUX_STM32_USBX_CDC)
    platform::UsbCdc usb;
    UX_SLAVE_CLASS_CDC_ACM cdc{};
    usb.activate(cdc);
    usb.poll();
    (void)usb.write({}, thm::core::Duration::zero());
    usb.deactivate(cdc);
#endif
}

#if USE_HAL_I2C_MODULE && USE_HAL_FLASH_PROGRAM_BY_ADDR && USE_HAL_FLASH_ERASE_BY_ADDR
extern "C" void unimux_stm32c5_optional_link_check(hal_i2c_handle_t &bus, hal_flash_handle_t &storage,
                                                std::uint32_t region, std::size_t length)
{
    namespace platform = unimux::bsp::platform;
    platform::I2c i2c{bus, nullptr};
    platform::Flash flash{storage, region, length};
    std::uint8_t data[16]{};
    (void)i2c.write_read(0x50, data, 1U, data + 1, 1U, 2U);
    (void)flash.read(region, data, sizeof(data));
    (void)flash.erase(region, length);
    (void)flash.write(region, data, sizeof(data));
}
#endif
