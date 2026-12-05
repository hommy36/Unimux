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
 * @brief 提供 STM32 HAL2 后端的平台别名。
================================================================================
 */
#pragma once
#include "Platform/STM32/Hal2/stm32_adc.hpp"
#include "Platform/STM32/Hal2/stm32_exti.hpp"
#include "Platform/STM32/Hal2/stm32_fdcan.hpp"
#include "Platform/STM32/Hal2/stm32_flash.hpp"
#include "Platform/STM32/Hal2/stm32_gpio.hpp"
#include "Platform/STM32/Hal2/stm32_i2c.hpp"
#include "Platform/STM32/Hal2/stm32_pwm.hpp"
#include "Platform/STM32/Hal2/stm32_spi.hpp"
#include "Platform/STM32/Hal2/stm32_uart.hpp"
#include "Platform/STM32/stm32_clock.hpp"
#if defined(UNIMUX_STM32_USBX_CDC)
#include "Platform/STM32/Hal2/stm32_usb_cdc.hpp"
#endif

// STM32 HAL2 后端:与 Hal1 同名同命名空间,模块没启用就不提供对应别名。
namespace unimux::pal::platform
{
using Clock = stm32::Stm32Clock;
using UartMode = pal::UartMode;

#if USE_HAL_ADC_MODULE
using Adc = stm32::Stm32Adc;
#endif
#if USE_HAL_FDCAN_MODULE
using Can = stm32::Stm32Fdcan;
#endif
#if USE_HAL_EXTI_MODULE && USE_HAL_GPIO_MODULE && USE_HAL_EXTI_REGISTER_CALLBACKS && USE_HAL_EXTI_USER_DATA
using Exti = stm32::Stm32Exti;
#endif
#if USE_HAL_FLASH_MODULE && USE_HAL_FLASH_PROGRAM_BY_ADDR && USE_HAL_FLASH_ERASE_BY_ADDR
using Flash = stm32::Stm32Flash;
#endif
#if USE_HAL_GPIO_MODULE
using Gpio = stm32::Stm32Gpio;
#endif
#if USE_HAL_I2C_MODULE
using I2c = stm32::Stm32I2c;
#endif
#if USE_HAL_TIM_MODULE
using Pwm = stm32::Stm32Pwm;
#endif
#if USE_HAL_SPI_MODULE
using Spi = stm32::Stm32Spi;
#endif
#if USE_HAL_UART_MODULE
using Uart = stm32::Stm32Uart;
#endif
#if defined(UNIMUX_STM32_USBX_CDC)
using UsbCdc = stm32::Stm32UsbCdc;
#endif
}    // namespace unimux::pal::platform
