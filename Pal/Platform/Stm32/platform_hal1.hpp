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
 * @brief 提供 STM32 HAL1 后端的平台别名。
================================================================================
 */
#pragma once
#include "Ports/adc.hpp"
#include "Ports/can.hpp"
#include "Ports/clock.hpp"
#include "Ports/exti.hpp"
#include "Ports/flash.hpp"
#include "Ports/gpio.hpp"
#include "Ports/i2c.hpp"
#include "Ports/pwm.hpp"
#include "Ports/spi.hpp"
#include "Ports/uart.hpp"
#include "Platform/STM32/Hal1/stm32_adc.hpp"
#include "Platform/STM32/Hal1/stm32_bxcan.hpp"
#include "Platform/STM32/Hal1/stm32_fdcan.hpp"
#include "Platform/STM32/Hal1/stm32_exti.hpp"
#include "Platform/STM32/Hal1/stm32_flash.hpp"
#include "Platform/STM32/Hal1/stm32_gpio.hpp"
#include "Platform/STM32/Hal1/stm32_i2c.hpp"
#include "Platform/STM32/Hal1/stm32_pwm.hpp"
#include "Platform/STM32/Hal1/stm32_spi.hpp"
#include "Platform/STM32/Hal1/stm32_uart.hpp"
#include "Platform/STM32/Hal1/stm32_usb_cdc.hpp"
#include "Platform/STM32/stm32_clock.hpp"

// STM32 经典 HAL 后端:提供具体类型，由板级装配持有实例。
// 与 Hal2 一致:模块没启用就不提供对应别名,应用据此判断能力。
namespace unimux::pal::platform
{
using Clock = stm32::Stm32Clock;
using UartMode = pal::UartMode;

#if defined(HAL_ADC_MODULE_ENABLED)
using Adc = stm32::Stm32Adc;
#endif
#if defined(HAL_FDCAN_MODULE_ENABLED)
using Can = stm32::Stm32Fdcan;
#elif defined(HAL_CAN_MODULE_ENABLED)
using Can = stm32::Stm32BxCan;
#endif
#if defined(HAL_EXTI_MODULE_ENABLED)
using Exti = stm32::Stm32Exti;
#endif
#if defined(HAL_FLASH_MODULE_ENABLED)
using Flash = stm32::Stm32Flash;
#endif
#if defined(HAL_GPIO_MODULE_ENABLED)
using Gpio = stm32::Stm32Gpio;
#endif
#if defined(HAL_I2C_MODULE_ENABLED)
using I2c = stm32::Stm32I2c;
#endif
#if defined(HAL_TIM_MODULE_ENABLED)
using Pwm = stm32::Stm32Pwm;
#endif
#if defined(HAL_SPI_MODULE_ENABLED)
using Spi = stm32::Stm32Spi;
#endif
#if defined(HAL_UART_MODULE_ENABLED)
using Uart = stm32::Stm32Uart;
#endif
#if defined(HAL_PCD_MODULE_ENABLED)
using UsbCdc = stm32::Stm32UsbCdc;
#endif
}    // namespace unimux::pal::platform
