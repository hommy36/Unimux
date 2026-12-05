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
#if defined(UNIMUX_STM32_USBX_CDC)
#include "Platform/STM32/Hal1/stm32_usb_cdc.hpp"
#endif
#include "Platform/STM32/Hal1/stm32_watchdog.hpp"
#include "Platform/STM32/stm32_clock.hpp"

// STM32 经典 HAL 后端:提供具体类型，由板级装配持有实例。
// 与 Hal2 一致:模块没启用就不提供对应别名,应用据此判断能力。
namespace unimux::pal::platform
{
using Clock = stm32::STM32Clock;
using UARTMode = pal::UARTMode;

#if defined(HAL_ADC_MODULE_ENABLED)
using ADC = stm32::STM32ADC;
#endif
#if defined(HAL_FDCAN_MODULE_ENABLED)
using CAN = stm32::STM32FDCAN;
#elif defined(HAL_CAN_MODULE_ENABLED)
using CAN = stm32::STM32BxCAN;
#endif
// 名字叫 EXTI 会和 STM32 设备头的外设基址宏 EXTI 撞名(宏可能在本文件之后才被引入),
// 所以端口别名统一用 EXTIPort,和 CANPort / UARTPort / ADCPort 一致。
#if defined(HAL_EXTI_MODULE_ENABLED)
using EXTIPort = stm32::STM32EXTI;
#endif
#if defined(HAL_FLASH_MODULE_ENABLED)
using Flash = stm32::STM32Flash;
#endif
#if defined(HAL_GPIO_MODULE_ENABLED)
using GPIO = stm32::STM32GPIO;
#endif
#if defined(HAL_I2C_MODULE_ENABLED)
using I2C = stm32::STM32I2C;
#endif
#if defined(HAL_TIM_MODULE_ENABLED)
using PWM = stm32::STM32PWM;
#endif
#if defined(HAL_SPI_MODULE_ENABLED)
using SPI = stm32::STM32SPI;
#endif
#if defined(HAL_UART_MODULE_ENABLED)
using UART = stm32::STM32UART;
#endif
#if defined(UNIMUX_STM32_USBX_CDC)
using USBCDC = stm32::STM32USBCDC;
#endif
}    // namespace unimux::pal::platform
