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
 * @file platform_hal2.hpp
 * @brief 提供 STM32 HAL2 后端的平台别名。
 * @date 2026-12-04
 */
#pragma once
#include "unimux/pal/platform/stm32/hal2/stm32_adc.hpp"
#include "unimux/pal/platform/stm32/hal2/stm32_exti.hpp"
#include "unimux/pal/platform/stm32/hal2/stm32_fdcan.hpp"
#include "unimux/pal/platform/stm32/hal2/stm32_flash.hpp"
#include "unimux/pal/platform/stm32/hal2/stm32_gpio.hpp"
#include "unimux/pal/platform/stm32/hal2/stm32_i2c.hpp"
#include "unimux/pal/platform/stm32/hal2/stm32_pwm.hpp"
#include "unimux/pal/platform/stm32/hal2/stm32_spi.hpp"
#include "unimux/pal/platform/stm32/hal2/stm32_uart.hpp"
#include "unimux/pal/platform/stm32/hal2/stm32_watchdog.hpp"
#include "unimux/pal/platform/stm32/stm32_clock.hpp"
#if defined(UNIMUX_STM32_USB_CDC)
#include "unimux/pal/platform/stm32/hal2/stm32_usb_cdc.hpp"
#endif

// 与 Hal1 同构的宏清理:外设基址宏(某些家族把 CAN 定义成宏)会和下面的 using 撞名。
#ifdef CAN
#undef CAN
#endif
#ifdef SPI
#undef SPI
#endif
#ifdef UART
#undef UART
#endif
#ifdef FDCAN
#undef FDCAN
#endif
#ifdef I2C
#undef I2C
#endif

// STM32 HAL2 后端:与 Hal1 同名同命名空间,模块没启用就不提供对应别名。
namespace unimux::pal::platform
{
using Clock = stm32::STM32Clock;      ///< 单调时钟
using UARTMode = pal::UARTMode;      ///< 串口搬运方式

#if USE_HAL_ADC_MODULE
using ADC = stm32::STM32ADC;
#endif
#if USE_HAL_FDCAN_MODULE
using CAN = stm32::STM32FDCAN;
#endif
// 名字叫 EXTI 会和 STM32 设备头的外设基址宏 EXTI 撞名(宏可能在本文件之后才被引入),
// 所以端口别名统一用 EXTIPort,和 CANPort / UARTPort / ADCPort 一致。
#if USE_HAL_EXTI_MODULE && USE_HAL_GPIO_MODULE && USE_HAL_EXTI_REGISTER_CALLBACKS && USE_HAL_EXTI_USER_DATA
using EXTIPort = stm32::STM32EXTI;
#endif
#if USE_HAL_FLASH_MODULE && USE_HAL_FLASH_PROGRAM_BY_ADDR && USE_HAL_FLASH_ERASE_BY_ADDR
using Flash = stm32::STM32Flash;
#endif
#if USE_HAL_GPIO_MODULE
using GPIO = stm32::STM32GPIO;
#endif
#if USE_HAL_I2C_MODULE
using I2C = stm32::STM32I2C;
#endif
#if USE_HAL_TIM_MODULE
using PWM = stm32::STM32PWM;
#endif
#if USE_HAL_SPI_MODULE
using SPI = stm32::STM32SPI;
#endif
#if USE_HAL_UART_MODULE
using UART = stm32::STM32UART;
#endif
#if defined(UNIMUX_STM32_USB_CDC)
using USBCDC = stm32::STM32USBCDC;
#endif
// 看门狗直接写 IWDG 寄存器(LL 层),不依赖 HAL 的 IWDG 模块开关
using Watchdog = stm32::STM32IWDG;    ///< 独立看门狗
}    // namespace unimux::pal::platform
