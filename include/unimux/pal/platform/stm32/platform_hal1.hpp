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
 * @file platform_hal1.hpp
 * @brief 提供 STM32 HAL1 后端的平台别名。
 * @date 2026-12-04
 */
#pragma once
#include "unimux/pal/ports/adc.hpp"
#include "unimux/pal/ports/can.hpp"
#include "unimux/pal/ports/clock.hpp"
#include "unimux/pal/ports/exti.hpp"
#include "unimux/pal/ports/flash.hpp"
#include "unimux/pal/ports/gpio.hpp"
#include "unimux/pal/ports/i2c.hpp"
#include "unimux/pal/ports/pwm.hpp"
#include "unimux/pal/ports/spi.hpp"
#include "unimux/pal/ports/uart.hpp"
#include "unimux/pal/platform/stm32/hal1/stm32_adc.hpp"
#include "unimux/pal/platform/stm32/hal1/stm32_bxcan.hpp"
#include "unimux/pal/platform/stm32/hal1/stm32_fdcan.hpp"
#include "unimux/pal/platform/stm32/hal1/stm32_exti.hpp"
#include "unimux/pal/platform/stm32/hal1/stm32_flash.hpp"
#include "unimux/pal/platform/stm32/hal1/stm32_gpio.hpp"
#include "unimux/pal/platform/stm32/hal1/stm32_i2c.hpp"
#include "unimux/pal/platform/stm32/hal1/stm32_pwm.hpp"
#include "unimux/pal/platform/stm32/hal1/stm32_spi.hpp"
#include "unimux/pal/platform/stm32/hal1/stm32_uart.hpp"
#if defined(UNIMUX_STM32_USB_CDC)
#include "unimux/pal/platform/stm32/hal1/stm32_usb_cdc.hpp"
#endif
#include "unimux/pal/platform/stm32/hal1/stm32_timer.hpp"
#include "unimux/pal/platform/stm32/hal1/stm32_watchdog.hpp"
#include "unimux/pal/platform/stm32/stm32_clock.hpp"

// 部分家族的 HAL 设备头把外设基址声明成宏:f0 / f3 / l4 都有
// #define CAN ((CAN_TypeDef *) CAN_BASE)。别名块之前先清掉,否则 platform::CAN
// 在这三族上直接编不过。SPI / UART / FDCAN / I2C 目前没有被证实是宏,一并清掉是
// 便宜保险(它们在某些 HAL 版本里会定义),代价只有几行预处理。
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

/**
 * @namespace unimux::pal::platform
 * @brief 平台后端别名,HAL1 与 HAL2 各自把具体实现绑到统一的名字上。
 * @details 板级装配持有后端对象,构造参数按 HAL1 或 HAL2 各自写;消费方只认这里给出的别名,
 *          换后端不用改上层代码。经典 HAL 后端在模块没启用时不提供对应别名,
 *          应用据此判断能力。
 */
namespace unimux::pal::platform
{
using Clock = stm32::STM32Clock;      ///< 单调时钟
using UARTMode = pal::UARTMode;      ///< 串口搬运方式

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
#if defined(UNIMUX_STM32_USB_CDC)
using USBCDC = stm32::STM32USBCDC;
#endif
#if defined(HAL_IWDG_MODULE_ENABLED)
using Watchdog = stm32::STM32IWDG;    ///< 独立看门狗
#endif
#if defined(HAL_TIM_MODULE_ENABLED)
// Timer 是「周期中断」端口,和 PWM 共用 TIM 外设但语义不同:一个要更新中断,一个要输出波形。
using Timer = stm32::STM32Timer;
#endif
}    // namespace unimux::pal::platform
