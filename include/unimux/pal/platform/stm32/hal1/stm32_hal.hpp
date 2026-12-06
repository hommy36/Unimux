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
 * @brief 提供 STM32 经典 HAL 的系列头文件入口。
================================================================================
 */
#pragma once
#include "unimux/pal/platform/stm32/stm32_series.hpp"

// 系列对应的 HAL 头文件
#if defined(UNIMUX_STM32_H7)
#include "stm32h7xx_hal.h"
#elif defined(UNIMUX_STM32_H5)
#include "stm32h5xx_hal.h"
#elif defined(UNIMUX_STM32_U5)
#include "stm32u5xx_hal.h"
#elif defined(UNIMUX_STM32_F1)
#include "stm32f1xx_hal.h"
#elif defined(UNIMUX_STM32_F2)
#include "stm32f2xx_hal.h"
#elif defined(UNIMUX_STM32_F3)
#include "stm32f3xx_hal.h"
#elif defined(UNIMUX_STM32_F4)
#include "stm32f4xx_hal.h"
#elif defined(UNIMUX_STM32_F7)
#include "stm32f7xx_hal.h"
#elif defined(UNIMUX_STM32_G4)
#include "stm32g4xx_hal.h"
#elif defined(UNIMUX_STM32_L4)
#include "stm32l4xx_hal.h"
#elif defined(UNIMUX_STM32_L5)
#include "stm32l5xx_hal.h"
#elif defined(UNIMUX_STM32_L1)
#include "stm32l1xx_hal.h"
#elif defined(UNIMUX_STM32_L0)
#include "stm32l0xx_hal.h"
#elif defined(UNIMUX_STM32_G0)
#include "stm32g0xx_hal.h"
#elif defined(UNIMUX_STM32_U0)
#include "stm32u0xx_hal.h"
#elif defined(UNIMUX_STM32_F0)
#include "stm32f0xx_hal.h"
#endif
