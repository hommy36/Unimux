#pragma once
#include "STM32/stm32_series.hpp"

// 系列对应的 HAL 总头。只有使用 HAL 的实现文件包含它,纯 CMSIS 的实现不需要。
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
#endif
