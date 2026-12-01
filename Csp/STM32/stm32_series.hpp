#pragma once

// STM32 系列选择:由构建系统定义 UNIMUX_STM32_Hx,实现文件不写死型号。
// CMSIS 设备头由 CubeMX 提供的 include 路径解析,本文件只负责选对系列。
#if defined(UNIMUX_STM32_C5)
#include "stm32c5xx.h"
#elif defined(UNIMUX_STM32_H7)
#include "stm32h7xx.h"
#elif defined(UNIMUX_STM32_H5)
#include "stm32h5xx.h"
#elif defined(UNIMUX_STM32_U5)
#include "stm32u5xx.h"
#elif defined(UNIMUX_STM32_F1)
#include "stm32f1xx.h"
#elif defined(UNIMUX_STM32_F2)
#include "stm32f2xx.h"
#elif defined(UNIMUX_STM32_F3)
#include "stm32f3xx.h"
#elif defined(UNIMUX_STM32_F4)
#include "stm32f4xx.h"
#elif defined(UNIMUX_STM32_F7)
#include "stm32f7xx.h"
#elif defined(UNIMUX_STM32_G4)
#include "stm32g4xx.h"
#elif defined(UNIMUX_STM32_L4)
#include "stm32l4xx.h"
#elif defined(UNIMUX_STM32_L5)
#include "stm32l5xx.h"
#elif defined(UNIMUX_STM32_L1)
#include "stm32l1xx.h"
#else
#error "未选择 STM32 系列:检查 Unimux/CMakeLists.txt 的系列推断或手动定义 UNIMUX_STM32_Hx"
#endif
