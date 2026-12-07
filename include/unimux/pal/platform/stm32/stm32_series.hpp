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
 * @file stm32_series.hpp
 * @brief 提供 STM32 系列选择与 DMA 段宏。
 * @date 2026-12-04
 */

/**
 * @namespace unimux::pal::stm32
 * @brief STM32 平台的端口实现。
 * @details HAL1 与 HAL2 两条后端路径共用这一命名空间下的类型名,具体实现由构建宏选择。
 *          系列选择、中断屏蔽、引脚编码与时钟等公共工具也在这里。
 */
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
#elif defined(UNIMUX_STM32_L0)
#include "stm32l0xx.h"
#elif defined(UNIMUX_STM32_G0)
#include "stm32g0xx.h"
#elif defined(UNIMUX_STM32_U0)
#include "stm32u0xx.h"
#elif defined(UNIMUX_STM32_F0)
#include "stm32f0xx.h"
#else
#error "未选择 STM32 系列:检查 Unimux/CMakeLists.txt 的系列推断或手动定义 UNIMUX_STM32_Hx"
#endif

/*
H7/F7 有内核 D-Cache，且 DTCM 无法被 DMA 访问。缓冲区若留在默认段，可能落进 DTCM 导致 DMA 读写失败，
这两个系列要求链接脚本提供 .dma_buffer 段，并放在 DMA 可达的 RAM 区
其余系列既没有 D-Cache 也没有 DTCM 限制,宏展开为空，工程不用改链接脚本
定义在内核 cache 之外的外设 cache(如 U5/H5 的 ICACHE)不影响 DMA，所以也不需要
*/
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
#define UNIMUX_DMA_BUFFER_SECTION __attribute__((section(".dma_buffer")))
#endif
