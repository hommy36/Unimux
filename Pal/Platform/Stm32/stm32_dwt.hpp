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
 * @brief 为 Cortex-M0/M0+ 补齐 CMSIS 未导出的 DWT 与 CoreDebug 定义。
 * @note core_cm0.h / core_cm0plus.h 里没有 DWT_Type、CoreDebug_Type 和
 *       DWT_CTRL_* 宏,但芯片本身实现了 CYCCNT。这里按 ARMv6-M 的固定地址补齐。
 * @note Cortex-M3 及以上由 CMSIS 提供,本文件不生效。
================================================================================
 */
#pragma once
#include <cstdint>

// 仅在 Cortex-M0/M0+ 内核芯片上生效
#if defined(__ARM_ARCH_6M__)

#ifndef DWT
namespace unimux::pal::stm32::detail
{
/**
 * @brief ARMv6-M 的 DWT 寄存器,这里只用到 CTRL 与 CYCCNT
 */
struct DwtRegisters
{
    volatile std::uint32_t CTRL;
    volatile std::uint32_t CYCCNT;
};
}    // namespace unimux::pal::stm32::detail

#define DWT (reinterpret_cast<unimux::pal::stm32::detail::DwtRegisters *>(0xE0001000UL))
#endif

#ifndef CoreDebug
namespace unimux::pal::stm32::detail
{
/**
 * @brief ARMv6-M 的 CoreDebug 寄存器
 */
struct CoreDebugRegisters
{
    volatile std::uint32_t DHCSR;
    volatile std::uint32_t DCRSR;
    volatile std::uint32_t DCRDR;
    volatile std::uint32_t DEMCR;
};
}    // namespace unimux::pal::stm32::detail

#define CoreDebug (reinterpret_cast<unimux::pal::stm32::detail::CoreDebugRegisters *>(0xE000EDF0UL))
#endif

#ifndef DWT_CTRL_CYCCNTENA_Msk
#define DWT_CTRL_CYCCNTENA_Msk (1UL << 0U)
#endif
#ifndef DWT_CTRL_NOCYCCNT_Msk
#define DWT_CTRL_NOCYCCNT_Msk (1UL << 25U)
#endif
#ifndef CoreDebug_DEMCR_TRCENA_Msk
#define CoreDebug_DEMCR_TRCENA_Msk (1UL << 24U)
#endif

#endif
