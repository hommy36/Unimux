/**
================================================================================

          ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ██╗  ██╗   ██╗
          ██║   ██║  ████╗ ██║  ██║  ████╗ ██║  ██║   ██║  ╚██╗██╝
          ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╗██║  ██║   ██║   ╚███╝
          ██║   ██║  ██║ ╚████║  ██║  ██║ ╚████║  ██║   ██║   ██╗██║
          ╚██████╝  ██║ ╚═══╝  ██║  ██║ ╚═══╝  ╚██████╝   ██║██║
           ╚═════╝   ╚═╝       ╚═╝  ╚═╝       ╚═════╝    ╚═══╝
last update: 2026-12-06
================================================================================
 * @brief 为 ARMv6-M(Cortex-M0/M0+)补齐 GCC 退化成调用的 __atomic_* 读改写符号。
 * @details ARMv6-M 没有 LDREX/STREX,GCC 对 std::atomic 的 fetch_add / fetch_or /
 *          exchange / compare_exchange 一律生成 __atomic_* 调用,期望由 libatomic 提供。
 *          本工具链不带 libatomic.a,链接期会直接缺符号。这里用 PRIMASK 临界区实现
 *          同一语义:单核上关中断同时挡住 ISR 与任务切换,临界区隐含全序,因此所有
 *          memory_order 参数都可以忽略。
 * @note 签名必须与 GCC 的内置声明逐字一致。4 字节版本用的是 unsigned int 而不是
 *       std::uint32_t:ARM EABI 上 std::uint32_t 是 unsigned long,与内置声明的
 *       unsigned int 类型不同,写成后者会报 ambiguates built-in declaration。
 * @note 只覆盖 1 字节与 4 字节的读改写,与本库当前实际用到的宽度一致。将来若用到
 *       2 / 8 字节的读改写,链接会明确报缺符号,届时在此补齐,不做静默降级。
 * @note 非 ARMv6-M 目标下本文件不产生任何代码,M3+ 仍由编译器内联。
================================================================================
 */
#include "unimux/pal/platform/stm32/stm32_interrupt.hpp"
#include <cstdint>

#if defined(__ARM_ARCH_6M__)

// 这些符号是 GCC 的编译器 ABI,不是本库的公开接口,必须保持 C 链接名。
// 返回值一律是「操作前的旧值」,与 libatomic 的约定一致。
extern "C"
{

__attribute__((weak, used)) std::uint8_t __atomic_load_1(const volatile void *ptr, int)
{
    const unimux::pal::stm32::InterruptMask mask;
    __DMB();
    const std::uint8_t value = *static_cast<const volatile std::uint8_t *>(ptr);
    __DMB();
    return value;
}

__attribute__((weak, used)) void __atomic_store_1(volatile void *ptr, std::uint8_t val, int)
{
    const unimux::pal::stm32::InterruptMask mask;
    __DMB();
    *static_cast<volatile std::uint8_t *>(ptr) = val;
    __DMB();
}

__attribute__((weak, used)) std::uint8_t __atomic_exchange_1(volatile void *ptr, std::uint8_t val, int)
{
    const unimux::pal::stm32::InterruptMask mask;
    __DMB();
    volatile std::uint8_t *target = static_cast<volatile std::uint8_t *>(ptr);
    const std::uint8_t old = *target;
    *target = val;
    __DMB();
    return old;
}

// GCC libatomic 定长运行时接口为 5 参 ABI(不带 weak 参数),用 __asm__ 避开 6 参内建声明冲突
__attribute__((weak, used)) bool unimux_atomic_compare_exchange_1(
    volatile void *ptr, void *expected, std::uint8_t desired, int, int)
    __asm__("__atomic_compare_exchange_1");

__attribute__((weak, used)) bool unimux_atomic_compare_exchange_1(
    volatile void *ptr, void *expected, std::uint8_t desired, int, int)
{
    const unimux::pal::stm32::InterruptMask mask;
    __DMB();
    volatile std::uint8_t *target = static_cast<volatile std::uint8_t *>(ptr);
    std::uint8_t *want = static_cast<std::uint8_t *>(expected);
    const std::uint8_t old = *target;
    if (old == *want)
    {
        *target = desired;
        __DMB();
        return true;
    }
    // 失败时必须把实际值写回 expected,compare_exchange 的调用方依赖这个结果。
    *want = old;
    __DMB();
    return false;
}

__attribute__((weak, used)) std::uint8_t __atomic_fetch_add_1(volatile void *ptr, std::uint8_t val, int)
{
    const unimux::pal::stm32::InterruptMask mask;
    __DMB();
    volatile std::uint8_t *target = static_cast<volatile std::uint8_t *>(ptr);
    const std::uint8_t old = *target;
    *target = static_cast<std::uint8_t>(old + val);
    __DMB();
    return old;
}

__attribute__((weak, used)) std::uint8_t __atomic_fetch_sub_1(volatile void *ptr, std::uint8_t val, int)
{
    const unimux::pal::stm32::InterruptMask mask;
    __DMB();
    volatile std::uint8_t *target = static_cast<volatile std::uint8_t *>(ptr);
    const std::uint8_t old = *target;
    *target = static_cast<std::uint8_t>(old - val);
    __DMB();
    return old;
}

__attribute__((weak, used)) std::uint8_t __atomic_fetch_and_1(volatile void *ptr, std::uint8_t val, int)
{
    const unimux::pal::stm32::InterruptMask mask;
    __DMB();
    volatile std::uint8_t *target = static_cast<volatile std::uint8_t *>(ptr);
    const std::uint8_t old = *target;
    *target = static_cast<std::uint8_t>(old & val);
    __DMB();
    return old;
}

__attribute__((weak, used)) std::uint8_t __atomic_fetch_or_1(volatile void *ptr, std::uint8_t val, int)
{
    const unimux::pal::stm32::InterruptMask mask;
    __DMB();
    volatile std::uint8_t *target = static_cast<volatile std::uint8_t *>(ptr);
    const std::uint8_t old = *target;
    *target = static_cast<std::uint8_t>(old | val);
    __DMB();
    return old;
}

__attribute__((weak, used)) std::uint8_t __atomic_fetch_xor_1(volatile void *ptr, std::uint8_t val, int)
{
    const unimux::pal::stm32::InterruptMask mask;
    __DMB();
    volatile std::uint8_t *target = static_cast<volatile std::uint8_t *>(ptr);
    const std::uint8_t old = *target;
    *target = static_cast<std::uint8_t>(old ^ val);
    __DMB();
    return old;
}

__attribute__((weak, used)) unsigned int __atomic_load_4(const volatile void *ptr, int)
{
    const unimux::pal::stm32::InterruptMask mask;
    __DMB();
    const unsigned int value = *static_cast<const volatile unsigned int *>(ptr);
    __DMB();
    return value;
}

__attribute__((weak, used)) void __atomic_store_4(volatile void *ptr, unsigned int val, int)
{
    const unimux::pal::stm32::InterruptMask mask;
    __DMB();
    *static_cast<volatile unsigned int *>(ptr) = val;
    __DMB();
}

__attribute__((weak, used)) unsigned int __atomic_exchange_4(volatile void *ptr, unsigned int val, int)
{
    const unimux::pal::stm32::InterruptMask mask;
    __DMB();
    volatile unsigned int *target = static_cast<volatile unsigned int *>(ptr);
    const unsigned int old = *target;
    *target = val;
    __DMB();
    return old;
}

__attribute__((weak, used)) bool unimux_atomic_compare_exchange_4(
    volatile void *ptr, void *expected, unsigned int desired, int, int)
    __asm__("__atomic_compare_exchange_4");

__attribute__((weak, used)) bool unimux_atomic_compare_exchange_4(
    volatile void *ptr, void *expected, unsigned int desired, int, int)
{
    const unimux::pal::stm32::InterruptMask mask;
    __DMB();
    volatile unsigned int *target = static_cast<volatile unsigned int *>(ptr);
    unsigned int *want = static_cast<unsigned int *>(expected);
    const unsigned int old = *target;
    if (old == *want)
    {
        *target = desired;
        __DMB();
        return true;
    }
    *want = old;
    __DMB();
    return false;
}

__attribute__((weak, used)) unsigned int __atomic_fetch_add_4(volatile void *ptr, unsigned int val, int)
{
    const unimux::pal::stm32::InterruptMask mask;
    __DMB();
    volatile unsigned int *target = static_cast<volatile unsigned int *>(ptr);
    const unsigned int old = *target;
    *target = old + val;
    __DMB();
    return old;
}

__attribute__((weak, used)) unsigned int __atomic_fetch_sub_4(volatile void *ptr, unsigned int val, int)
{
    const unimux::pal::stm32::InterruptMask mask;
    __DMB();
    volatile unsigned int *target = static_cast<volatile unsigned int *>(ptr);
    const unsigned int old = *target;
    *target = old - val;
    __DMB();
    return old;
}

__attribute__((weak, used)) unsigned int __atomic_fetch_and_4(volatile void *ptr, unsigned int val, int)
{
    const unimux::pal::stm32::InterruptMask mask;
    __DMB();
    volatile unsigned int *target = static_cast<volatile unsigned int *>(ptr);
    const unsigned int old = *target;
    *target = old & val;
    __DMB();
    return old;
}

__attribute__((weak, used)) unsigned int __atomic_fetch_or_4(volatile void *ptr, unsigned int val, int)
{
    const unimux::pal::stm32::InterruptMask mask;
    __DMB();
    volatile unsigned int *target = static_cast<volatile unsigned int *>(ptr);
    const unsigned int old = *target;
    *target = old | val;
    __DMB();
    return old;
}

__attribute__((weak, used)) unsigned int __atomic_fetch_xor_4(volatile void *ptr, unsigned int val, int)
{
    const unimux::pal::stm32::InterruptMask mask;
    __DMB();
    volatile unsigned int *target = static_cast<volatile unsigned int *>(ptr);
    const unsigned int old = *target;
    *target = old ^ val;
    __DMB();
    return old;
}

}    // extern "C"

#endif    // defined(__ARM_ARCH_6M__)
