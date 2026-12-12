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
 * @file stm32_dcache.hpp
 * @brief 提供 STM32 平台统一的 D-Cache 清理与失效工具。
 * @details 通过 C++20 概念自动适配不同 CMSIS 版本的指针形参签名(void* / uint32_t*),
 *          并在运行期先检查 SCB->CCR 的 D-Cache 使能位。
 */
#pragma once
#include "unimux/pal/platform/stm32/stm32_series.hpp"
#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace unimux::pal::stm32
{
namespace detail
{
template <typename Fn>
concept DCacheAcceptsVoidPtr = std::is_invocable_v<Fn, void *, std::int32_t>;

template <typename Fn>
concept DCacheAcceptsVolatileVoidPtr = std::is_invocable_v<Fn, volatile void *, std::int32_t>;

template <typename Fn>
    requires DCacheAcceptsVoidPtr<Fn>
inline void call_dcache_by_addr(Fn fn, std::uintptr_t aligned_addr, std::int32_t aligned_size) noexcept
{
    fn(reinterpret_cast<void *>(aligned_addr), aligned_size);
}

template <typename Fn>
    requires(!DCacheAcceptsVoidPtr<Fn> && DCacheAcceptsVolatileVoidPtr<Fn>)
inline void call_dcache_by_addr(Fn fn, std::uintptr_t aligned_addr, std::int32_t aligned_size) noexcept
{
    fn(reinterpret_cast<volatile void *>(aligned_addr), aligned_size);
}

template <typename Fn>
    requires(!DCacheAcceptsVoidPtr<Fn> && !DCacheAcceptsVolatileVoidPtr<Fn>)
inline void call_dcache_by_addr(Fn fn, std::uintptr_t aligned_addr, std::int32_t aligned_size) noexcept
{
    fn(reinterpret_cast<std::uint32_t *>(aligned_addr), aligned_size);
}
}    // namespace detail

/**
 * @brief 清理 [addr, addr + size) 覆盖的 D-Cache 缓存行(写回 RAM 供 DMA 读取)
 * @param addr 起始地址
 * @param size 字节数
 */
inline void clean_dcache(const void *addr, std::size_t size) noexcept
{
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
    if (addr == nullptr || size == 0U || (SCB->CCR & SCB_CCR_DC_Msk) == 0U)
    {
        return;
    }
#if defined(__SCB_DCACHE_LINE_SIZE)
    constexpr std::uintptr_t LINE = __SCB_DCACHE_LINE_SIZE;
#else
    constexpr std::uintptr_t LINE = 32U;
#endif
    const auto raw = reinterpret_cast<std::uintptr_t>(addr);
    const std::uintptr_t start = raw & ~(LINE - 1U);
    const std::uintptr_t end = (raw + size + LINE - 1U) & ~(LINE - 1U);
    if (end > start)
    {
        detail::call_dcache_by_addr(&SCB_CleanDCache_by_Addr, start,
                                    static_cast<std::int32_t>(end - start));
    }
#else
    (void)addr;
    (void)size;
#endif
}

/**
 * @brief 失效 [addr, addr + size) 覆盖的 D-Cache 缓存行(丢弃缓存以便 CPU 读取 DMA/Flash 新数据)
 * @param addr 起始地址
 * @param size 字节数
 */
inline void invalidate_dcache(const void *addr, std::size_t size) noexcept
{
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
    if (addr == nullptr || size == 0U || (SCB->CCR & SCB_CCR_DC_Msk) == 0U)
    {
        return;
    }
#if defined(__SCB_DCACHE_LINE_SIZE)
    constexpr std::uintptr_t LINE = __SCB_DCACHE_LINE_SIZE;
#else
    constexpr std::uintptr_t LINE = 32U;
#endif
    const auto raw = reinterpret_cast<std::uintptr_t>(addr);
    const std::uintptr_t start = raw & ~(LINE - 1U);
    const std::uintptr_t end = (raw + size + LINE - 1U) & ~(LINE - 1U);
    if (end > start)
    {
        detail::call_dcache_by_addr(&SCB_InvalidateDCache_by_Addr, start,
                                    static_cast<std::int32_t>(end - start));
    }
#else
    (void)addr;
    (void)size;
#endif
}

/**
 * @brief 按绝对地址失效 [address, address + size) 覆盖的 D-Cache 缓存行
 * @param address 绝对地址
 * @param size 字节数
 */
inline void invalidate_dcache_addr(std::uintptr_t address, std::size_t size) noexcept
{
    invalidate_dcache(reinterpret_cast<const void *>(address), size);
}
}    // namespace unimux::pal::stm32
