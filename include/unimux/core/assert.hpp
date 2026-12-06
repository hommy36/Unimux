/**
================================================================================

          ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
          ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
          ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
          ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
          ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
           ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
last update: 2026-11-28
================================================================================
 * @brief 提供断言宏 UNIMUX_ASSERT(expr) 与失败处理入口 assert_fail。
================================================================================
 */
#pragma once
#include <cstdint>

// MSVC 不支持 weak 属性
#if (defined(__GNUC__) || defined(__clang__)) && !defined(_MSC_VER)
#define UNIMUX_ASSERT_WEAK __attribute__((weak))
#else
#define UNIMUX_ASSERT_WEAK
#endif

namespace unimux::core
{
/**
 * @brief 断言失败时调用的函数。默认实现只终止当前执行流，不是安全停机
 * @note 复写该函数来定义断言失败时的行为
 * @warning 只要使用了断言，调用方必须复写该函数保证可以实现安全停机
 */
[[noreturn]] UNIMUX_ASSERT_WEAK void assert_fail(const char *expr, const char *file, std::uint32_t line) noexcept;
}    // namespace unimux::core

/**
 * @brief 断言宏 UNIMUX_ASSERT(expr)
 * @param expr 断言表达式，为 true 时继续执行，为 false 时调用 assert_fail 处理
 */
#define UNIMUX_ASSERT(expr) ((expr) ? (void)0 : ::unimux::core::assert_fail(#expr, __FILE__, static_cast<std::uint32_t>(__LINE__)))
