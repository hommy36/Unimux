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
 * @file assert.hpp
 * @brief 提供断言宏 UNIMUX_ASSERT(expr) 与失败处理入口 assert_fail。
 * @date 2026-11-28
 */
#pragma once
#include <cstdint>

// 弱符号是 GCC/Clang 扩展,其他工具链没有等价物。
// 允许构建系统预先定义 UNIMUX_ASSERT_WEAK 覆盖默认值:
// PE/COFF + ld.bfd 不会把 weak 定义链接进可执行文件,提供 assert_fail 的那份翻译单元
// 需要用空定义拿到强符号,否则调用点是未定义符号。
#if !defined(UNIMUX_ASSERT_WEAK)
#if defined(__GNUC__) || defined(__clang__)
/// assert_fail 的弱符号标记：应用可以复写该函数
#define UNIMUX_ASSERT_WEAK __attribute__((weak))
#else
/// assert_fail 的弱符号标记：应用可以复写该函数
#define UNIMUX_ASSERT_WEAK
#endif
#endif

namespace unimux::core
{
/**
 * @brief 断言失败时调用的函数。默认实现只终止当前执行流，不是安全停机
 * @note 复写该函数来定义断言失败时的行为。弱符号属性仅加在 core/assert.cpp 的默认定义上，
 *       用户复写定义自然成为强符号，不受链接顺序影响。
 * @warning 只要使用了断言，调用方必须复写该函数保证可以实现安全停机
 */
[[noreturn]] void assert_fail(const char *expr, const char *file, std::uint32_t line) noexcept;

/**
 * @brief 断言失败时的附加处理,在 assert_fail 终止进程之前调用
 * @note 框架提供的 assert_fail 实现会调用它;应用若复写 assert_fail,需要自己调用 call_fatal_handler()
 */
using FatalHandler = void (*)() noexcept;

namespace detail
{
// 存储与下面两个函数都由 assert_fail 的实现文件提供:框架的 core/assert.cpp 与
// 主机测试的 Tests/Support/assert_stub.cpp 各有一份,一个程序里只会有一份定义。
// 不做成头文件内联:inline 函数或 inline 变量会在多个翻译单元里各出一份 COMDAT,
// 与 assert_fail 的 weak 符号组合后,链接器会丢掉 assert_fail 的定义。
/**
 * @brief 断言失败处理器的存储槽位
 * @return 处理器引用
 */
FatalHandler &fatal_handler_slot() noexcept;
}    // namespace detail

/**
 * @brief 绑定断言失败处理器;传 nullptr 即解绑
 * @note 定义在 assert_fail 的实现文件里:主机测试链接 Tests/Support/assert_stub.cpp,
 *       不需要 Core/assert.cpp
 * @param handler 断言失败时调用的处理函数,必须 noexcept
 */
void set_fatal_handler(FatalHandler handler) noexcept;

/**
 * @brief 调用已绑定的断言失败处理器;未绑定时什么都不做
 * @note 应用若复写 assert_fail,需要在终止进程之前自己调用它
 */
void call_fatal_handler() noexcept;
}    // namespace unimux::core

/**
 * @brief 断言宏 UNIMUX_ASSERT(expr)
 * @param expr 断言表达式，为 true 时继续执行，为 false 时调用 assert_fail 处理
 */
#define UNIMUX_ASSERT(expr) ((expr) ? (void)0 : ::unimux::core::assert_fail(#expr, __FILE__, static_cast<std::uint32_t>(__LINE__)))
