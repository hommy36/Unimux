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

// 提供失败处理入口 assert_fail。
#include "unimux/core/assert.hpp"
#include <cstdlib>

// 处理器槽位:头文件只声明,定义由 assert_fail 的实现文件提供
unimux::core::FatalHandler &unimux::core::detail::fatal_handler_slot() noexcept
{
    static unimux::core::FatalHandler handler{nullptr};
    return handler;
}

void unimux::core::set_fatal_handler(unimux::core::FatalHandler handler) noexcept
{
    unimux::core::detail::fatal_handler_slot() = handler;
}

void unimux::core::call_fatal_handler() noexcept
{
    if (const unimux::core::FatalHandler handler = unimux::core::detail::fatal_handler_slot();
        handler != nullptr)
    {
        handler();
    }
}

UNIMUX_ASSERT_WEAK void unimux::core::assert_fail(const char *expr, const char *file, std::uint32_t line) noexcept
{
    (void)expr;
    (void)file;
    (void)line;
    unimux::core::call_fatal_handler();
    std::abort();
}
