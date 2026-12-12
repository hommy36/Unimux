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
#include <atomic>
#include <cstdlib>

namespace
{
std::atomic<unimux::core::FatalHandler> g_fatal_handler{nullptr};
std::atomic<bool> g_fatal_in_progress{false};
}    // namespace

// 保留兼容槽位(已由原子 g_fatal_handler 主导)
unimux::core::FatalHandler &unimux::core::detail::fatal_handler_slot() noexcept
{
    static unimux::core::FatalHandler handler{nullptr};
    return handler;
}

void unimux::core::set_fatal_handler(unimux::core::FatalHandler handler) noexcept
{
    g_fatal_handler.store(handler, std::memory_order_release);
    unimux::core::detail::fatal_handler_slot() = handler;
}

void unimux::core::call_fatal_handler() noexcept
{
    // 防重入:若 fatal handler 自身再次触发断言,不再递归调用以免栈溢出
    if (g_fatal_in_progress.exchange(true, std::memory_order_acq_rel))
    {
        return;
    }
    if (const unimux::core::FatalHandler handler = g_fatal_handler.load(std::memory_order_acquire);
        handler != nullptr)
    {
        handler();
    }
    g_fatal_in_progress.store(false, std::memory_order_release);
}

UNIMUX_ASSERT_WEAK void unimux::core::assert_fail(const char *expr, const char *file, std::uint32_t line) noexcept
{
    (void)expr;
    (void)file;
    (void)line;
    unimux::core::call_fatal_handler();
    std::abort();
}
