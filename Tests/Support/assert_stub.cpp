#include "unimux/core/assert.hpp"
#include <atomic>
#include <cstdio>
#include <cstdlib>

namespace
{
std::atomic<unimux::core::FatalHandler> g_fatal_handler{nullptr};
std::atomic<bool> g_fatal_in_progress{false};
}    // namespace

// 主机测试用的 assert_fail 替身:自带断言处理器,给不链接 unimux_core 的目标用。
// 语义与 core/assert.cpp 一致:打印断言信息后终止进程。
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

void unimux::core::assert_fail(const char *expr, const char *file, std::uint32_t line) noexcept
{
    std::fprintf(stderr, "assert_fail: %s  (%s:%u)\n", expr, file, static_cast<unsigned>(line));
    std::fflush(stderr);
    unimux::core::call_fatal_handler();
    std::abort();
}
