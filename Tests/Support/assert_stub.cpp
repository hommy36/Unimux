#include "unimux/core/assert.hpp"
#include <cstdio>
#include <cstdlib>

// 主机测试用的 assert_fail 替身:自带断言处理器,给不链接 unimux_core 的目标用。
// 语义与 core/assert.cpp 一致:打印断言信息后终止进程。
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

void unimux::core::assert_fail(const char *expr, const char *file, std::uint32_t line) noexcept
{
    std::fprintf(stderr, "assert_fail: %s  (%s:%u)\n", expr, file, static_cast<unsigned>(line));
    std::fflush(stderr);
    unimux::core::call_fatal_handler();
    std::abort();
}
