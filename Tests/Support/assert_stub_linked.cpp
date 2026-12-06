#include "unimux/core/assert.hpp"
#include <cstdio>
#include <cstdlib>

// 链接 unimux_core 的主机测试用这份替身。
// src/core/assert.cpp 的 assert_fail 是 weak,而 PE/COFF + ld.bfd 不会把归档里的 weak 定义
// 拉进可执行文件:没有这份强定义,断言触发就是未定义符号,进程直接崩在调用点上。
// 这里只定义 assert_fail,不碰 fatal_handler_slot / set_fatal_handler / call_fatal_handler,
// 那三个由 unimux_core 提供;复写 assert_fail 的应用按约定自己调用 call_fatal_handler()。
void unimux::core::assert_fail(const char *expr, const char *file, std::uint32_t line) noexcept
{
    std::fprintf(stderr, "assert_fail: %s  (%s:%u)\n", expr, file, static_cast<unsigned>(line));
    std::fflush(stderr);
    unimux::core::call_fatal_handler();
    std::abort();
}
