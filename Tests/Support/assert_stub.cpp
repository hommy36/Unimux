#include "unimux/core/assert.hpp"
#include <cstdio>
#include <cstdlib>

// 主机测试用的 assert_fail 替身。
// Core/assert.cpp 使用 __attribute__((weak)),只由 ARM/GCC 编译;
// 主机侧(MSVC 等)改链接本文件,语义保持一致:打印断言信息后终止进程。
void unimux::core::assert_fail(const char *expr, const char *file, std::uint32_t line) noexcept
{
    std::fprintf(stderr, "assert_fail: %s  (%s:%u)\n", expr, file, static_cast<unsigned>(line));
    std::fflush(stderr);
    std::abort();
}
