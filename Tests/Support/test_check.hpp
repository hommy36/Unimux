#pragma once
#include <cstdio>

// 极简检查工具:不引入第三方测试框架,失败时打印文件行号,进程退出码非 0。
namespace thmtest
{
inline int checks = 0;
inline int failures = 0;

inline void report(bool passed, const char *expr, const char *file, int line)
{
    ++checks;
    if (!passed)
    {
        ++failures;
        std::fprintf(stderr, "FAIL %s:%d  %s\n", file, line, expr);
        std::fflush(stderr);
    }
}

inline int summary()
{
    if (failures == 0)
    {
        std::printf("PASS  %d checks\n", checks);
        return 0;
    }
    std::printf("FAILED %d / %d checks\n", failures, checks);
    return 1;
}
}    // namespace thmtest

// 标记当前执行的测试段,断言中断时能定位到哪一组
#define TEST_SECTION(name) (std::fprintf(stderr, "[%s]\n", name), std::fflush(stderr))

#define CHECK(expr) ::thmtest::report(static_cast<bool>(expr), #expr, __FILE__, __LINE__)
#define CHECK_EQ(a, b) ::thmtest::report((a) == (b), #a " == " #b, __FILE__, __LINE__)
