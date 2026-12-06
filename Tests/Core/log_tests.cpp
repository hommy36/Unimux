// 日志:编译期等级门控与 sink 分发。
#include "unimux/core/log.hpp"
#include "test_check.hpp"

#include <string_view>

using namespace unimux::core;

namespace
{
struct LogRecord
{
    LogLevel level{LogLevel::None};
    const char *module{nullptr};
    std::string_view text{};
    int count{0};
};

LogRecord g_record;
}    // namespace

int main()
{
    TEST_SECTION("log_sink");
    g_record = LogRecord{};
    set_log_sink([](LogLevel level, const char *module, std::string_view text)
                 {
                     g_record.level = level;
                     g_record.module = module;
                     g_record.text = text;
                     ++g_record.count;
                 });

    UNIMUX_LOG(LogLevel::Error, "core", "boom");
    CHECK_EQ(g_record.count, 1);
    CHECK(g_record.level == LogLevel::Error);
    CHECK(std::string_view{g_record.module} == "core");
    CHECK(g_record.text == "boom");

    TEST_SECTION("log_level_gate");
    // 默认等级是 Info:Debug 与 Trace 在编译期被整条去掉,不产生调用
    UNIMUX_LOG(LogLevel::Debug, "core", "debug");
    UNIMUX_LOG(LogLevel::Trace, "core", "trace");
    CHECK_EQ(g_record.count, 1);

    UNIMUX_LOG(LogLevel::Warn, "core", "warn");
    UNIMUX_LOG(LogLevel::Info, "core", "info");
    CHECK_EQ(g_record.count, 3);
    CHECK(g_record.level == LogLevel::Info);

    TEST_SECTION("log_unbind");
    set_log_sink(nullptr);
    UNIMUX_LOG(LogLevel::Error, "core", "ignored");
    CHECK_EQ(g_record.count, 3);

    return thmtest::summary();
}
