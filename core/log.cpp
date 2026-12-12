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

// unimux 库文件:core/log.cpp
#include "unimux/core/log.hpp"
#include "unimux/core/latest_value.hpp"

namespace unimux::core
{
namespace
{
// sink 的存储与 set_log_sink / log_write 同处一个翻译单元:
// 用 LatestValue 发布避免并发切换 sink 时撕裂 {invoke_, payload_}。
LatestValue<LogSink> &sink_slot() noexcept
{
    static LatestValue<LogSink> sink{};
    return sink;
}
}    // namespace

void set_log_sink(LogSink sink) noexcept
{
    sink_slot().publish(sink);
}

#if UNIMUX_LOG_LEVEL > 0
void log_write(LogLevel level, const char *module, std::string_view text) noexcept
{
    const LogSink sink = sink_slot().read();
    if (sink.is_valid())
    {
        sink(level, module, text);
    }
}
#endif
}    // namespace unimux::core
