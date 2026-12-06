/**
================================================================================

          ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
          ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
          ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
          ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
          ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
           ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
last update: 2026-12-06
================================================================================
 * @brief unimux 库文件:core/log.cpp
================================================================================
 */
#include "unimux/core/log.hpp"

namespace unimux::core
{
namespace
{
// sink 的存储与 set_log_sink / log_write 同处一个翻译单元:
// 等级为 None 时 log_write 不提供定义,这个 TU 只有被 set_log_sink 引用才会被链接进来。
LogSink &sink_slot() noexcept
{
    static LogSink sink{};
    return sink;
}
}    // namespace

void set_log_sink(LogSink sink) noexcept
{
    sink_slot() = sink;
}

#if UNIMUX_LOG_LEVEL > 0
void log_write(LogLevel level, const char *module, std::string_view text) noexcept
{
    const LogSink &sink = sink_slot();
    if (sink.is_valid())
    {
        sink(level, module, text);
    }
}
#endif
}    // namespace unimux::core
