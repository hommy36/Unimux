/**
================================================================================

          ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
          ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
          ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
          ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
          ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
           ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
last update: 2026-12-08
================================================================================
 * @brief unimux 库文件:system/os/host/task.cpp
================================================================================
 */
#include "unimux/system/os/task.hpp"
#include "unimux/system/os/host/host_os.hpp"

#include <atomic>
#include <thread>

namespace unimux::system
{
namespace
{
std::atomic<bool> g_fail_next_create{false};
}    // namespace

namespace task_backend
{
core::Status create(void **handle, void *context, const char *name,
                    std::uint32_t stack_bytes, std::uint32_t priority) noexcept
{
    // 主机后端不调度优先级,栈由线程库分配:这三个参数只为与其它后端保持接口一致。
    (void)name;
    (void)stack_bytes;
    (void)priority;

    if (g_fail_next_create.exchange(false))
    {
        return {core::StatusCode::PlatformError, core::Source::System};
    }

    // 线程创建失败会抛 std::system_error:框架不抛异常,主机后端也不做降级。
    // 可注入的失败走 host::fail_next_task_create(),让 PlatformError 分支能在主机上测到。
    std::thread([context]
                {
        static_cast<Task *>(context)->trampoline();
    }).detach();
    *handle = context;
    return core::Ok;
}
}    // namespace task_backend

namespace host
{
void fail_next_task_create(bool enable) noexcept
{
    g_fail_next_create.store(enable);
}
}    // namespace host
}    // namespace unimux::system
