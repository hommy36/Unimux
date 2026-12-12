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
 * @brief unimux 库文件:system/os/freertos/task.cpp
================================================================================
 */
#include "unimux/system/os/task.hpp"

#include "FreeRTOS.h"
#include "task.h"

#include <cstdint>
#include <limits>

namespace unimux::system
{
namespace
{
void backend_entry(void *context) noexcept
{
    static_cast<Task *>(context)->trampoline();
    // 入口返回后删除自己;此后不再触碰 context,调用方可以析构 Task。
    vTaskDelete(nullptr);
    for (;;)
    {
    }
}
}    // namespace

namespace task_backend
{
core::Status create(void **handle, void *context, const char *name,
                    std::uint32_t stack_bytes, std::uint32_t priority) noexcept
{
    // task.hpp 的契约是字节;xTaskCreate 收的是 StackType_t 个数,先防 uint32 加法回绕。
    constexpr std::uint32_t word_bytes = static_cast<std::uint32_t>(sizeof(StackType_t));
    const std::uint32_t depth =
        (stack_bytes / word_bytes) + ((stack_bytes % word_bytes) != 0U ? 1U : 0U);
    // xTaskCreate 的深度类型默认是 uint16_t,超出就会被静默截断成更小的栈。
    if (depth > static_cast<std::uint32_t>(std::numeric_limits<configSTACK_DEPTH_TYPE>::max()))
    {
        return {core::StatusCode::OutOfRange, core::Source::System};
    }
    const UBaseType_t task_priority =
        priority < static_cast<std::uint32_t>(configMAX_PRIORITIES)
            ? static_cast<UBaseType_t>(priority)
            : static_cast<UBaseType_t>(configMAX_PRIORITIES - 1);

    TaskHandle_t created = nullptr;
    const BaseType_t result =
        xTaskCreate(&backend_entry, name, depth, context, task_priority, &created);
    if (result != pdPASS)
    {
        // 堆不够是这里唯一会失败的路径;configUSE_MALLOC_FAILED_HOOK 没开时没有别的信号。
        return {core::StatusCode::PlatformError, core::Source::System};
    }
    *handle = created;
    return core::Ok;
}
}    // namespace task_backend
}    // namespace unimux::system
