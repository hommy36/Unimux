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
 * @brief unimux 库文件:system/os/freertos/rtos.cpp
================================================================================
 */
#include "unimux/system/os/os.hpp"

#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"

#include <cstddef>
#include <cstdint>
#include <limits>

// 存储尺寸由 CMake 按后端给定,这里在编译期确认放得下。
static_assert(sizeof(StaticSemaphore_t) <= UNIMUX_OS_SEM_STORAGE,
              "UNIMUX_OS_SEM_STORAGE 太小");
static_assert(sizeof(StaticSemaphore_t) <= UNIMUX_OS_MUTEX_STORAGE,
              "UNIMUX_OS_MUTEX_STORAGE 太小");
static_assert(sizeof(StaticTask_t) <= UNIMUX_OS_TASK_STORAGE,
              "UNIMUX_OS_TASK_STORAGE 太小");

namespace unimux::system
{
namespace
{
// Duration(微秒)换算成 tick,向上取整:超时不会提前到期。
// 先把微秒数限制在不会让乘积溢出的范围,结果再钳到 uint32。
std::uint32_t to_ticks(core::Duration duration) noexcept
{
    if (duration <= core::Duration::zero())
    {
        return 0U;
    }
    const std::uint64_t hz = configTICK_RATE_HZ;
    const std::uint64_t us = static_cast<std::uint64_t>(duration.count());
    const std::uint64_t safe_us = (std::numeric_limits<std::uint64_t>::max() / hz) - 1U;
    const std::uint64_t ticks =
        ((us > safe_us ? safe_us : us) * hz + 999'999U) / 1'000'000U;
    return ticks > std::numeric_limits<std::uint32_t>::max()
               ? std::numeric_limits<std::uint32_t>::max()
               : static_cast<std::uint32_t>(ticks);
}

core::Duration from_ticks(std::uint32_t ticks) noexcept
{
    return core::Duration{static_cast<std::int64_t>(
        (static_cast<std::uint64_t>(ticks) * 1'000'000U) / configTICK_RATE_HZ)};
}
}    // namespace

core::TimePoint now() noexcept
{
    return core::TimePoint{from_ticks(static_cast<std::uint32_t>(xTaskGetTickCount()))};
}

void delay(core::Duration duration) noexcept
{
    vTaskDelay(to_ticks(duration));
}

std::uint32_t max_task_priority() noexcept
{
    return static_cast<std::uint32_t>(configMAX_PRIORITIES) - 1U;
}

CriticalSection::CriticalSection() noexcept
{
    taskENTER_CRITICAL();
}

CriticalSection::~CriticalSection() noexcept
{
    taskEXIT_CRITICAL();
}

Signal::Signal() noexcept
    : handle_{xSemaphoreCreateBinaryStatic(
          reinterpret_cast<StaticSemaphore_t *>(storage_))}
{
}

Signal::~Signal() noexcept
{
    if (handle_ != nullptr)
    {
        vSemaphoreDelete(static_cast<SemaphoreHandle_t>(handle_));
    }
}

void Signal::notify() noexcept
{
    if (handle_ != nullptr)
    {
        (void)xSemaphoreGive(static_cast<SemaphoreHandle_t>(handle_));
    }
}

void Signal::notify_from_isr() noexcept
{
    if (handle_ == nullptr)
    {
        return;
    }
    BaseType_t is_woken = pdFALSE;
    (void)xSemaphoreGiveFromISR(static_cast<SemaphoreHandle_t>(handle_), &is_woken);
    portYIELD_FROM_ISR(is_woken);
}

bool Signal::wait(core::Duration timeout) noexcept
{
    if (handle_ == nullptr)
    {
        return false;
    }
    return xSemaphoreTake(static_cast<SemaphoreHandle_t>(handle_), to_ticks(timeout)) == pdTRUE;
}

void Signal::clear() noexcept
{
    if (handle_ != nullptr)
    {
        (void)xSemaphoreTake(static_cast<SemaphoreHandle_t>(handle_), 0U);
    }
}

Mutex::Mutex() noexcept
    : handle_{xSemaphoreCreateMutexStatic(
          reinterpret_cast<StaticSemaphore_t *>(storage_))}
{
}

Mutex::~Mutex() noexcept
{
    if (handle_ != nullptr)
    {
        vSemaphoreDelete(static_cast<SemaphoreHandle_t>(handle_));
    }
}

bool Mutex::lock(core::Duration timeout) noexcept
{
    if (handle_ == nullptr)
    {
        return false;
    }
    return xSemaphoreTake(static_cast<SemaphoreHandle_t>(handle_), to_ticks(timeout)) == pdTRUE;
}

void Mutex::unlock() noexcept
{
    if (handle_ != nullptr)
    {
        (void)xSemaphoreGive(static_cast<SemaphoreHandle_t>(handle_));
    }
}

Lock::Lock(Mutex &mutex, core::Duration timeout) noexcept
    : mutex_{mutex}, is_locked_{mutex.lock(timeout)}
{
}

Lock::~Lock() noexcept
{
    if (is_locked_)
    {
        mutex_.unlock();
    }
}

bool Lock::is_locked() const noexcept
{
    return is_locked_;
}

Task::Task(const char *name, TaskFunction function,
           void *stack, std::uint32_t stack_bytes, std::uint32_t priority) noexcept
    : name_{name},
      function_{function},
      stack_{stack},
      stack_bytes_{stack_bytes},
      priority_{priority}
{
}

core::Status Task::start() noexcept
{
    using core::Source;
    using core::StatusCode;

    if (handle_ != nullptr)
    {
        return {StatusCode::Busy, Source::System};
    }
    if (!function_.is_valid() || stack_ == nullptr || stack_bytes_ == 0U)
    {
        return {StatusCode::InvalidArgument, Source::System};
    }

    const std::uint32_t depth =
        (stack_bytes_ + sizeof(StackType_t) - 1U) / sizeof(StackType_t);
    const UBaseType_t priority =
        priority_ < static_cast<std::uint32_t>(configMAX_PRIORITIES)
            ? static_cast<UBaseType_t>(priority_)
            : static_cast<UBaseType_t>(configMAX_PRIORITIES - 1);

    handle_ = xTaskCreateStatic(&Task::trampoline, name_, depth, this, priority,
                                static_cast<StackType_t *>(stack_),
                                reinterpret_cast<StaticTask_t *>(storage_));
    return handle_ != nullptr ? core::Ok : core::Status{StatusCode::PlatformError, Source::System};
}

bool Task::is_started() const noexcept
{
    return handle_ != nullptr;
}

void Task::trampoline(void *context) noexcept
{
    auto *task = static_cast<Task *>(context);
    task->function_();
    // 入口返回后删除自己;先清句柄,避免 is_started() 指向已删除的任务。
    task->handle_ = nullptr;
    vTaskDelete(nullptr);
    for (;;)
    {
    }
}

PeriodicTimer::PeriodicTimer(core::Duration period) noexcept
    : period_ticks_{to_ticks(period)}
{
}

void PeriodicTimer::set_period(core::Duration period) noexcept
{
    period_ticks_ = to_ticks(period);
    is_started_ = false;
}

core::Duration PeriodicTimer::period() const noexcept
{
    return from_ticks(period_ticks_);
}

void PeriodicTimer::wait() noexcept
{
    if (period_ticks_ == 0U)
    {
        taskYIELD();
        return;
    }
    if (!is_started_)
    {
        last_wake_ = static_cast<std::uint32_t>(xTaskGetTickCount());
        is_started_ = true;
    }
    TickType_t last = static_cast<TickType_t>(last_wake_);
    vTaskDelayUntil(&last, static_cast<TickType_t>(period_ticks_));
    last_wake_ = static_cast<std::uint32_t>(last);
}
}    // namespace unimux::system
