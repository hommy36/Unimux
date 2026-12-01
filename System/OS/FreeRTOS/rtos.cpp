#include "OS/os.hpp"

#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"

#include <cstddef>
#include <cstdint>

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
// 向上取整,避免 1 ms 在 100 Hz tick 下被算成 0。
std::uint32_t to_ticks(std::uint32_t ms) noexcept
{
    return static_cast<std::uint32_t>(
        (static_cast<std::uint64_t>(ms) * configTICK_RATE_HZ + 999U) / 1000U);
}

std::uint32_t to_ms(std::uint32_t ticks) noexcept
{
    return static_cast<std::uint32_t>(
        (static_cast<std::uint64_t>(ticks) * 1000U) / configTICK_RATE_HZ);
}
}    // namespace

std::uint32_t now_ms() noexcept
{
    return to_ms(static_cast<std::uint32_t>(xTaskGetTickCount()));
}

void delay_ms(std::uint32_t ms) noexcept
{
    vTaskDelay(to_ticks(ms));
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

bool Signal::wait(std::uint32_t timeout_ms) noexcept
{
    if (handle_ == nullptr)
    {
        return false;
    }
    return xSemaphoreTake(static_cast<SemaphoreHandle_t>(handle_), to_ticks(timeout_ms)) == pdTRUE;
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

bool Mutex::lock(std::uint32_t timeout_ms) noexcept
{
    if (handle_ == nullptr)
    {
        return false;
    }
    return xSemaphoreTake(static_cast<SemaphoreHandle_t>(handle_), to_ticks(timeout_ms)) == pdTRUE;
}

void Mutex::unlock() noexcept
{
    if (handle_ != nullptr)
    {
        (void)xSemaphoreGive(static_cast<SemaphoreHandle_t>(handle_));
    }
}

Lock::Lock(Mutex &mutex, std::uint32_t timeout_ms) noexcept
    : mutex_{mutex}, is_locked_{mutex.lock(timeout_ms)}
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

bool Task::start() noexcept
{
    if (handle_ != nullptr || !function_.is_valid() || stack_ == nullptr || stack_bytes_ == 0U)
    {
        return false;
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
    return handle_ != nullptr;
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

PeriodicTimer::PeriodicTimer(std::uint32_t period_ms) noexcept
    : period_ticks_{to_ticks(period_ms)}
{
}

void PeriodicTimer::set_period(std::uint32_t period_ms) noexcept
{
    period_ticks_ = to_ticks(period_ms);
    is_started_ = false;
}

std::uint32_t PeriodicTimer::period_ms() const noexcept
{
    return to_ms(period_ticks_);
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
