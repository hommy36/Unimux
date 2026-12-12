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
    static_assert(sizeof(TickType_t) == sizeof(std::uint32_t),
                  "FreeRTOS 后端要求 32 位 TickType_t");
    if (duration <= core::Duration::zero())
    {
        return 0U;
    }
    const std::uint64_t hz = configTICK_RATE_HZ;
    const std::uint64_t us = static_cast<std::uint64_t>(duration.count());
    const std::uint64_t safe_us = (std::numeric_limits<std::uint64_t>::max() - 999'999U) / hz;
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

// 64 位 tick 换算成微秒。先取整秒再换算余数,避免 ticks * 1e6 在 64 位里溢出。
core::Duration from_ticks64(std::uint64_t ticks) noexcept
{
    const std::uint64_t hz = configTICK_RATE_HZ;
    const std::uint64_t seconds = ticks / hz;
    const std::uint64_t remainder = ticks % hz;
    return core::Duration{static_cast<std::int64_t>(
        seconds * 1'000'000U + remainder * 1'000'000U / hz)};
}

// 32 位 tick 在 1 kHz 下 49.7 天回绕,直接用会让时间基跳回 0,所有超时判断失效。
// 本版本(V10.3.1)没有 xTaskGetTickCount64(),这里自己把计数扩展成 64 位:
// 读计数、比较、写回三步必须互斥,否则两个调用者会重复计或漏计一次回绕。
// 用 portSET_INTERRUPT_MASK_FROM_ISR() 而不是 taskENTER_CRITICAL():后者在中断里
// 不安全,而 now() 允许在中断里被调用。Cortex-M 上 TickType_t 是 32 位,读计数本身
// 是原子的,掩码只为保护这三步。
// 扩展要求调用间隔小于一个回绕周期:至少每 49.7 天要有一次 now()。
std::uint32_t last_ticks_{0U};
std::uint32_t wrap_count_{0U};

std::uint64_t total_ticks() noexcept
{
    const auto saved = portSET_INTERRUPT_MASK_FROM_ISR();
    const std::uint32_t ticks = static_cast<std::uint32_t>(xTaskGetTickCountFromISR());
    if (ticks < last_ticks_)
    {
        ++wrap_count_;
    }
    last_ticks_ = ticks;
    const std::uint64_t total = (static_cast<std::uint64_t>(wrap_count_) << 32U) | ticks;
    portCLEAR_INTERRUPT_MASK_FROM_ISR(saved);
    return total;
}
}    // namespace

core::TimePoint now() noexcept
{
    return core::TimePoint{from_ticks64(total_ticks())};
}

void os_delay(core::Duration duration) noexcept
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

namespace
{
// 延迟初始化静态信号量/互斥量:避免全局静态对象在 vTaskStartScheduler() 之前构造时
// 调用 FreeRTOS API 触发 taskENTER_CRITICAL(),导致 BASEPRI 在 main() 阶段锁死中断。
// 使用 portSET_INTERRUPT_MASK_FROM_ISR 恢复原屏蔽状态,即使在调度器启动前显式初始化也不会泄漏 BASEPRI。
void ensure_signal_handle(void *&handle, std::byte *storage) noexcept
{
    if (handle != nullptr)
    {
        return;
    }
    const auto saved = portSET_INTERRUPT_MASK_FROM_ISR();
    if (handle == nullptr)
    {
        handle = xSemaphoreCreateBinaryStatic(reinterpret_cast<StaticSemaphore_t *>(storage));
    }
    portCLEAR_INTERRUPT_MASK_FROM_ISR(saved);
}

void ensure_mutex_handle(void *&handle, std::byte *storage) noexcept
{
    if (handle != nullptr)
    {
        return;
    }
    const auto saved = portSET_INTERRUPT_MASK_FROM_ISR();
    if (handle == nullptr)
    {
        handle = xSemaphoreCreateMutexStatic(reinterpret_cast<StaticSemaphore_t *>(storage));
    }
    portCLEAR_INTERRUPT_MASK_FROM_ISR(saved);
}
}    // namespace

Signal::Signal() noexcept : handle_{nullptr}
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
    ensure_signal_handle(handle_, storage_);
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
    ensure_signal_handle(handle_, storage_);
    if (handle_ == nullptr)
    {
        return false;
    }
    return xSemaphoreTake(static_cast<SemaphoreHandle_t>(handle_), to_ticks(timeout)) == pdTRUE;
}

void Signal::clear() noexcept
{
    ensure_signal_handle(handle_, storage_);
    if (handle_ != nullptr)
    {
        (void)xSemaphoreTake(static_cast<SemaphoreHandle_t>(handle_), 0U);
    }
}

Mutex::Mutex() noexcept : handle_{nullptr}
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
    ensure_mutex_handle(handle_, storage_);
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

StaticTask::StaticTask(const char *name, TaskFunction function,
           void *stack, std::uint32_t stack_bytes, std::uint32_t priority) noexcept
    : name_{name},
      function_{function},
      stack_{stack},
      stack_bytes_{stack_bytes},
      priority_{priority}
{
}

core::Status StaticTask::prepare() noexcept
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

    const std::uint32_t depth = stack_bytes_ / sizeof(StackType_t);
    if (depth == 0U ||
        (reinterpret_cast<std::uintptr_t>(stack_) % alignof(StackType_t)) != 0U)
    {
        return {StatusCode::InvalidArgument, Source::System};
    }
    const UBaseType_t priority =
        priority_ < static_cast<std::uint32_t>(configMAX_PRIORITIES)
            ? static_cast<UBaseType_t>(priority_)
            : static_cast<UBaseType_t>(configMAX_PRIORITIES - 1);

    // 调度器未启动时暂停调度器再挂起最高优先级任务,会让 pxCurrentTCB 仍指向该任务,
    // 随后的 vTaskResume 会将它误判为当前任务并跳过恢复。
    const bool scheduler_not_started =
        xTaskGetSchedulerState() == taskSCHEDULER_NOT_STARTED;
    if (!scheduler_not_started)
    {
        vTaskSuspendAll();
    }
    handle_ = xTaskCreateStatic(&StaticTask::trampoline, name_, depth, this, priority,
                                static_cast<StackType_t *>(stack_),
                                reinterpret_cast<StaticTask_t *>(storage_));
    if (handle_ != nullptr)
    {
        vTaskSuspend(static_cast<TaskHandle_t>(handle_));
        prepared_ = true;
    }
    if (!scheduler_not_started)
    {
        (void)xTaskResumeAll();
    }
    return handle_ != nullptr ? core::Ok : core::Status{StatusCode::PlatformError, Source::System};
}

void StaticTask::resume() noexcept
{
    if (handle_ == nullptr || !prepared_)
    {
        return;
    }
    prepared_ = false;
    vTaskResume(static_cast<TaskHandle_t>(handle_));
}

void StaticTask::cancel() noexcept
{
    if (handle_ == nullptr || !prepared_)
    {
        return;
    }
    const bool scheduler_not_started =
        xTaskGetSchedulerState() == taskSCHEDULER_NOT_STARTED;
    if (!scheduler_not_started)
    {
        vTaskSuspendAll();
    }
    vTaskDelete(static_cast<TaskHandle_t>(handle_));
    handle_ = nullptr;
    prepared_ = false;
    if (!scheduler_not_started)
    {
        (void)xTaskResumeAll();
    }
}

core::Status StaticTask::start() noexcept
{
    const core::Status status = prepare();
    if (status.is_ok())
    {
        resume();
    }
    return status;
}

bool StaticTask::is_started() const noexcept
{
    return handle_ != nullptr;
}

void StaticTask::trampoline(void *context) noexcept
{
    auto *task = static_cast<StaticTask *>(context);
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
    return from_ticks(static_cast<std::uint32_t>(period_ticks_));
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
    const TickType_t period = static_cast<TickType_t>(period_ticks_);
    if (period == 0U)
    {
        taskYIELD();
        return;
    }
    TickType_t last = static_cast<TickType_t>(last_wake_);
    const TickType_t elapsed = static_cast<TickType_t>(xTaskGetTickCount() - last);
    if (elapsed >= period)
    {
        last += static_cast<TickType_t>(elapsed / period) * period;
    }
    vTaskDelayUntil(&last, period);
    last_wake_ = static_cast<std::uint32_t>(last);
}
}    // namespace unimux::system
