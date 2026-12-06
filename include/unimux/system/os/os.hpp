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
 * @brief 绑成 Core 的 EventHook,供 Ports / 板级装配接线
================================================================================
 */
#pragma once
#include "unimux/core/callback.hpp"
#include "unimux/core/event_hook.hpp"
#include "unimux/core/lockable.hpp"
#include "unimux/core/status.hpp"
#include "unimux/core/time.hpp"
#include <cstddef>
#include <cstdint>

// 操作系统适配层的公共接口。这里不出现任何 RTOS 类型,
// 每类对象的内部存储由构建宏给出,后端实现只在自己的 .cpp 里接触 OS。
//
// 语义约定(所有后端必须一致):
//   - 超时与周期用 core::Duration(微秒),换算成 tick 一律向上取整
//   - now() 返回 core::TimePoint,delay() 接受 core::Duration,与 Pal/System 共用同一时间基
//   - now() 必须单调不回绕:后端只有 32 位计数时自己扩展成 64 位(1 kHz 下原始计数
//     49.7 天回绕),扩展要求调用间隔小于一个回绕周期
//   - tick 换算是后端私事
//   - 任务栈以字节计
//   - 优先级数值越大越紧急
//   - 生命周期与所有权:全部静态分配,调用方保证对象活过使用期

#if !defined(UNIMUX_OS_SEM_STORAGE) || !defined(UNIMUX_OS_MUTEX_STORAGE) || \
    !defined(UNIMUX_OS_TASK_STORAGE)
#error "未配置 OS 后端存储尺寸:定义 UNIMUX_OS_SEM_STORAGE / MUTEX / TASK"
#endif

namespace unimux::system
{
using TaskFunction = core::Callback<>;

[[nodiscard]] core::TimePoint now() noexcept;
void delay(core::Duration duration) noexcept;

// 后端允许的最大任务优先级,数值越大越紧急。
// 超出的优先级会被后端钳位,所以需要保证优先级关系的调用方必须先按这个上限校验。
[[nodiscard]] std::uint32_t max_task_priority() noexcept;

// 任务级临界区。后端自行决定屏蔽范围,但必须能同时覆盖任务和普通中断
// 对同一份数据的访问。
class CriticalSection
{
public:
    CriticalSection() noexcept;
    ~CriticalSection() noexcept;

    CriticalSection(const CriticalSection &) = delete;
    CriticalSection &operator=(const CriticalSection &) = delete;
};

// 二值信号:异步完成回调用 notify_from_isr 唤醒任务。
class Signal
{
public:
    Signal() noexcept;
    ~Signal() noexcept;

    Signal(const Signal &) = delete;
    Signal &operator=(const Signal &) = delete;

    void notify() noexcept;
    void notify_from_isr() noexcept;

    // 返回 false 表示超时。timeout 为 0 表示不等待。
    bool wait(core::Duration timeout) noexcept;

    // 丢弃尚未消费的通知。
    void clear() noexcept;

    /**
     * @brief 绑成 Core 的 EventHook,供 Ports / 板级装配接线
     * @note RTOS-only:裸机请用 core::EventFlag。
     * @return core::EventHook 指向本对象的钩子
     */
    [[nodiscard]] core::EventHook hook() noexcept
    {
        return core::EventHook{&Signal::on_event, this};
    }

private:
    static void on_event(void *context, bool in_isr) noexcept
    {
        auto *self = static_cast<Signal *>(context);
        if (in_isr)
        {
            self->notify_from_isr();
        }
        else
        {
            self->notify();
        }
    }

    alignas(std::max_align_t) std::byte storage_[UNIMUX_OS_SEM_STORAGE]{};
    void *handle_{nullptr};
};

// 非递归互斥量。实现 core::Lockable,任务侧和板级装配都能用同一套 LockGuard 串行化。
class Mutex : public core::Lockable
{
public:
    Mutex() noexcept;
    ~Mutex() noexcept;

    Mutex(const Mutex &) = delete;
    Mutex &operator=(const Mutex &) = delete;

    bool lock(core::Duration timeout) noexcept override;
    void unlock() noexcept override;

private:
    alignas(std::max_align_t) std::byte storage_[UNIMUX_OS_MUTEX_STORAGE]{};
    void *handle_{nullptr};
};

// RAII 加锁,构造失败时 is_locked() 为 false。
class Lock
{
public:
    Lock(Mutex &mutex, core::Duration timeout) noexcept;
    ~Lock() noexcept;

    Lock(const Lock &) = delete;
    Lock &operator=(const Lock &) = delete;

    [[nodiscard]] bool is_locked() const noexcept;

private:
    Mutex &mutex_;
    bool is_locked_{false};
};

// 静态分配任务。栈和控制块的生命周期必须覆盖任务本身。
class Task
{
public:
    // stack 是栈区起始地址,stack_bytes 是栈字节数。
    // priority 越大越紧急;上限由 max_task_priority() 给出,超出时后端钳位兜底,
    // 调用方应先按上限校验,不要依赖钳位。
    Task(const char *name, TaskFunction function,
         void *stack, std::uint32_t stack_bytes, std::uint32_t priority) noexcept;

    Task(const Task &) = delete;
    Task &operator=(const Task &) = delete;

    // 已启动返回 Busy;入口、栈或栈长非法返回 InvalidArgument;后端建任务失败返回 PlatformError。
    [[nodiscard]] core::Status start() noexcept;
    [[nodiscard]] bool is_started() const noexcept;

private:
    static void trampoline(void *context) noexcept;

    const char *name_;
    TaskFunction function_;
    void *stack_;
    std::uint32_t stack_bytes_;
    std::uint32_t priority_;
    alignas(std::max_align_t) std::byte storage_[UNIMUX_OS_TASK_STORAGE]{};
    void *handle_{nullptr};
};

// 固定周期等待:首次 wait 建立基准,之后按绝对节拍推进,不累积漂移。
class PeriodicTimer
{
public:
    explicit PeriodicTimer(core::Duration period) noexcept;

    void set_period(core::Duration period) noexcept;
    [[nodiscard]] core::Duration period() const noexcept;

    // 阻塞到下一个节拍。周期为 0 时只让出 CPU。
    void wait() noexcept;

private:
    std::uint32_t period_ticks_;
    std::uint32_t last_wake_{0U};
    bool is_started_{false};
};
}    // namespace unimux::system
