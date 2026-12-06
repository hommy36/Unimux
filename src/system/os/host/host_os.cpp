#include "unimux/system/os/host/host_os.hpp"
#include "unimux/system/os/os.hpp"

#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <mutex>
#include <new>
#include <thread>

// 主机 OS 桩后端:让 System 的运行时零件(看门狗、Runtime)能在主机上验证。
// 时间来自可注入的时钟,等待类调用挂在同一个条件变量上,唤醒不会丢。
namespace
{
// 全部等待者共用一把锁与一个条件变量:时钟推进、信号通知、互斥释放都在同一把锁下发生。
std::mutex g_mutex;
std::condition_variable g_cv;

bool g_manual{false};
unimux::core::TimePoint g_manual_now{};
std::chrono::steady_clock::time_point g_real_origin{std::chrono::steady_clock::now()};

// 累计进入等待的次数,单调递增;测试用它替代 sleep。
std::uint64_t g_block_count{0U};

struct HostSignal
{
    bool pending{false};
};

struct HostMutex
{
    bool locked{false};
};

struct HostTask
{
    bool finished{false};
};

static_assert(sizeof(HostSignal) <= UNIMUX_OS_SEM_STORAGE, "UNIMUX_OS_SEM_STORAGE 太小");
static_assert(sizeof(HostMutex) <= UNIMUX_OS_MUTEX_STORAGE, "UNIMUX_OS_MUTEX_STORAGE 太小");
static_assert(sizeof(HostTask) <= UNIMUX_OS_TASK_STORAGE, "UNIMUX_OS_TASK_STORAGE 太小");

// 任务登记表:定长,不做动态分配。
constexpr std::size_t MAX_HOST_TASKS = 32U;
HostTask *g_tasks[MAX_HOST_TASKS]{};
std::size_t g_task_count{0U};

// 临界区用的独立锁:不与等待机制共用,临界区里误用等待会死锁。
std::mutex g_critical_mutex;

// 调用方必须持有 g_mutex。
unimux::core::TimePoint now_locked() noexcept
{
    if (g_manual)
    {
        return g_manual_now;
    }
    const auto elapsed = std::chrono::steady_clock::now() - g_real_origin;
    return unimux::core::TimePoint{} +
           std::chrono::duration_cast<unimux::core::Duration>(elapsed);
}

// 在 g_mutex 下等待,直到 pred() 成立或时钟越过 deadline。返回 pred() 是否成立。
// 进入等待时累加 g_block_count 并广播,测试据此判断「已经阻塞」。
template <class Pred>
bool wait_until_locked(std::unique_lock<std::mutex> &lock,
                       unimux::core::TimePoint deadline, Pred pred)
{
    ++g_block_count;
    g_cv.notify_all();

    if (g_manual)
    {
        while (!pred() && now_locked() < deadline)
        {
            g_cv.wait(lock);
        }
        return pred();
    }

    const auto remaining = deadline - now_locked();
    const auto real_deadline =
        std::chrono::steady_clock::now() +
        std::chrono::duration_cast<std::chrono::steady_clock::duration>(remaining);
    while (!pred())
    {
        if (g_cv.wait_until(lock, real_deadline) == std::cv_status::timeout)
        {
            break;
        }
    }
    return pred();
}

// 主机后端直接用微秒当 tick:period() 能原样往返,不引入 tick 换算误差。
std::uint32_t to_ticks(unimux::core::Duration duration) noexcept
{
    if (duration <= unimux::core::Duration::zero())
    {
        return 0U;
    }
    const std::int64_t us = duration.count();
    return us > static_cast<std::int64_t>(std::numeric_limits<std::uint32_t>::max())
               ? std::numeric_limits<std::uint32_t>::max()
               : static_cast<std::uint32_t>(us);
}

unimux::core::Duration from_ticks(std::uint32_t ticks) noexcept
{
    return unimux::core::Duration{static_cast<std::int64_t>(ticks)};
}
}    // namespace

namespace unimux::system::host
{
void use_manual_clock(core::TimePoint start) noexcept
{
    std::lock_guard lock(g_mutex);
    g_manual = true;
    g_manual_now = start;
    g_cv.notify_all();
}

void use_real_clock() noexcept
{
    std::lock_guard lock(g_mutex);
    g_manual = false;
    g_real_origin = std::chrono::steady_clock::now();
    g_cv.notify_all();
}

void advance(core::Duration duration) noexcept
{
    std::lock_guard lock(g_mutex);
    if (!g_manual)
    {
        return;
    }
    g_manual_now += duration;
    g_cv.notify_all();
}

core::TimePoint now() noexcept
{
    std::lock_guard lock(g_mutex);
    return now_locked();
}

std::uint64_t block_count() noexcept
{
    std::lock_guard lock(g_mutex);
    return g_block_count;
}

void wait_for_blocked(std::uint64_t target) noexcept
{
    std::unique_lock lock(g_mutex);
    g_cv.wait(lock, [target]
              { return g_block_count >= target; });
}

std::size_t running_tasks() noexcept
{
    std::lock_guard lock(g_mutex);
    std::size_t running = 0U;
    for (std::size_t index = 0U; index < g_task_count; ++index)
    {
        if (!g_tasks[index]->finished)
        {
            ++running;
        }
    }
    return running;
}

void join_all() noexcept
{
    std::unique_lock lock(g_mutex);
    g_cv.wait(lock, []
              {
        for (std::size_t index = 0U; index < g_task_count; ++index)
        {
            if (!g_tasks[index]->finished)
            {
                return false;
            }
        }
        return true;
    });
    g_task_count = 0U;
}
}    // namespace unimux::system::host

namespace unimux::system
{
core::TimePoint now() noexcept
{
    std::lock_guard lock(g_mutex);
    return now_locked();
}

void delay(core::Duration duration) noexcept
{
    std::unique_lock lock(g_mutex);
    const core::TimePoint deadline = now_locked() + duration;
    (void)wait_until_locked(lock, deadline, []
                            { return false; });
}

CriticalSection::CriticalSection() noexcept
{
    g_critical_mutex.lock();
}

CriticalSection::~CriticalSection() noexcept
{
    g_critical_mutex.unlock();
}

Signal::Signal() noexcept
    : handle_{::new (static_cast<void *>(storage_)) HostSignal{}}
{
}

Signal::~Signal() noexcept
{
    if (handle_ != nullptr)
    {
        static_cast<HostSignal *>(handle_)->~HostSignal();
        handle_ = nullptr;
    }
}

void Signal::notify() noexcept
{
    std::lock_guard lock(g_mutex);
    if (handle_ == nullptr)
    {
        return;
    }
    static_cast<HostSignal *>(handle_)->pending = true;
    g_cv.notify_all();
}

void Signal::notify_from_isr() noexcept
{
    // 主机没有中断上下文,与 notify() 同语义。
    notify();
}

bool Signal::wait(core::Duration timeout) noexcept
{
    auto *signal = static_cast<HostSignal *>(handle_);
    if (signal == nullptr)
    {
        return false;
    }
    std::unique_lock lock(g_mutex);
    const core::TimePoint deadline = now_locked() + timeout;
    if (!wait_until_locked(lock, deadline, [signal]
                            { return signal->pending; }))
    {
        return false;
    }
    signal->pending = false;
    return true;
}

void Signal::clear() noexcept
{
    std::lock_guard lock(g_mutex);
    if (handle_ == nullptr)
    {
        return;
    }
    static_cast<HostSignal *>(handle_)->pending = false;
}

Mutex::Mutex() noexcept
    : handle_{::new (static_cast<void *>(storage_)) HostMutex{}}
{
}

Mutex::~Mutex() noexcept
{
    if (handle_ != nullptr)
    {
        static_cast<HostMutex *>(handle_)->~HostMutex();
        handle_ = nullptr;
    }
}

bool Mutex::lock(core::Duration timeout) noexcept
{
    auto *mutex = static_cast<HostMutex *>(handle_);
    if (mutex == nullptr)
    {
        return false;
    }
    std::unique_lock lock(g_mutex);
    const core::TimePoint deadline = now_locked() + timeout;
    if (!wait_until_locked(lock, deadline, [mutex]
                            { return !mutex->locked; }))
    {
        return false;
    }
    mutex->locked = true;
    return true;
}

void Mutex::unlock() noexcept
{
    std::lock_guard lock(g_mutex);
    if (handle_ == nullptr)
    {
        return;
    }
    static_cast<HostMutex *>(handle_)->locked = false;
    g_cv.notify_all();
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

    auto *record = ::new (static_cast<void *>(storage_)) HostTask{};
    {
        std::lock_guard lock(g_mutex);
        if (g_task_count >= MAX_HOST_TASKS)
        {
            return {StatusCode::PlatformError, Source::System};
        }
        g_tasks[g_task_count++] = record;
        handle_ = record;
    }
    // 线程创建失败会直接终止:框架不抛异常,主机后端也不做降级。
    std::thread(&Task::trampoline, this).detach();
    return core::Ok;
}

bool Task::is_started() const noexcept
{
    std::lock_guard lock(g_mutex);
    return handle_ != nullptr;
}

void Task::trampoline(void *context) noexcept
{
    auto *task = static_cast<Task *>(context);
    task->function_();

    std::lock_guard lock(g_mutex);
    if (task->handle_ != nullptr)
    {
        static_cast<HostTask *>(task->handle_)->finished = true;
    }
    task->handle_ = nullptr;
    g_cv.notify_all();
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
        std::this_thread::yield();
        return;
    }

    std::unique_lock lock(g_mutex);
    if (!is_started_)
    {
        last_wake_ = to_ticks(now_locked().time_since_epoch());
        is_started_ = true;
    }
    // 绝对节拍:落后时不追帧,下一次 wait 立刻返回,掉帧交给 TaskMonitor 统计。
    const core::TimePoint next =
        core::TimePoint{} + from_ticks(last_wake_) + from_ticks(period_ticks_);
    last_wake_ = to_ticks(next.time_since_epoch());
    (void)wait_until_locked(lock, next, []
                            { return false; });
}
}    // namespace unimux::system
