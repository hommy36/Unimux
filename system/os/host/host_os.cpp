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
 * @brief unimux 库文件:system/os/host/host_os.cpp
================================================================================
 */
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
// 等待者(任务与测试临时线程)共用一把锁和一个条件变量:
// 时钟推进、信号通知、互斥释放都在同一把锁下发生。
std::mutex g_mutex;
std::condition_variable g_cv;

// 观察者(wait_for_blocked / wait_until_idle / join_all)单独用一个条件变量:
// 它们只读状态,不该把正在等待的任务惊起来,否则任务之间会互相唤醒、反复重算条件。
std::condition_variable g_observer_cv;

bool g_manual{false};
unimux::core::TimePoint g_manual_now{};
std::chrono::steady_clock::time_point g_real_origin{std::chrono::steady_clock::now()};

// 累计进入等待的次数,单调递增;测试用它替代 sleep。
std::uint64_t g_block_count{0U};

// ---- 任务线程的运行状态,供 wait_until_idle() 精确判定空闲 ----
//
// 「停在条件变量上」和「已经被唤醒、还没抢回锁」在计数上长得一样:条件变量返回之前必须
// 先重新持有 g_mutex。所以另记一个唤醒序号,每次语义唤醒(时钟推进、信号通知、互斥释放)
// 加一;停在条件变量上的任务线程记下自己停靠时的序号,序号变了就说明它有待处理的唤醒。
//
//   g_busy_tasks     正在执行、没停在等待里的任务线程数
//   g_parked_tasks   正停在条件变量上的任务线程数
//   g_stale_parked   其中已经被唤醒、还没恢复的
//
// 空闲 ⟺ g_busy_tasks == 0 且 g_stale_parked == 0。
// 只统计任务线程:测试里临时起的 std::thread 不参与 Runtime 的节拍同步。
thread_local bool t_is_task_thread{false};
thread_local std::uint64_t t_park_seq{0U};
std::size_t g_busy_tasks{0U};
std::size_t g_parked_tasks{0U};
std::size_t g_stale_parked{0U};
std::uint64_t g_wake_seq{0U};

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
    bool released{false};
    bool cancelled{false};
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

// 语义唤醒:时钟推进、信号通知、互斥释放、时钟源切换。
// 此刻停在条件变量上的任务线程全部算作待恢复,直到它们真正抢回锁。
void wake_all()
{
    ++g_wake_seq;
    g_stale_parked = g_parked_tasks;
    g_cv.notify_all();
    g_observer_cv.notify_all();
}

// 停在条件变量上。调用方必须持有 g_mutex。
void park(std::unique_lock<std::mutex> &lock)
{
    if (t_is_task_thread)
    {
        --g_busy_tasks;
        ++g_parked_tasks;
        t_park_seq = g_wake_seq;
        g_observer_cv.notify_all();
    }
    g_cv.wait(lock);
    if (t_is_task_thread)
    {
        --g_parked_tasks;
        if (g_wake_seq != t_park_seq)
        {
            --g_stale_parked;
        }
        ++g_busy_tasks;
        g_observer_cv.notify_all();
    }
}

// 带超时的版本;返回 true 表示超时到期。
bool park_until(std::unique_lock<std::mutex> &lock,
                std::chrono::steady_clock::time_point deadline)
{
    if (t_is_task_thread)
    {
        --g_busy_tasks;
        ++g_parked_tasks;
        t_park_seq = g_wake_seq;
        g_observer_cv.notify_all();
    }
    const bool timed_out = g_cv.wait_until(lock, deadline) == std::cv_status::timeout;
    if (t_is_task_thread)
    {
        --g_parked_tasks;
        if (g_wake_seq != t_park_seq)
        {
            --g_stale_parked;
        }
        ++g_busy_tasks;
        g_observer_cv.notify_all();
    }
    return timed_out;
}

// 在 g_mutex 下等待,直到 pred() 成立或时钟越过 deadline。返回 pred() 是否成立。
// 进入等待时累加 g_block_count 并广播,测试据此判断「已经阻塞」。
template <class Pred>
bool wait_until_locked(std::unique_lock<std::mutex> &lock,
                       unimux::core::TimePoint deadline, Pred pred)
{
    ++g_block_count;
    g_observer_cv.notify_all();

    bool result = false;
    if (g_manual)
    {
        while (!pred() && now_locked() < deadline)
        {
            park(lock);
        }
        result = pred();
    }
    else
    {
        const auto remaining = deadline - now_locked();
        const auto real_deadline =
            std::chrono::steady_clock::now() +
            std::chrono::duration_cast<std::chrono::steady_clock::duration>(remaining);
        while (!pred())
        {
            if (park_until(lock, real_deadline))
            {
                break;
            }
        }
        result = pred();
    }

    g_observer_cv.notify_all();
    return result;
}

// 主机后端直接用微秒当 tick:period() 能原样往返,不引入 tick 换算误差。
std::int64_t to_ticks(unimux::core::Duration duration) noexcept
{
    return duration.count() > 0 ? duration.count() : 0;
}

unimux::core::Duration from_ticks(std::int64_t ticks) noexcept
{
    return unimux::core::Duration{ticks};
}
}    // namespace

namespace unimux::system::host
{
void use_manual_clock(core::TimePoint start) noexcept
{
    std::lock_guard lock(g_mutex);
    g_manual = true;
    g_manual_now = start;
    wake_all();
}

void use_real_clock() noexcept
{
    std::lock_guard lock(g_mutex);
    g_manual = false;
    g_real_origin = std::chrono::steady_clock::now();
    wake_all();
}

void advance(core::Duration duration) noexcept
{
    std::lock_guard lock(g_mutex);
    if (!g_manual)
    {
        return;
    }
    g_manual_now += duration;
    wake_all();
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
    g_observer_cv.wait(lock, [target]
                       { return g_block_count >= target; });
}

void wait_until_idle() noexcept
{
    std::unique_lock lock(g_mutex);
    g_observer_cv.wait(lock, []
                       { return g_busy_tasks == 0U && g_stale_parked == 0U; });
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
    g_observer_cv.wait(lock, []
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
namespace
{
core::TimePoint saturating_add(core::TimePoint base, core::Duration delta) noexcept
{
    const std::int64_t b = base.time_since_epoch().count();
    const std::int64_t d = delta.count();
    constexpr std::int64_t MAX_V = std::numeric_limits<std::int64_t>::max();
    constexpr std::int64_t MIN_V = std::numeric_limits<std::int64_t>::min();
    if (d > 0 && b > MAX_V - d)
    {
        return core::TimePoint{core::Duration{MAX_V}};
    }
    if (d < 0 && b < MIN_V - d)
    {
        return core::TimePoint{core::Duration{MIN_V}};
    }
    return core::TimePoint{core::Duration{b + d}};
}
}    // namespace

core::TimePoint now() noexcept
{
    std::lock_guard lock(g_mutex);
    return now_locked();
}

void os_delay(core::Duration duration) noexcept
{
    std::unique_lock lock(g_mutex);
    const core::TimePoint deadline = saturating_add(now_locked(), duration);
    (void)wait_until_locked(lock, deadline, []
                            { return false; });
}

// 主机后端用 std::thread,不调度优先级:给一个有限上界,让「安全任务最高」这类
// 优先级不变量在主机测试里也能被校验。
std::uint32_t max_task_priority() noexcept
{
    return 32U;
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
    wake_all();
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
    const core::TimePoint deadline = saturating_add(now_locked(), timeout);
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
    const core::TimePoint deadline = saturating_add(now_locked(), timeout);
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
    wake_all();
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

    auto *record = ::new (static_cast<void *>(storage_)) HostTask{};
    {
        std::lock_guard lock(g_mutex);
        if (g_task_count >= MAX_HOST_TASKS)
        {
            return {StatusCode::PlatformError, Source::System};
        }
        g_tasks[g_task_count++] = record;
        handle_ = record;
        prepared_ = true;
        // 线程可能还没被调度,先算作在跑:否则 wait_until_idle() 会在它启动前就返回。
        ++g_busy_tasks;
    }
    // 线程创建失败会直接终止:框架不抛异常,主机后端也不做降级。
    std::thread(&StaticTask::trampoline, this).detach();
    return core::Ok;
}

void StaticTask::resume() noexcept
{
    std::lock_guard lock(g_mutex);
    if (handle_ == nullptr || !prepared_)
    {
        return;
    }
    static_cast<HostTask *>(handle_)->released = true;
    prepared_ = false;
    wake_all();
}

void StaticTask::cancel() noexcept
{
    std::unique_lock lock(g_mutex);
    if (handle_ == nullptr || !prepared_)
    {
        return;
    }

    auto *record = static_cast<HostTask *>(handle_);
    record->cancelled = true;
    wake_all();
    g_observer_cv.wait(lock, [record]
                       { return record->finished; });

    for (std::size_t index = 0U; index < g_task_count; ++index)
    {
        if (g_tasks[index] == record)
        {
            g_tasks[index] = g_tasks[--g_task_count];
            g_tasks[g_task_count] = nullptr;
            break;
        }
    }
    handle_ = nullptr;
    prepared_ = false;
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
    std::lock_guard lock(g_mutex);
    return handle_ != nullptr;
}

void StaticTask::trampoline(void *context) noexcept
{
    auto *task = static_cast<StaticTask *>(context);
    t_is_task_thread = true;

    {
        std::unique_lock lock(g_mutex);
        auto *record = static_cast<HostTask *>(task->handle_);
        while (!record->released && !record->cancelled)
        {
            park(lock);
        }
        if (record->cancelled)
        {
            record->finished = true;
            task->handle_ = nullptr;
            --g_busy_tasks;
            g_observer_cv.notify_all();
            return;
        }
    }

    task->function_();

    std::lock_guard lock(g_mutex);
    if (task->handle_ != nullptr)
    {
        auto *record = static_cast<HostTask *>(task->handle_);
        record->finished = true;
        // 正常退出后立即从全局表摘除,避免 StaticTask 析构后留悬空指针或耗尽 32 槽上限
        for (std::size_t index = 0U; index < g_task_count; ++index)
        {
            if (g_tasks[index] == record)
            {
                g_tasks[index] = g_tasks[--g_task_count];
                g_tasks[g_task_count] = nullptr;
                break;
            }
        }
    }
    task->handle_ = nullptr;
    --g_busy_tasks;
    g_observer_cv.notify_all();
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
    // 绝对节拍:落后时跳过已错过的节拍,等待下一个未来节拍。
    const std::int64_t maximum = std::numeric_limits<std::int64_t>::max();
    std::int64_t next_ticks = last_wake_ > maximum - period_ticks_
                                  ? maximum
                                  : last_wake_ + period_ticks_;
    const std::int64_t now_ticks = to_ticks(now_locked().time_since_epoch());
    if (next_ticks <= now_ticks)
    {
        const std::int64_t missed = (now_ticks - next_ticks) / period_ticks_ + 1;
        const std::int64_t available = maximum - next_ticks;
        if (missed > available / period_ticks_)
        {
            next_ticks = maximum;
        }
        else
        {
            next_ticks += missed * period_ticks_;
        }
    }
    const core::TimePoint next{from_ticks(next_ticks)};
    last_wake_ = next_ticks;
    (void)wait_until_locked(lock, next, []
                            { return false; });
}
}    // namespace unimux::system
