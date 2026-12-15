// 主机 OS 桩后端验证:手动时钟、延时、周期等待、信号、互斥、任务与 Runtime 装配。
// assert_fail 由 Support/assert_stub_linked.cpp 强定义:本目标链接 unimux_core,
// 归档里的 weak 定义在 PE/COFF + ld.bfd 下不会被拉进可执行文件。
#include "unimux/system/os/host/host_os.hpp"
#include "unimux/system/os/os.hpp"
#include "unimux/system/os/task.hpp"
#include "unimux/system/runtime.hpp"
#include "unimux/system/world.hpp"
#include "test_check.hpp"

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <thread>

using namespace unimux::system;
using unimux::core::TimePoint;
using std::chrono::milliseconds;

// ---------- 时钟 ----------

void test_clock()
{
    host::use_manual_clock(TimePoint{} + milliseconds{100});
    CHECK_EQ(now().time_since_epoch().count(), 100'000);
    CHECK_EQ(host::now().time_since_epoch().count(), 100'000);

    host::advance(milliseconds{5});
    CHECK_EQ(now().time_since_epoch().count(), 105'000);

    // 真实时钟下 advance 不改时间
    host::use_real_clock();
    const TimePoint before = now();
    host::advance(milliseconds{1000});
    CHECK(now() - before < milliseconds{1000});
}

// ---------- 延时 ----------

void test_delay()
{
    host::use_manual_clock(TimePoint{});

    std::atomic<bool> done{false};
    const std::uint64_t first = host::block_count() + 1U;
    std::thread worker([&done]
                       {
        os_delay(milliseconds{10});
        done.store(true);
    });

    host::wait_for_blocked(first);
    CHECK(!done.load());

    host::advance(milliseconds{10});
    worker.join();
    CHECK(done.load());
}

// ---------- 周期等待 ----------

void test_periodic_timer()
{
    host::use_manual_clock(TimePoint{});

    std::atomic<int> ticks{0};
    const std::uint64_t first = host::block_count() + 1U;
    std::thread worker([&ticks]
                       {
        PeriodicTimer timer{milliseconds{10}};
        CHECK_EQ(timer.period().count(), 10'000);
        for (int index = 0; index < 3; ++index)
        {
            timer.wait();
            ticks.fetch_add(1);
        }
    });

    // 首次 wait 建立基准,阻塞到第一个节拍
    host::wait_for_blocked(first);
    CHECK_EQ(ticks.load(), 0);

    // 绝对节拍:每推进一个周期恰好放行一次
    for (int index = 1; index <= 2; ++index)
    {
        host::advance(milliseconds{10});
        host::wait_for_blocked(first + static_cast<std::uint64_t>(index));
        CHECK_EQ(ticks.load(), index);
    }
    host::advance(milliseconds{10});
    worker.join();
    CHECK_EQ(ticks.load(), 3);
    CHECK_EQ(now().time_since_epoch().count(), 30'000);
}

// ---------- 信号 ----------

void test_signal()
{
    host::use_manual_clock(TimePoint{});

    Signal signal;
    std::atomic<int> notified{0};
    const std::uint64_t first = host::block_count() + 1U;
    std::thread worker([&signal, &notified]
                       {
        notified.store(signal.wait(milliseconds{100}) ? 1 : 2);
    });

    host::wait_for_blocked(first);
    CHECK_EQ(notified.load(), 0);

    // 通知唤醒,不推进时钟
    signal.notify();
    worker.join();
    CHECK_EQ(notified.load(), 1);

    // 超时:时钟到期后返回 false
    std::atomic<int> timed_out{0};
    const std::uint64_t second = host::block_count() + 1U;
    std::thread waiter([&signal, &timed_out]
                       {
        timed_out.store(signal.wait(milliseconds{10}) ? 1 : 2);
    });
    host::wait_for_blocked(second);
    CHECK_EQ(timed_out.load(), 0);
    host::advance(milliseconds{10});
    waiter.join();
    CHECK_EQ(timed_out.load(), 2);

    // 通知会合并:两次 notify 只够一次 wait
    signal.notify();
    signal.notify();
    CHECK(signal.wait(milliseconds{0}));
    CHECK(!signal.wait(milliseconds{0}));

    // clear 丢弃未消费的通知
    signal.notify();
    signal.clear();
    CHECK(!signal.wait(milliseconds{0}));
}

// ---------- 互斥 ----------

void test_mutex()
{
    host::use_manual_clock(TimePoint{});

    Mutex mutex;
    CHECK(mutex.lock(milliseconds{0}));
    CHECK(!mutex.lock(milliseconds{0}));    // 非递归:已占用时立即超时
    mutex.unlock();
    CHECK(mutex.lock(milliseconds{0}));

    {
        const Lock busy{mutex, milliseconds{0}};
        CHECK(!busy.is_locked());
    }
    mutex.unlock();

    {
        const Lock owner{mutex, milliseconds{0}};
        CHECK(owner.is_locked());
    }
    CHECK(mutex.lock(milliseconds{0}));
    mutex.unlock();
}

// ---------- 临界区 ----------

void test_critical_section()
{
    const CriticalSection section;
    (void)section;
    CHECK(true);
}

// ---------- 任务 ----------

struct TaskState
{
    std::atomic<int> runs{0};
    Signal release;
};

void task_entry(void *context) noexcept
{
    auto *state = static_cast<TaskState *>(context);
    state->runs.fetch_add(1);
    (void)state->release.wait(milliseconds{1000});
}

void test_task()
{
    host::use_manual_clock(TimePoint{});

    TaskState state;
    static std::uint32_t stack[256];
    const std::uint64_t first = host::block_count() + 1U;
    StaticTask task{"probe", {&task_entry, &state}, stack, sizeof(stack), 1U};

    CHECK(!task.is_started());
    CHECK(task.start().is_ok());
    CHECK(task.is_started());
    CHECK(task.start().code == unimux::core::StatusCode::Busy);

    host::wait_for_blocked(first);
    CHECK_EQ(state.runs.load(), 1);
    CHECK_EQ(host::running_tasks(), 1U);

    state.release.notify();
    host::join_all();
    CHECK(!task.is_started());
    CHECK_EQ(host::running_tasks(), 0U);

    // 入口返回后句柄清空,可以重新启动
    const std::uint64_t again = host::block_count() + 1U;
    CHECK(task.start().is_ok());
    host::wait_for_blocked(again);
    state.release.notify();
    host::join_all();
    CHECK_EQ(state.runs.load(), 2);
}

// ---------- 动态任务(契约外) ----------

struct DynState
{
    std::atomic<int> runs{0};
    Task *task{nullptr};
};

void dyn_entry(void *context) noexcept
{
    auto *state = static_cast<DynState *>(context);
    state->runs.fetch_add(1);
    (void)state->task->wait_stop(milliseconds{1000});
}

void test_dynamic_task()
{
    host::use_manual_clock(TimePoint{});

    Task task;
    DynState state;
    state.task = &task;

    // 没启动过就没有可等的东西
    CHECK(task.join(milliseconds{0}).code == unimux::core::StatusCode::InvalidArgument);

    // 参数非法
    CHECK(task.start(nullptr, {&dyn_entry, &state}, 1024U, 1U).code ==
          unimux::core::StatusCode::InvalidArgument);
    CHECK(task.start("dyn", {}, 1024U, 1U).code == unimux::core::StatusCode::InvalidArgument);
    CHECK(task.start("dyn", {&dyn_entry, &state}, 0U, 1U).code ==
          unimux::core::StatusCode::InvalidArgument);
    CHECK(task.start("dyn", {&dyn_entry, &state}, 1024U, max_task_priority() + 1U).code ==
          unimux::core::StatusCode::OutOfRange);

    // 后端分配失败:主机侧靠注入,真实失败会直接终止进程
    host::fail_next_task_create(true);
    CHECK(task.start("dyn", {&dyn_entry, &state}, 1024U, 1U).code ==
          unimux::core::StatusCode::PlatformError);
    CHECK(!task.is_running());

    const std::uint64_t first = host::block_count() + 1U;
    CHECK(task.start("dyn", {&dyn_entry, &state}, 1024U, 1U).is_ok());
    CHECK(task.is_running());
    // 入口还在跑时重复启动
    CHECK(task.start("dyn", {&dyn_entry, &state}, 1024U, 1U).code ==
          unimux::core::StatusCode::Busy);

    host::wait_for_blocked(first);
    CHECK_EQ(state.runs.load(), 1);
    CHECK(!task.stop_requested());

    task.request_stop();
    CHECK(task.stop_requested());
    CHECK(task.join(milliseconds{1000}).is_ok());
    CHECK(!task.is_running());
    // 通知已经被消费:重复 join() 不能再去等一个不会来的通知
    CHECK(task.join(milliseconds{0}).is_ok());
    CHECK_EQ(state.runs.load(), 1);
}

// ---------- Runtime ----------

// 记录安全回调收到了什么。回调只捕获一个指针:捕获多个引用会超过 Callback 的内联负载。
struct SafeLog
{
    std::atomic<int> calls{0};
    std::atomic<std::uint32_t> faults{0U};
    std::atomic<std::uint32_t> missed{0U};
};

class FakeWatchdog final : public unimux::pal::WatchdogPort
{
public:
    [[nodiscard]] unimux::core::Status init(unimux::core::Duration) noexcept override
    {
        if (fail_init.load())
        {
            return {unimux::core::StatusCode::PlatformError, unimux::core::Source::Pal};
        }
        running_ = true;
        return unimux::core::Ok;
    }

    [[nodiscard]] unimux::core::Status kick() noexcept override
    {
        kicks.fetch_add(1);
        if (fail_kick.load())
        {
            return {unimux::core::StatusCode::NotInitialized, unimux::core::Source::Pal};
        }
        return unimux::core::Ok;
    }

    [[nodiscard]] bool is_running() const noexcept override
    {
        return running_;
    }

    std::atomic<int> kicks{0};
    std::atomic<bool> fail_kick{false};
    std::atomic<bool> fail_init{false};

private:
    bool running_{false};
};

// 监督 1 ms 一拍,安全任务优先级最高,等待超时 5 ms。
constexpr RuntimeConfig runtime_config()
{
    return RuntimeConfig{milliseconds{1}, 2U, 5U, 512U, 512U, milliseconds{5}};
}

// 推进时钟,再等所有任务停稳在等待里。
void step_clock(milliseconds step)
{
    host::advance(step);
    host::wait_until_idle();
}

// 协作式停止:请求停止后按节拍推进,直到所有任务退出。
void stop_runtime(Runtime<8192U> &runtime)
{
    runtime.request_stop();
    for (int step = 0; step < 64 && host::running_tasks() > 0U; ++step)
    {
        step_clock(milliseconds{1});
    }
    host::join_all();
}

void bind_safe_log(Runtime<8192U> &runtime, SafeLog &log)
{
    CHECK(runtime.set_safe_state_handler([&log](std::uint32_t faults, std::uint32_t missed) noexcept
                                         {
                                             log.faults.store(faults);
                                             log.missed.store(missed);
                                             log.calls.fetch_add(1);
                                         }).is_ok());
}

void test_runtime_rejects()
{
    host::use_manual_clock(TimePoint{});

    static Runtime<8192U> runtime{runtime_config()};

    const RuntimeTaskConfig valid{"probe", milliseconds{10}, milliseconds{20}, 256U, 1U,
                                  TimerSource::Periodic, [](TimePoint) {}};

    // 硬件定时源没有接入端口
    RuntimeTaskConfig hardware = valid;
    hardware.timer = TimerSource::Hardware;
    CHECK(runtime.add_task(hardware).status().code == unimux::core::StatusCode::Unsupported);

    RuntimeTaskConfig no_name = valid;
    no_name.name = nullptr;
    CHECK(runtime.add_task(no_name).status().code == unimux::core::StatusCode::InvalidArgument);

    RuntimeTaskConfig no_period = valid;
    no_period.period = unimux::core::Duration::zero();
    CHECK(runtime.add_task(no_period).status().code == unimux::core::StatusCode::InvalidArgument);

    RuntimeTaskConfig no_deadline = valid;
    no_deadline.deadline = unimux::core::Duration::zero();
    CHECK(runtime.add_task(no_deadline).status().code == unimux::core::StatusCode::InvalidArgument);

    RuntimeTaskConfig no_stack = valid;
    no_stack.stack_bytes = 0U;
    CHECK(runtime.add_task(no_stack).status().code == unimux::core::StatusCode::InvalidArgument);

    RuntimeTaskConfig no_entry = valid;
    no_entry.entry = nullptr;
    CHECK(runtime.add_task(no_entry).status().code == unimux::core::StatusCode::InvalidArgument);

    // 被拒绝的登记不占任务表
    CHECK_EQ(runtime.task_count(), 0U);

    // 优先级超出后端上限:后端会静默钳位,Runtime 必须先拒绝
    RuntimeTaskConfig too_high = valid;
    too_high.priority = max_task_priority() + 1U;
    CHECK(runtime.add_task(too_high).status().code == unimux::core::StatusCode::OutOfRange);

    CHECK(runtime.add_task(valid).is_ok());
    for (std::size_t index = runtime.task_count(); index < Runtime<8192U>::MAX_TASKS; ++index)
    {
        CHECK(runtime.add_task(valid).is_ok());
    }
    CHECK(runtime.add_task(valid).status().code == unimux::core::StatusCode::Overflow);

    FakeWatchdog watchdog;

    // 没有业务任务不能启动
    static Runtime<8192U> empty{runtime_config()};
    CHECK(empty.start(watchdog, milliseconds{50}).code == unimux::core::StatusCode::InvalidArgument);

    // 安全任务优先级必须高于所有业务任务
    static Runtime<8192U> strict{runtime_config()};
    RuntimeTaskConfig same_priority = valid;
    same_priority.priority = 5U;
    CHECK(strict.add_task(same_priority).is_ok());
    CHECK(strict.start(watchdog, milliseconds{50}).code == unimux::core::StatusCode::InvalidArgument);

    // 看门狗超时必须留出一个完整监督节拍的余量
    static Runtime<8192U> tight{runtime_config()};
    CHECK(tight.add_task(valid).is_ok());
    CHECK(tight.start(watchdog, milliseconds{1}).code == unimux::core::StatusCode::InvalidArgument);

    // 内置任务优先级超出后端上限同样拒绝
    static Runtime<8192U> over_range{
        RuntimeConfig{milliseconds{1}, 2U, max_task_priority() + 1U, 512U, 512U,
                      milliseconds{5}}};
    CHECK(over_range.add_task(valid).is_ok());
    CHECK(over_range.start(watchdog, milliseconds{50}).code == unimux::core::StatusCode::OutOfRange);

    // 启动前登记入口都可用
    static Runtime<8192U> started{runtime_config()};
    CHECK(started.add_task(valid).is_ok());
    CHECK(started.add_sample_channel({"startup_sample", milliseconds{1}, milliseconds{10}},
                                     [](TimePoint)
                                     { return true; })
              .is_ok());
    CHECK(started.add_health_source({"startup_health", milliseconds{0}, false},
                                    [](TimePoint)
                                    { return false; })
              .is_ok());
    CHECK(started.set_safe_state_handler(nullptr).is_ok());
    CHECK(started.start(watchdog, milliseconds{50}).is_ok());

    // 启动后只读:登记入口与安全回调改绑一律 Busy,也不能重复启动
    CHECK(started.add_task(valid).status().code == unimux::core::StatusCode::Busy);
    CHECK(started.add_sample_channel({}, {}).status().code == unimux::core::StatusCode::Busy);
    CHECK(started.add_health_source({}, {}).status().code == unimux::core::StatusCode::Busy);
    CHECK(started.set_safe_state_handler(nullptr).code == unimux::core::StatusCode::Busy);
    CHECK(started.start(watchdog, milliseconds{50}).code == unimux::core::StatusCode::Busy);

    // 只读访问器启动后照常可用
    const auto started_samples = started.samples();
    const auto started_health = started.health();
    CHECK(started_samples.is_ok());
    CHECK(started_health.is_ok());
    if (started_samples.is_ok())
    {
        CHECK_EQ(started_samples.value().count(), 1U);
    }
    if (started_health.is_ok())
    {
        CHECK_EQ(started_health.value().count(), 1U);
    }
    CHECK_EQ(started.watchdog().count(), 1U);

    stop_runtime(started);
    CHECK_EQ(host::running_tasks(), 0U);
}

void test_runtime_periodic()
{
    host::use_manual_clock(TimePoint{});

    static Runtime<8192U> runtime{runtime_config()};

    std::atomic<int> fast_runs{0};
    std::atomic<int> slow_runs{0};
    std::atomic<int> samples{0};

    CHECK(runtime.add_task({"fast", milliseconds{10}, milliseconds{20}, 512U, 1U,
                            TimerSource::Periodic,
                            [&fast_runs](TimePoint)
                            {
                                fast_runs.fetch_add(1);
                            }}).is_ok());
    CHECK(runtime.add_task({"slow", milliseconds{20}, milliseconds{40}, 512U, 1U,
                            TimerSource::Periodic,
                            [&slow_runs](TimePoint)
                            {
                                slow_runs.fetch_add(1);
                            }}).is_ok());

    // 采样与故障汇总都由监督任务驱动
    CHECK(runtime.add_sample_channel({"imu", milliseconds{1}, milliseconds{10}},
                                     [&samples](TimePoint)
                                     {
                                         samples.fetch_add(1);
                                         return true;
                                     })
              .is_ok());

    FakeWatchdog watchdog;
    SafeLog log;
    bind_safe_log(runtime, log);

    CHECK(runtime.start(watchdog, milliseconds{100}).is_ok());
    CHECK(runtime.is_started());
    host::wait_until_idle();

    for (int step = 0; step < 40; ++step)
    {
        step_clock(milliseconds{1});
    }

    CHECK_EQ(fast_runs.load(), 4);
    CHECK_EQ(slow_runs.load(), 2);
    CHECK_EQ(samples.load(), 40);
    CHECK_EQ(log.calls.load(), 0);
    CHECK_EQ(watchdog.kicks.load(), 40);
    const auto sample_snapshot = runtime.samples();
    CHECK(sample_snapshot.is_ok());
    if (sample_snapshot.is_ok())
    {
        CHECK(sample_snapshot.value().is_online(0U, now()));
    }

    const auto fast = runtime.watchdog().monitor().health(0U);
    CHECK(fast.is_ok());
    if (fast.is_ok())
    {
        // 启动基线单独记录在 WatchdogSupervisor 中,runs 严格等于实际执行次数
        CHECK_EQ(fast.value().runs, 4U);
        CHECK_EQ(fast.value().overruns, 0U);
        CHECK(fast.value().max_interval == milliseconds{10});
        CHECK(fast.value().max_duration == unimux::core::Duration::zero());
    }

    stop_runtime(runtime);
    CHECK_EQ(host::running_tasks(), 0U);
}

void test_runtime_overrun()
{
    host::use_manual_clock(TimePoint{});

    static Runtime<8192U> runtime{runtime_config()};

    std::atomic<int> runs{0};
    // 期限 2 ms 短于周期 10 ms:任务还没到下一个节拍就已经超期
    CHECK(runtime.add_task({"stall", milliseconds{10}, milliseconds{2}, 512U, 1U,
                            TimerSource::Periodic,
                            [&runs](TimePoint)
                            {
                                runs.fetch_add(1);
                            }}).is_ok());

    FakeWatchdog watchdog;
    SafeLog log;
    bind_safe_log(runtime, log);

    CHECK(runtime.start(watchdog, milliseconds{100}).is_ok());
    host::wait_until_idle();

    // 报到基线在监督任务第一拍(t = 1 ms)取,t = 4 ms 起判超期;
    // 安全回调由安全任务异步执行,推进到它落地为止
    for (int step = 0; step < 8 && log.calls.load() == 0; ++step)
    {
        step_clock(milliseconds{1});
    }

    CHECK_EQ(runs.load(), 0);
    CHECK_EQ(watchdog.kicks.load(), 3);    // t = 1 ms、2 ms、3 ms 仍在期限内
    CHECK(log.calls.load() >= 1);
    CHECK_EQ(log.missed.load(), 1U);
    CHECK_EQ(log.faults.load(), 0U);
    CHECK_EQ(runtime.watchdog().last_missed(), 1U);

    stop_runtime(runtime);
    CHECK_EQ(host::running_tasks(), 0U);
}

void test_runtime_health_fault()
{
    host::use_manual_clock(TimePoint{});

    static Runtime<8192U> runtime{runtime_config()};

    std::atomic<int> runs{0};
    CHECK(runtime.add_task({"control", milliseconds{10}, milliseconds{20}, 512U, 1U,
                            TimerSource::Periodic,
                            [&runs](TimePoint)
                            {
                                runs.fetch_add(1);
                            }}).is_ok());

    std::atomic<bool> link_down{false};
    CHECK(runtime.add_health_source({"rc_link", milliseconds{2}, true},
                                    [&link_down](TimePoint)
                                    {
                                        return link_down.load();
                                    })
              .is_ok());

    FakeWatchdog watchdog;
    SafeLog log;
    bind_safe_log(runtime, log);

    CHECK(runtime.start(watchdog, milliseconds{100}).is_ok());
    host::wait_until_idle();

    for (int step = 0; step < 3; ++step)
    {
        step_clock(milliseconds{1});
    }
    CHECK_EQ(log.calls.load(), 0);
    const auto initial_health = runtime.health();
    CHECK(initial_health.is_ok());
    if (initial_health.is_ok())
    {
        CHECK(initial_health.value().is_ok());
    }

    // 去抖 2 ms:t = 4 ms 起报故障,t = 6 ms 置位
    link_down.store(true);
    for (int step = 0; step < 8 && log.calls.load() == 0; ++step)
    {
        step_clock(milliseconds{1});
    }

    CHECK(log.calls.load() >= 1);
    CHECK_EQ(log.faults.load(), 1U);
    CHECK_EQ(log.missed.load(), 0U);
    const auto faulted_health = runtime.health();
    CHECK(faulted_health.is_ok());
    if (faulted_health.is_ok())
    {
        CHECK_EQ(faulted_health.value().faults(), 1U);
        CHECK(!faulted_health.value().is_ok());
    }

    stop_runtime(runtime);
    CHECK_EQ(host::running_tasks(), 0U);
}

// 喂狗失败必须上报:kick() 返回错误时,安全任务收到 Runtime::WATCHDOG_FAULT。
void test_runtime_watchdog_kick_failure()
{
    host::use_manual_clock(TimePoint{});

    static Runtime<8192U> runtime{runtime_config()};

    std::atomic<int> runs{0};
    CHECK(runtime.add_task({"control", milliseconds{10}, milliseconds{20}, 512U, 1U,
                            TimerSource::Periodic,
                            [&runs](TimePoint)
                            {
                                runs.fetch_add(1);
                            }}).is_ok());

    FakeWatchdog watchdog;
    watchdog.fail_kick.store(true);
    SafeLog log;
    bind_safe_log(runtime, log);

    CHECK(runtime.start(watchdog, milliseconds{100}).is_ok());
    host::wait_until_idle();

    for (int step = 0; step < 8 && log.calls.load() == 0; ++step)
    {
        step_clock(milliseconds{1});
    }

    CHECK(log.calls.load() >= 1);
    CHECK_EQ(log.faults.load(), Runtime<8192U>::WATCHDOG_FAULT);
    CHECK_EQ(log.missed.load(), 0U);

    stop_runtime(runtime);
    CHECK_EQ(host::running_tasks(), 0U);
}

// 看门狗武装失败按故障上报,并且不喂狗:没武装成功就不该假装在监督。
void test_runtime_watchdog_arm_failure()
{
    host::use_manual_clock(TimePoint{});

    static Runtime<8192U> runtime{runtime_config()};

    std::atomic<int> runs{0};
    CHECK(runtime.add_task({"control", milliseconds{10}, milliseconds{20}, 512U, 1U,
                            TimerSource::Periodic,
                            [&runs](TimePoint)
                            {
                                runs.fetch_add(1);
                            }}).is_ok());

    FakeWatchdog watchdog;
    watchdog.fail_init.store(true);
    SafeLog log;
    bind_safe_log(runtime, log);

    CHECK(runtime.start(watchdog, milliseconds{100}).is_ok());
    host::wait_until_idle();

    for (int step = 0; step < 8 && log.calls.load() == 0; ++step)
    {
        step_clock(milliseconds{1});
    }

    CHECK(log.calls.load() >= 1);
    CHECK_EQ(log.faults.load(), Runtime<8192U>::WATCHDOG_FAULT);
    CHECK_EQ(watchdog.kicks.load(), 0);

    // clear_latched_faults() 可清除锁存故障掩码
    runtime.clear_latched_faults();
    step_clock(milliseconds{1});
    const auto cleared_health = runtime.health();
    CHECK(cleared_health.is_ok());
    if (cleared_health.is_ok())
    {
        CHECK(cleared_health.value().is_ok());
    }

    stop_runtime(runtime);
    CHECK_EQ(host::running_tasks(), 0U);
}

namespace
{
std::atomic<int> g_world_zero_arg_fail_calls{0};

void world_zero_arg_fail_hook() noexcept
{
    g_world_zero_arg_fail_calls.fetch_add(1);
}
}    // namespace

void test_world_execute_me()
{
    host::use_manual_clock(TimePoint{});

    // 1. world.protect(...) + 独立语句 world.execute(task) + 裸语句 execute(me, watchdog)
    static World<8192U> world{runtime_config()};
    std::atomic<int> control_runs{0};
    FakeWatchdog watchdog;
    SafeLog log;

    world.protect([&log](std::uint32_t faults, std::uint32_t missed) noexcept
                  {
                      log.faults.store(faults);
                      log.missed.store(missed);
                      log.calls.fetch_add(1);
                  });
    world.execute(
        {"control", milliseconds{10}, milliseconds{30}, 512U, 1U,
         TimerSource::Periodic,
         [&control_runs](TimePoint)
         {
             control_runs.fetch_add(1);
         }});
    CHECK(world.status().is_ok());
    CHECK_EQ(world.task_count(), 1U);

    world.execute(me, watchdog, milliseconds{100});
    CHECK(world.status().is_ok());
    CHECK(world.is_started());
    host::wait_until_idle();

    for (int step = 0; step < 30; ++step)
    {
        step_clock(milliseconds{1});
    }

    CHECK_EQ(control_runs.load(), 3);
    CHECK_EQ(log.calls.load(), 0);
    CHECK_EQ(watchdog.kicks.load(), 30);

    world.terminate(me);
    for (int step = 0; step < 64 && host::running_tasks() > 0U; ++step)
    {
        step_clock(milliseconds{1});
    }
    host::join_all();
    CHECK_EQ(host::running_tasks(), 0U);

    // 2. 不带看门狗的裸语句 world.execute(me)
    static World<8192U> world_bare{runtime_config()};
    std::atomic<int> bare_runs{0};
    world_bare.execute(
        {"bare", milliseconds{5}, milliseconds{20}, 512U, 1U,
         TimerSource::Periodic,
         [&bare_runs](TimePoint)
         {
             bare_runs.fetch_add(1);
         }});
    world_bare.execute(me);
    CHECK(world_bare.status().is_ok());
    CHECK(world_bare.is_started());
    host::wait_until_idle();
    for (int step = 0; step < 10; ++step)
    {
        step_clock(milliseconds{1});
    }
    CHECK_EQ(bare_runs.load(), 2);
    world_bare.terminate(me);
    for (int step = 0; step < 64 && host::running_tasks() > 0U; ++step)
    {
        step_clock(milliseconds{1});
    }
    host::join_all();
    CHECK_EQ(host::running_tasks(), 0U);

    // 3. 带 Status 参数的 on_error: 前面 execute(task) 失败时在 execute(me) 自动触发回调并拒绝启动
    int err_calls = 0;
    unimux::core::Status err_status{unimux::core::Ok};
    struct ErrCtx
    {
        int *calls;
        unimux::core::Status *status;
    } err_ctx{&err_calls, &err_status};

    static World<8192U> world_err{
        runtime_config(),
        [&err_ctx](unimux::core::Status st) noexcept
        {
            ++(*err_ctx.calls);
            *err_ctx.status = st;
        }};
    world_err.execute({nullptr, milliseconds{10}, milliseconds{20}, 512U, 1U,
                       TimerSource::Periodic, [](TimePoint) {}});
    world_err.execute({"valid", milliseconds{10}, milliseconds{20}, 512U, 1U,
                       TimerSource::Periodic, [](TimePoint) {}});
    world_err.execute(me);
    CHECK_EQ(err_calls, 1);
    CHECK_EQ(static_cast<unsigned>(err_status.code),
             static_cast<unsigned>(unimux::core::StatusCode::InvalidArgument));
    CHECK_EQ(static_cast<unsigned>(world_err.status().code),
             static_cast<unsigned>(unimux::core::StatusCode::InvalidArgument));
    CHECK_EQ(world_err.task_count(), 0U);
    CHECK(!world_err.is_started());

    // 4. 无参失败回调(&fail_stop 风格): 0 任务启动时自动调用
    g_world_zero_arg_fail_calls.store(0);
    static World<8192U> world_zero{runtime_config(), &world_zero_arg_fail_hook};
    world_zero.execute(me);
    CHECK_EQ(g_world_zero_arg_fail_calls.load(), 1);
    CHECK_EQ(static_cast<unsigned>(world_zero.status().code),
             static_cast<unsigned>(unimux::core::StatusCode::InvalidArgument));
    CHECK(!world_zero.is_started());
}

int main()
{
    TEST_SECTION("clock");
    test_clock();
    TEST_SECTION("delay");
    test_delay();
    TEST_SECTION("periodic_timer");
    test_periodic_timer();
    TEST_SECTION("signal");
    test_signal();
    TEST_SECTION("mutex");
    test_mutex();
    TEST_SECTION("critical_section");
    test_critical_section();
    TEST_SECTION("task");
    test_task();
    TEST_SECTION("dynamic_task");
    test_dynamic_task();
    TEST_SECTION("runtime_rejects");
    test_runtime_rejects();
    TEST_SECTION("runtime_periodic");
    test_runtime_periodic();
    TEST_SECTION("runtime_overrun");
    test_runtime_overrun();
    TEST_SECTION("runtime_health_fault");
    test_runtime_health_fault();
    TEST_SECTION("runtime_watchdog_kick_failure");
    test_runtime_watchdog_kick_failure();
    TEST_SECTION("runtime_watchdog_arm_failure");
    test_runtime_watchdog_arm_failure();
    TEST_SECTION("world.execute(me)");
    test_world_execute_me();
    return thmtest::summary();
}
