// 主机 OS 桩后端验证:手动时钟、延时、周期等待、信号、互斥与任务。
// 断言不在这里触发:本目标链接 unimux_core 的 weak assert_fail,
// PE/COFF + ld.bfd 不会把它链接进来。
#include "unimux/system/os/host/host_os.hpp"
#include "unimux/system/os/os.hpp"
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
        delay(milliseconds{10});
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
    Task task{"probe", {&task_entry, &state}, stack, sizeof(stack), 1U};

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
    return thmtest::summary();
}
