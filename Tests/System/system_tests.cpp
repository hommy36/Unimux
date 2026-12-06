// System 层验证:快照、样本队列、命令队列、采样调度和任务统计的语义。
#include "unimux/system/communication/command_queue.hpp"
#include "unimux/system/communication/sample_queue.hpp"
#include "unimux/system/communication/snapshot.hpp"
#include "unimux/system/diagnostics/task_monitor.hpp"
#include "unimux/system/health/health_service.hpp"
#include "unimux/system/sampling/sample_service.hpp"
#include "unimux/system/watchdog_supervisor.hpp"
#include "test_check.hpp"

#include <chrono>
#include <cstddef>
#include <mutex>
#include <thread>

using namespace unimux::system;

namespace
{
class TestGuard
{
public:
    TestGuard() noexcept
    {
        mutex_.lock();
    }
    ~TestGuard() noexcept
    {
        mutex_.unlock();
    }

private:
    static inline std::mutex mutex_;
};
}    // namespace

// ---------- 快照 ----------

void test_snapshot()
{
    Snapshot<int, TestGuard> snapshot;
    CHECK_EQ(snapshot.read().value, 0);
    CHECK_EQ(snapshot.read().version, 0U);

    snapshot.write(42);
    CHECK_EQ(snapshot.read().value, 42);
    CHECK_EQ(snapshot.read().version, 1U);

    snapshot.write(-7);
    CHECK_EQ(snapshot.read().value, -7);
    CHECK_EQ(snapshot.read().version, 2U);

    const Snapshot<int, TestGuard> initialized{7};
    CHECK_EQ(initialized.read().value, 7);
    CHECK_EQ(initialized.read().version, 1U);

    Snapshot<std::uint32_t, TestGuard> concurrent;
    std::thread writer([&]
                       {
        for (std::uint32_t version = 1U; version <= 10000U; ++version)
        {
            concurrent.write(version);
        } });
    bool is_consistent = true;
    for (unsigned index = 0U; index < 10000U; ++index)
    {
        const auto sample = concurrent.read();
        is_consistent &= sample.value == sample.version;
    }
    writer.join();
    CHECK(is_consistent);
    CHECK_EQ(concurrent.read().version, 10000U);
}

// ---------- 样本队列 ----------

void test_sample_queue()
{
    SampleQueue<int, 4, TestGuard> queue;
    CHECK(queue.is_empty());
    CHECK_EQ(queue.capacity(), 4U);
    CHECK_EQ(queue.dropped(), 0U);

    for (int i = 0; i < 4; ++i)
    {
        CHECK(queue.push(i));
    }
    CHECK(queue.is_full());
    CHECK_EQ(queue.dropped(), 0U);

    // 满时覆盖最旧,并计数
    CHECK(!queue.push(4));
    CHECK_EQ(queue.dropped(), 1U);
    CHECK_EQ(queue.size(), 4U);

    int value = 0;
    CHECK(queue.pop(value));
    CHECK_EQ(value, 1);

    // peek 不消费,consume_to 才推进
    int view[4]{};
    const unimux::core::RingView window = queue.peek(view, 4);
    CHECK_EQ(window.size, 3U);
    CHECK_EQ(view[0], 2);
    CHECK_EQ(view[2], 4);
    queue.consume_to(window.begin + 1U);
    CHECK_EQ(queue.size(), 2U);

    queue.reset_dropped();
    CHECK_EQ(queue.dropped(), 0U);

    queue.clear();
    CHECK(queue.is_empty());
}

// ---------- 命令队列 ----------

void test_command_queue()
{
    CommandQueue<int, 2> queue;
    CHECK(queue.is_empty());
    CHECK_EQ(queue.capacity(), 2U);

    CHECK(queue.push(1).is_ok());
    CHECK(queue.push(2).is_ok());
    CHECK(queue.is_full());
    CHECK_EQ(queue.rejected(), 0U);

    // 满时拒绝新消息,不覆盖旧消息
    const unimux::core::Status rejected = queue.push(3);
    CHECK(!rejected.is_ok());
    CHECK(rejected.code == unimux::core::StatusCode::Overflow);
    CHECK_EQ(queue.rejected(), 1U);
    CHECK_EQ(queue.size(), 2U);

    int value = 0;
    CHECK(queue.pop(value));
    CHECK_EQ(value, 1);
    CHECK(queue.pop(value));
    CHECK_EQ(value, 2);
    CHECK(!queue.pop(value));
    CHECK(queue.is_empty());

    queue.reset_rejected();
    CHECK_EQ(queue.rejected(), 0U);
}

// ---------- 任务统计 ----------

void test_task_monitor()
{
    using unimux::core::TimePoint;
    using std::chrono::microseconds;

    TaskMonitor monitor;
    const auto index_result = monitor.add("control", microseconds{1000});
    CHECK(index_result.is_ok());
    const std::size_t index = index_result.value();
    CHECK(index < TaskMonitor::MAX_TASKS);
    CHECK_EQ(monitor.count(), 1U);

    const TaskHealth *health = monitor.health(index);
    CHECK(health != nullptr);

    const TimePoint origin{};
    monitor.begin(index, origin + microseconds{10000});
    monitor.end(index, origin + microseconds{10300});
    CHECK_EQ(health->runs, 1U);
    CHECK_EQ(health->last_duration.count(), 300);
    CHECK_EQ(health->max_duration.count(), 300);

    // 正常 1 ms 周期
    monitor.begin(index, origin + microseconds{11000});
    monitor.end(index, origin + microseconds{11100});
    CHECK_EQ(health->overruns, 0U);
    CHECK_EQ(health->last_interval.count(), 1000);

    // 2 ms 才执行一次,超过 1.5 倍周期
    monitor.begin(index, origin + microseconds{13000});
    monitor.end(index, origin + microseconds{13050});
    CHECK_EQ(health->overruns, 1U);
    CHECK_EQ(health->last_interval.count(), 2000);
    CHECK_EQ(health->max_interval.count(), 2000);
    CHECK_EQ(health->max_duration.count(), 300);

    CHECK(monitor.health(TaskMonitor::MAX_TASKS) == nullptr);

    // 表满:再注册返回 Overflow
    while (monitor.count() < TaskMonitor::MAX_TASKS)
    {
        const auto extra = monitor.add("extra", microseconds{1000});
        CHECK(extra.is_ok());
    }
    const auto overflow = monitor.add("overflow", microseconds{1000});
    CHECK(!overflow.is_ok());
    CHECK(overflow.status().code == unimux::core::StatusCode::Overflow);

    monitor.reset();
    CHECK_EQ(monitor.count(), 0U);
}

// ---------- 看门狗监督 ----------

class FakeWatchdog final : public unimux::pal::WatchdogPort
{
public:
    unimux::core::Status init(unimux::core::Duration) noexcept override
    {
        running_ = true;
        return unimux::core::Ok;
    }

    unimux::core::Status kick() noexcept override
    {
        ++kicks;
        return unimux::core::Ok;
    }

    bool is_running() const noexcept override
    {
        return running_;
    }

    int kicks{0};

private:
    bool running_{false};
};

struct MissProbe
{
    std::uint32_t calls{0U};
    std::uint32_t bits{0U};
};

void on_miss(void *context, std::uint32_t bits) noexcept
{
    auto &probe = *static_cast<MissProbe *>(context);
    ++probe.calls;
    probe.bits = bits;
}

void test_watchdog_supervisor()
{
    using unimux::core::TimePoint;
    using std::chrono::milliseconds;

    FakeWatchdog watchdog;
    CHECK(watchdog.init(milliseconds{100}).is_ok());
    CHECK(watchdog.is_running());

    WatchdogSupervisor supervisor;
    MissProbe probe;

    // 空名字与非正期限被拒绝
    CHECK(!supervisor.add(nullptr, milliseconds{10}).is_ok());
    CHECK(!supervisor.add("bad", milliseconds{0}).is_ok());

    const auto control = supervisor.add("control", milliseconds{10});
    const auto sample = supervisor.add("sample", milliseconds{20});
    const auto comms = supervisor.add("comms", milliseconds{50});
    CHECK(control.is_ok());
    CHECK(sample.is_ok());
    CHECK(comms.is_ok());
    CHECK_EQ(supervisor.count(), 3U);

    const TimePoint origin{};
    supervisor.heartbeat(control.value(), origin);
    supervisor.heartbeat(sample.value(), origin);
    supervisor.heartbeat(comms.value(), origin);

    // 全部在期限内:喂狗
    CHECK(supervisor.update(origin + milliseconds{5}, watchdog, {&on_miss, &probe}));
    CHECK_EQ(watchdog.kicks, 1);
    CHECK_EQ(probe.calls, 0U);

    // control 超期:不喂狗,on_miss 收到它的位
    supervisor.heartbeat(sample.value(), origin + milliseconds{5});
    supervisor.heartbeat(comms.value(), origin + milliseconds{5});
    CHECK(!supervisor.update(origin + milliseconds{15}, watchdog, {&on_miss, &probe}));
    CHECK_EQ(watchdog.kicks, 1);
    CHECK_EQ(probe.calls, 1U);
    CHECK_EQ(probe.bits, 0x1U);
    CHECK_EQ(supervisor.last_missed(), 0x1U);

    // 补报到之后恢复喂狗
    supervisor.heartbeat(control.value(), origin + milliseconds{15});
    supervisor.heartbeat(sample.value(), origin + milliseconds{15});
    supervisor.heartbeat(comms.value(), origin + milliseconds{15});
    CHECK(supervisor.update(origin + milliseconds{16}, watchdog, {&on_miss, &probe}));
    CHECK_EQ(watchdog.kicks, 2);
    CHECK_EQ(supervisor.last_missed(), 0U);

    // 空回调也能用:超期时只是不通知
    supervisor.heartbeat(control.value(), origin + milliseconds{16});
    supervisor.heartbeat(sample.value(), origin + milliseconds{16});
    supervisor.heartbeat(comms.value(), origin + milliseconds{16});
    CHECK(!supervisor.update(origin + milliseconds{100}, watchdog, {}));
    CHECK_EQ(watchdog.kicks, 2);

    // 从未报到的任务视为超期
    WatchdogSupervisor fresh;
    CHECK(fresh.add("never", milliseconds{10}).is_ok());
    CHECK(!fresh.update(origin, watchdog, {}));
    CHECK_EQ(watchdog.kicks, 2);

    // 表满返回 Overflow
    while (supervisor.count() < WatchdogSupervisor::MAX_TASKS)
    {
        CHECK(supervisor.add("extra", milliseconds{10}).is_ok());
    }
    CHECK(supervisor.add("overflow", milliseconds{10}).status().code ==
          unimux::core::StatusCode::Overflow);

    supervisor.reset();
    CHECK_EQ(supervisor.count(), 0U);
    CHECK_EQ(supervisor.last_missed(), 0U);
}

// ---------- 采样调度 ----------

struct SampleProbe
{
    int imu_calls{0};
    int tof_calls{0};
    bool imu_valid{true};
};

bool sample_imu(void *context, unimux::core::TimePoint) noexcept
{
    auto &probe = *static_cast<SampleProbe *>(context);
    ++probe.imu_calls;
    return probe.imu_valid;
}

bool sample_tof(void *context, unimux::core::TimePoint) noexcept
{
    auto &probe = *static_cast<SampleProbe *>(context);
    ++probe.tof_calls;
    return true;
}

void test_sample_service()
{
    using unimux::core::TimePoint;
    using std::chrono::milliseconds;

    SampleProbe probe;
    SampleService service;

    // 空回调、零周期被拒绝
    const auto bad_callback =
        service.add({"bad", milliseconds{1}, milliseconds{20}}, {});
    CHECK(!bad_callback.is_ok());
    CHECK(bad_callback.status().code == unimux::core::StatusCode::InvalidArgument);
    const auto bad_period =
        service.add({"bad", milliseconds{0}, milliseconds{20}}, {&sample_imu, &probe});
    CHECK(!bad_period.is_ok());
    CHECK(bad_period.status().code == unimux::core::StatusCode::InvalidArgument);
    CHECK_EQ(service.count(), 0U);
    CHECK(!service.all_online(TimePoint{}));

    const auto imu_result =
        service.add({"imu", milliseconds{1}, milliseconds{20}}, {&sample_imu, &probe});
    const auto tof_result =
        service.add({"tof", milliseconds{10}, milliseconds{100}}, {&sample_tof, &probe});
    CHECK(imu_result.is_ok());
    CHECK(tof_result.is_ok());
    const std::size_t imu = imu_result.value();
    const std::size_t tof = tof_result.value();
    CHECK_EQ(imu, 0U);
    CHECK_EQ(tof, 1U);

    // start 之前不采样
    service.step(TimePoint{});
    CHECK_EQ(probe.imu_calls, 0);

    // 1 ms 任务:1 ms 通道每拍一次,10 ms 通道每 10 拍一次;start 后第一拍立即到期
    TimePoint now{};
    service.start(now);
    for (int i = 0; i <= 20; ++i)
    {
        now = TimePoint{} + milliseconds{i};
        service.step(now);
    }
    CHECK_EQ(probe.imu_calls, 21);
    CHECK_EQ(probe.tof_calls, 3);
    CHECK_EQ(service.health(imu)->samples, 21U);
    CHECK_EQ(service.health(tof)->samples, 3U);
    CHECK(service.is_online(imu, now));
    CHECK(service.is_online(tof, now));
    CHECK(service.all_online(now));

    // 回调失败不刷新在线时间,也不增加样本数
    probe.imu_valid = false;
    for (int i = 21; i <= 30; ++i)
    {
        now = TimePoint{} + milliseconds{i};
        service.step(now);
    }
    CHECK_EQ(service.health(imu)->samples, 21U);
    CHECK(service.is_online(imu, now));

    // 超过 timeout 判为离线;ToF 仍在更新
    now = TimePoint{} + milliseconds{41};
    service.step(now);
    CHECK(!service.is_online(imu, now));
    CHECK(service.is_online(tof, now));
    CHECK(!service.all_online(now));

    // 越界下标安全返回
    CHECK(service.health(SampleService::MAX_CHANNELS) == nullptr);
    CHECK(!service.is_online(SampleService::MAX_CHANNELS, now));

    // 表满拒绝新通道
    while (service.count() < SampleService::MAX_CHANNELS)
    {
        const auto extra =
            service.add({"extra", milliseconds{1}, milliseconds{20}}, {&sample_tof, &probe});
        CHECK(extra.is_ok());
    }
    const auto overflow =
        service.add({"extra", milliseconds{1}, milliseconds{20}}, {&sample_tof, &probe});
    CHECK(!overflow.is_ok());
    CHECK(overflow.status().code == unimux::core::StatusCode::Overflow);

    service.reset();
    CHECK_EQ(service.count(), 0U);
    CHECK(service.health(imu) == nullptr);
}

// ---------- 故障汇总 ----------

struct HealthProbe
{
    bool faulty{false};
};

bool health_check(void *context, unimux::core::TimePoint) noexcept
{
    return static_cast<HealthProbe *>(context)->faulty;
}

void test_health_service()
{
    using unimux::core::TimePoint;
    using std::chrono::milliseconds;

    HealthProbe probe;
    HealthService service;

    CHECK(service.is_ok());
    CHECK(service.state(0) == nullptr);
    const auto bad_callback = service.add({"bad", milliseconds{0}, false}, {});
    CHECK(!bad_callback.is_ok());
    CHECK(bad_callback.status().code == unimux::core::StatusCode::InvalidArgument);
    CHECK_EQ(service.count(), 0U);

    const auto imu_result =
        service.add({"imu", milliseconds{10}, false}, {&health_check, &probe});
    const auto can_result =
        service.add({"can", milliseconds{0}, true}, {&health_check, &probe});
    CHECK(imu_result.is_ok());
    CHECK(can_result.is_ok());
    const std::size_t imu = imu_result.value();
    const std::size_t can = can_result.value();
    CHECK_EQ(imu, 0U);
    CHECK_EQ(can, 1U);
    CHECK(service.is_ok());

    // 锁存源立即置位;去抖源连续故障满 10 ms 才置位
    probe.faulty = true;
    service.update(TimePoint{});
    CHECK_EQ(service.faults(), 0x2U);
    CHECK(service.state(can)->is_faulty);
    CHECK_EQ(service.state(can)->triggers, 1U);
    CHECK(!service.state(imu)->is_faulty);

    service.update(TimePoint{} + milliseconds{5});
    CHECK(!service.state(imu)->is_faulty);

    // 中途恢复一次,去抖重新计时
    probe.faulty = false;
    service.update(TimePoint{} + milliseconds{8});
    CHECK_EQ(service.faults(), 0x2U);

    probe.faulty = true;
    service.update(TimePoint{} + milliseconds{10});
    CHECK(!service.state(imu)->is_faulty);
    service.update(TimePoint{} + milliseconds{20});
    CHECK_EQ(service.faults(), 0x3U);
    CHECK_EQ(service.state(imu)->triggers, 1U);

    // 条件消失:未锁存立即撤销,锁存保持
    probe.faulty = false;
    service.update(TimePoint{} + milliseconds{21});
    CHECK_EQ(service.faults(), 0x2U);
    CHECK(!service.state(imu)->is_faulty);

    // 人工清除锁存;未锁存的故障不受影响
    service.clear_latched(TimePoint{} + milliseconds{22});
    CHECK(service.is_ok());
    CHECK(!service.state(can)->is_faulty);

    // 条件仍为故障:锁存源立即重新置位,去抖源重新等满
    probe.faulty = true;
    service.update(TimePoint{} + milliseconds{23});
    CHECK_EQ(service.faults(), 0x2U);
    service.update(TimePoint{} + milliseconds{32});
    CHECK(!service.state(imu)->is_faulty);
    service.update(TimePoint{} + milliseconds{33});
    CHECK_EQ(service.faults(), 0x3U);

    // clear_latched 不清未锁存故障
    service.clear_latched(TimePoint{} + milliseconds{34});
    CHECK_EQ(service.faults(), 0x1U);

    probe.faulty = false;
    service.update(TimePoint{} + milliseconds{35});
    CHECK(service.is_ok());

    // 越界下标与表满
    CHECK(service.state(HealthService::MAX_SOURCES) == nullptr);
    while (service.count() < HealthService::MAX_SOURCES)
    {
        const auto extra =
            service.add({"extra", milliseconds{0}, false}, {&health_check, &probe});
        CHECK(extra.is_ok());
    }
    const auto overflow =
        service.add({"extra", milliseconds{0}, false}, {&health_check, &probe});
    CHECK(!overflow.is_ok());
    CHECK(overflow.status().code == unimux::core::StatusCode::Overflow);

    service.reset();
    CHECK_EQ(service.count(), 0U);
    CHECK(service.is_ok());
}

struct FaultProbe
{
    std::uint32_t calls{0U};
    std::uint32_t last_bits{0U};
};

void on_fault(void *context, std::uint32_t bits) noexcept
{
    auto &probe = *static_cast<FaultProbe *>(context);
    ++probe.calls;
    probe.last_bits = bits;
}

void test_health_fault_callback()
{
    using unimux::core::TimePoint;
    using std::chrono::milliseconds;

    HealthProbe probe;
    FaultProbe faults;
    HealthService service;
    service.set_on_fault({&on_fault, &faults});

    const auto imu_result =
        service.add({"imu", milliseconds{10}, false}, {&health_check, &probe});
    const auto can_result =
        service.add({"can", milliseconds{0}, true}, {&health_check, &probe});
    CHECK(imu_result.is_ok());
    CHECK(can_result.is_ok());

    // 无故障时不通知
    service.update(TimePoint{});
    CHECK_EQ(faults.calls, 0U);

    // 故障字从 0 变成非 0:通知一次,带当前故障字
    probe.faulty = true;
    service.update(TimePoint{});
    CHECK_EQ(faults.calls, 1U);
    CHECK_EQ(faults.last_bits, 0x2U);

    // 已有故障时新增故障位不再通知
    service.update(TimePoint{} + milliseconds{20});
    CHECK_EQ(service.faults(), 0x3U);
    CHECK_EQ(faults.calls, 1U);

    // 全部恢复后再次故障:重新通知
    probe.faulty = false;
    service.update(TimePoint{} + milliseconds{21});
    service.clear_latched(TimePoint{} + milliseconds{22});
    CHECK(service.is_ok());
    probe.faulty = true;
    service.update(TimePoint{} + milliseconds{23});
    CHECK_EQ(faults.calls, 2U);
    CHECK_EQ(faults.last_bits, 0x2U);

    // 解绑后不再通知
    service.set_on_fault(nullptr);
    probe.faulty = false;
    service.update(TimePoint{} + milliseconds{24});
    service.clear_latched(TimePoint{} + milliseconds{25});
    CHECK(service.is_ok());
    probe.faulty = true;
    service.update(TimePoint{} + milliseconds{26});
    CHECK_EQ(service.faults(), 0x2U);
    CHECK_EQ(faults.calls, 2U);
}

int main()
{
    TEST_SECTION("snapshot");
    test_snapshot();
    TEST_SECTION("sample_queue");
    test_sample_queue();
    TEST_SECTION("command_queue");
    test_command_queue();
    TEST_SECTION("sample_service");
    test_sample_service();
    TEST_SECTION("health_service");
    test_health_service();
    TEST_SECTION("health_fault_callback");
    test_health_fault_callback();
    TEST_SECTION("task_monitor");
    test_task_monitor();
    TEST_SECTION("watchdog_supervisor");
    test_watchdog_supervisor();
    return thmtest::summary();
}
