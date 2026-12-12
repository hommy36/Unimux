// System 层验证:快照、样本队列、命令队列、采样调度和任务统计的语义。
#include "unimux/system/communication/command_queue.hpp"
#include "unimux/system/communication/sample_queue.hpp"
#include "unimux/system/communication/snapshot.hpp"
#include "unimux/system/diagnostics/task_monitor.hpp"
#include "unimux/system/health/health_service.hpp"
#include "unimux/system/params/param_store.hpp"
#include "unimux/system/sampling/sample_service.hpp"
#include "unimux/system/watchdog_supervisor.hpp"
#include "test_check.hpp"

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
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

    // 注册后立刻可读:快照是默认帧
    const auto initial = monitor.health(index);
    CHECK(initial.is_ok());
    CHECK_EQ(initial.value().runs, 0U);
    CHECK(initial.value().name != nullptr);

    const TimePoint origin{};
    monitor.begin(index, origin + microseconds{10000});
    monitor.end(index, origin + microseconds{10300});
    {
        const auto health = monitor.health(index);
        CHECK(health.is_ok());
        CHECK_EQ(health.value().runs, 1U);
        CHECK_EQ(health.value().last_duration.count(), 300);
        CHECK_EQ(health.value().max_duration.count(), 300);
    }

    // 正常 1 ms 周期
    monitor.begin(index, origin + microseconds{11000});
    monitor.end(index, origin + microseconds{11100});
    {
        const auto health = monitor.health(index);
        CHECK(health.is_ok());
        CHECK_EQ(health.value().overruns, 0U);
        CHECK_EQ(health.value().last_interval.count(), 1000);
    }

    // 2 ms 才执行一次,超过 1.5 倍周期
    monitor.begin(index, origin + microseconds{13000});
    monitor.end(index, origin + microseconds{13050});
    {
        const auto health = monitor.health(index);
        CHECK(health.is_ok());
        CHECK_EQ(health.value().overruns, 1U);
        CHECK_EQ(health.value().last_interval.count(), 2000);
        CHECK_EQ(health.value().max_interval.count(), 2000);
        CHECK_EQ(health.value().max_duration.count(), 300);
    }

    // 快照按值返回:读者手里的副本不会被后续 begin / end 改掉
    const auto held = monitor.health(index);
    CHECK(held.is_ok());
    CHECK_EQ(held.value().runs, 3U);
    monitor.begin(index, origin + microseconds{14000});
    monitor.end(index, origin + microseconds{14100});
    CHECK_EQ(held.value().runs, 3U);
    CHECK_EQ(monitor.health(index).value().runs, 4U);

    // 越界下标:OutOfRange
    const auto out_of_range = monitor.health(TaskMonitor::MAX_TASKS);
    CHECK(!out_of_range.is_ok());
    CHECK(out_of_range.status().code == unimux::core::StatusCode::OutOfRange);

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

// 并发读写:写者不停 begin / end,读者不停取快照。
// 任何一份返回的快照都必须是某一帧的完整副本,不能是半更新。
void test_task_monitor_concurrent()
{
    using unimux::core::TimePoint;
    using std::chrono::microseconds;

    TaskMonitor monitor;
    const auto index_result = monitor.add("control", microseconds{1000});
    CHECK(index_result.is_ok());
    const std::size_t index = index_result.value();

    std::atomic<bool> stop{false};
    std::atomic<int> snapshots{0};
    std::atomic<int> torn{0};

    std::thread writer([&]
                       {
        TimePoint now{};
        while (!stop.load(std::memory_order_acquire))
        {
            now += microseconds{1000};
            monitor.begin(index, now);
            now += microseconds{300};
            monitor.end(index, now);
        }
    });

    std::thread reader([&]
                       {
        while (!stop.load(std::memory_order_acquire))
        {
            const auto health = monitor.health(index);
            if (!health.is_ok())
            {
                continue;    // Busy:写者正在发布,这一轮没有稳定帧
            }
            const TaskHealth &task = health.value();
            snapshots.fetch_add(1);
            // begin 同时写 start 与 last_start,end 不动它们:同一帧里两者必然相等;
            // 峰值也不小于最近一次的值。半更新会破坏其中至少一条。
            if (task.start != task.last_start || task.last_duration > task.max_duration ||
                task.last_interval > task.max_interval)
            {
                torn.fetch_add(1);
            }
        }
    });

    std::this_thread::sleep_for(std::chrono::milliseconds{50});
    stop.store(true, std::memory_order_release);
    writer.join();
    reader.join();

    CHECK(snapshots.load() > 0);
    CHECK_EQ(torn.load(), 0);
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

    // 已有故障时新增故障位同样通知:否则后续故障会悄悄丢掉
    service.update(TimePoint{} + milliseconds{20});
    CHECK_EQ(service.faults(), 0x3U);
    CHECK_EQ(faults.calls, 2U);
    CHECK_EQ(faults.last_bits, 0x3U);

    // 全部恢复后再次故障:重新通知
    probe.faulty = false;
    service.update(TimePoint{} + milliseconds{21});
    service.clear_latched(TimePoint{} + milliseconds{22});
    CHECK(service.is_ok());
    probe.faulty = true;
    service.update(TimePoint{} + milliseconds{23});
    CHECK_EQ(faults.calls, 3U);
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
    CHECK_EQ(faults.calls, 3U);
}

// ---------- 参数仓库 ----------

class FakeFlash final : public unimux::pal::FlashPort
{
public:
    static constexpr std::size_t SIZE = 1024U;
    static constexpr std::size_t ERASE_UNIT = 256U;
    static constexpr std::size_t WRITE_UNIT = 8U;

    FakeFlash() noexcept
    {
        std::memset(storage_, 0xFF, sizeof(storage_));
    }

    unimux::core::Status erase(std::size_t offset, std::size_t size) noexcept override
    {
        if (offset % ERASE_UNIT != 0U || size % ERASE_UNIT != 0U || offset + size > SIZE)
        {
            return {unimux::core::StatusCode::OutOfRange, unimux::core::Source::Pal};
        }
        std::memset(storage_ + offset, 0xFF, size);
        return unimux::core::Ok;
    }

    unimux::core::Status write(std::size_t offset, const std::uint8_t *data,
                               std::size_t size) noexcept override
    {
        if (offset % WRITE_UNIT != 0U || size % WRITE_UNIT != 0U || offset + size > SIZE)
        {
            return {unimux::core::StatusCode::OutOfRange, unimux::core::Source::Pal};
        }
        std::memcpy(storage_ + offset, data, size);
        return unimux::core::Ok;
    }

    unimux::core::Status read(std::size_t offset, std::uint8_t *data,
                              std::size_t size) const noexcept override
    {
        if (offset % WRITE_UNIT != 0U || size % WRITE_UNIT != 0U || offset + size > SIZE)
        {
            return {unimux::core::StatusCode::OutOfRange, unimux::core::Source::Pal};
        }
        std::memcpy(data, storage_ + offset, size);
        return unimux::core::Ok;
    }

    unimux::core::Result<unimux::pal::EraseUnit> erase_unit_at(std::size_t offset) const noexcept override
    {
        if (offset >= SIZE)
        {
            return {unimux::core::StatusCode::OutOfRange, unimux::core::Source::Pal};
        }
        return unimux::pal::EraseUnit{(offset / ERASE_UNIT) * ERASE_UNIT, ERASE_UNIT};
    }

    std::size_t write_unit() const noexcept override
    {
        return WRITE_UNIT;
    }

    std::size_t size() const noexcept override
    {
        return SIZE;
    }

    std::uint8_t storage_[SIZE]{};
};

void test_param_store()
{
    using unimux::core::StatusCode;

    float kp = 1.0F;
    float limit = 10.0F;
    float bias = 0.0F;

    ParamStore store;

    // 缺项与非法范围被拒绝,不占表
    CHECK(store.add(Param<float>{nullptr, &kp, 0.0F, 1.0F}).status().code ==
          StatusCode::InvalidArgument);
    CHECK(store.add(Param<float>{"", &kp, 0.0F, 1.0F}).status().code ==
          StatusCode::InvalidArgument);
    CHECK(store.add(Param<float>{"kp", nullptr, 0.0F, 1.0F}).status().code ==
          StatusCode::InvalidArgument);
    CHECK(store.add(Param<float>{"kp", &kp, 2.0F, 1.0F}).status().code ==
          StatusCode::InvalidArgument);
    CHECK_EQ(store.count(), 0U);

    const auto kp_index = store.add(Param<float>{"kp", &kp, 0.0F, 5.0F});
    const auto limit_index = store.add(Param<float>{"limit", &limit, -20.0F, 20.0F});
    const auto bias_index = store.add(Param<float>{"bias", &bias, -1.0F, 1.0F});
    CHECK(kp_index.is_ok());
    CHECK(limit_index.is_ok());
    CHECK(bias_index.is_ok());
    CHECK_EQ(store.count(), 3U);

    // 名字重复与非 float 类型
    CHECK(store.add(Param<float>{"kp", &kp, 0.0F, 5.0F}).status().code == StatusCode::Busy);
    std::int32_t counter = 0;
    CHECK(store.add(Param<std::int32_t>{"counter", &counter, 0, 10}).status().code ==
          StatusCode::Unsupported);

    CHECK_EQ(store.find("limit").value(), 1U);
    CHECK(store.find("missing").status().code == StatusCode::OutOfRange);
    CHECK(std::string_view{store.name(0U)} == "kp");
    CHECK(store.name(ParamStore::MAX_PARAMS) == nullptr);

    // 写入直接改到真实变量,越界值被钳位
    CHECK(store.set_float(kp_index.value(), 3.5F).is_ok());
    CHECK_EQ(kp, 3.5F);
    CHECK(store.set_float(kp_index.value(), 99.0F).is_ok());
    CHECK_EQ(kp, 5.0F);
    CHECK(store.set_float(limit_index.value(), -99.0F).is_ok());
    CHECK_EQ(limit, -20.0F);
    CHECK(store.set_float(bias_index.value(), 0.25F).is_ok());
    CHECK_EQ(bias, 0.25F);

    CHECK(store.set_float(ParamStore::MAX_PARAMS, 1.0F).code == StatusCode::OutOfRange);
    CHECK(store.set_float(kp_index.value(), std::numeric_limits<float>::quiet_NaN()).code ==
          StatusCode::InvalidArgument);
    CHECK(store.get_float(ParamStore::MAX_PARAMS).status().code == StatusCode::OutOfRange);
    CHECK_EQ(store.get_float(kp_index.value()).value(), 5.0F);

    FakeFlash flash;

    // 空白 Flash 里没有镜像
    CHECK(store.load(flash, 0U).code == StatusCode::NotReady);
    // offset 必须是擦除单元的起点
    CHECK(store.save(flash, 4U).code == StatusCode::InvalidArgument);
    CHECK(store.save(flash, FakeFlash::SIZE).code == StatusCode::OutOfRange);
    CHECK(store.save(flash, 0U).is_ok());

    // 断电重启:值改掉再从 Flash 恢复
    kp = 0.0F;
    limit = 0.0F;
    bias = 0.0F;
    CHECK(store.load(flash, 0U).is_ok());
    CHECK_EQ(kp, 5.0F);
    CHECK_EQ(limit, -20.0F);
    CHECK_EQ(bias, 0.25F);

    // 镜像被改坏:校验和不符,不动变量
    kp = 1.0F;
    flash.storage_[ParamStore::HEADER_BYTES + 5U] ^= 0xFFU;
    CHECK(store.load(flash, 0U).code == StatusCode::ChecksumError);
    CHECK_EQ(kp, 1.0F);

    // 名字对不上:整幅拒绝,一条都不恢复
    CHECK(store.save(flash, 0U).is_ok());
    ParamStore renamed;
    float other = 0.0F;
    CHECK(renamed.add(Param<float>{"kp_renamed", &other, 0.0F, 5.0F}).is_ok());
    CHECK(renamed.add(Param<float>{"limit", &other, -20.0F, 20.0F}).is_ok());
    CHECK(renamed.add(Param<float>{"bias", &other, -1.0F, 1.0F}).is_ok());
    CHECK(renamed.load(flash, 0U).code == StatusCode::InvalidArgument);
    CHECK_EQ(other, 0.0F);

    // 条目数对不上同样拒绝
    ParamStore fewer;
    CHECK(fewer.add(Param<float>{"kp", &other, 0.0F, 5.0F}).is_ok());
    CHECK(fewer.load(flash, 0U).code == StatusCode::InvalidArgument);
    CHECK_EQ(other, 0.0F);

    // 参数含 NaN:save() 在擦除 Flash 前直接拒绝
    float poisoned = std::numeric_limits<float>::quiet_NaN();
    ParamStore poisoner;
    CHECK(poisoner.add(Param<float>{"kp", &poisoned, 0.0F, 5.0F}).is_ok());
    CHECK(poisoner.save(flash, 0U).code == StatusCode::InvalidArgument);

    // 即使外部把含 NaN 的合法 CRC 镜像直接写进 Flash,load() 也要整幅拒绝
    float valid_kp = 2.0F;
    ParamStore writer;
    CHECK(writer.add(Param<float>{"kp", &valid_kp, 0.0F, 5.0F}).is_ok());
    CHECK(writer.save(flash, 0U).is_ok());
    {
        // Header(16B: magic, version, count, crc32) + Entry(8B: name_hash, float) = 24B
        constexpr std::size_t PADDED = ParamStore::HEADER_BYTES + ParamStore::ENTRY_BYTES;
        constexpr std::size_t VALUE_OFFSET = ParamStore::HEADER_BYTES + 4U;
        const std::uint32_t nan_bits = 0x7FC0'0000U;
        std::memcpy(flash.storage_ + VALUE_OFFSET, &nan_bits, sizeof(nan_bits));
        std::memset(flash.storage_ + 12U, 0, 4U);
        std::uint32_t crc = 0xFFFF'FFFFU;
        for (std::size_t i = 0U; i < PADDED; ++i)
        {
            crc ^= flash.storage_[i];
            for (int bit = 0; bit < 8; ++bit)
            {
                crc = (crc >> 1U) ^ (0xEDB8'8320U & (0U - (crc & 1U)));
            }
        }
        crc = ~crc;
        std::memcpy(flash.storage_ + 12U, &crc, sizeof(crc));
    }

    float target = 1.0F;
    ParamStore victim;
    CHECK(victim.add(Param<float>{"kp", &target, 0.0F, 5.0F}).is_ok());
    CHECK(victim.load(flash, 0U).code == StatusCode::InvalidArgument);
    CHECK_EQ(target, 1.0F);

    // 双槽掉电安全保存/加载:交替写入、高序号优先、新槽损坏时回退旧槽
    {
        FakeFlash dual_flash;
        float a = 1.5F;
        float b = -2.5F;
        ParamStore dual;
        CHECK(dual.add(Param<float>{"a", &a, -10.0F, 10.0F}).is_ok());
        CHECK(dual.add(Param<float>{"b", &b, -10.0F, 10.0F}).is_ok());
        constexpr std::size_t SLOT_A = 0U;
        constexpr std::size_t SLOT_B = FakeFlash::ERASE_UNIT;

        CHECK(dual.save_redundant(dual_flash, SLOT_A, SLOT_B).is_ok());
        a = 3.25F;
        b = 4.75F;
        CHECK(dual.save_redundant(dual_flash, SLOT_A, SLOT_B).is_ok());

        a = 0.0F;
        b = 0.0F;
        CHECK(dual.load_redundant(dual_flash, SLOT_A, SLOT_B).is_ok());
        CHECK_EQ(a, 3.25F);
        CHECK_EQ(b, 4.75F);

        // 模拟第二次写入(SLOT_B)掉电半写损坏:应自动回退到 SLOT_A 的旧版本
        dual_flash.storage_[SLOT_B + 24U] ^= 0x5AU;
        a = 0.0F;
        b = 0.0F;
        CHECK(dual.load_redundant(dual_flash, SLOT_A, SLOT_B).is_ok());
        CHECK_EQ(a, 1.5F);
        CHECK_EQ(b, -2.5F);
    }

    // HealthService::clear_latched() 只清 latch=true 的槽位,不破坏非锁存槽位的去抖计时
    {
        using unimux::core::TimePoint;
        using std::chrono::milliseconds;
        HealthProbe p_latch{true};
        HealthProbe p_debounce{true};
        HealthService health;
        const auto latched = health.add({"latched", milliseconds{0}, true}, {&health_check, &p_latch});
        const auto transient =
            health.add({"transient", milliseconds{10}, false}, {&health_check, &p_debounce});
        CHECK(latched.is_ok());
        CHECK(transient.is_ok());
        health.update(TimePoint{milliseconds{0}});
        CHECK_EQ(health.faults(), (1U << latched.value()));
        health.update(TimePoint{milliseconds{5}});
        p_latch.faulty = false;
        health.clear_latched(TimePoint{milliseconds{5}});
        CHECK_EQ(health.faults(), 0U);
        // transient 从 t=0 就开始去抖,到 t=10 ms 应直接置位,而不是被 clear_latched() 打断重算
        health.update(TimePoint{milliseconds{10}});
        CHECK_EQ(health.faults(), (1U << transient.value()));
    }

    // WatchdogSupervisor: 业务任务一直 Busy 饿死时按基线/上次启动时间判超时,且 missed 时清 kick_status
    {
        using unimux::core::TimePoint;
        using std::chrono::milliseconds;
        WatchdogSupervisor sup;
        const auto slot = sup.add("starved", milliseconds{5});
        CHECK(slot.is_ok());
        struct DummyWatchdog final : unimux::pal::WatchdogPort
        {
            unimux::core::Status init(unimux::core::Duration) noexcept override { return unimux::core::Ok; }
            unimux::core::Status kick() noexcept override
            {
                return {unimux::core::StatusCode::PlatformError, unimux::core::Source::Pal};
            }
            bool is_running() const noexcept override { return true; }
        } wd;
        sup.set_baseline(TimePoint{milliseconds{10}});
        // 标记任务进入 Busy(heartbeat) 但永不完成
        sup.heartbeat(slot.value(), TimePoint{milliseconds{10}});
        unimux::core::Status kick_status{unimux::core::StatusCode::PlatformError,
                                         unimux::core::Source::Pal};
        const bool kicked = sup.update(TimePoint{milliseconds{20}}, wd, {}, &kick_status);
        CHECK(!kicked);
        CHECK_EQ(sup.last_missed(), (1U << slot.value()));
        CHECK(kick_status.is_ok());
    }

    // SampleService::reset() 应连同已发布的健康状态一起重置
    {
        using unimux::core::TimePoint;
        using std::chrono::milliseconds;
        SampleProbe sp;
        SampleService svc;
        const auto id = svc.add({"imu", milliseconds{1}, milliseconds{10}}, {&sample_imu, &sp});
        CHECK(id.is_ok());
        svc.start(TimePoint{milliseconds{1}});
        svc.step(TimePoint{milliseconds{1}});
        CHECK(svc.snapshot().is_ok());
        CHECK(svc.snapshot().value().is_online(id.value(), TimePoint{milliseconds{2}}));
        svc.reset();
        CHECK(svc.snapshot().is_ok());
        CHECK(!svc.snapshot().value().is_online(id.value(), TimePoint{milliseconds{2}}));
    }

    // 表满
    ParamStore full;
    static char names[ParamStore::MAX_PARAMS][8]{};
    float shared = 0.0F;
    for (std::size_t index = 0U; index < ParamStore::MAX_PARAMS; ++index)
    {
        std::snprintf(names[index], sizeof(names[index]), "p%u", static_cast<unsigned>(index));
        CHECK(full.add(Param<float>{names[index], &shared, -1.0F, 1.0F}).is_ok());
    }
    CHECK(full.add(Param<float>{"overflow", &shared, -1.0F, 1.0F}).status().code ==
          StatusCode::Overflow);

    store.reset();
    CHECK_EQ(store.count(), 0U);
    CHECK(store.name(0U) == nullptr);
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
    TEST_SECTION("task_monitor_concurrent");
    test_task_monitor_concurrent();
    TEST_SECTION("watchdog_supervisor");
    test_watchdog_supervisor();
    TEST_SECTION("param_store");
    test_param_store();
    return thmtest::summary();
}
