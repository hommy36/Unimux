# 故障汇总

`HealthService` 把不同设备的故障条件收集成统一故障字。和 `SampleService` 一样，
它不认识设备类型：每个源只登记一个"当前是否故障"的回调，去抖和锁存由服务统一处理。

## 1. 接口

```cpp
struct HealthSourceConfig
{
    const char *name;
    core::Duration debounce;    // 连续故障多久才置位;0 表示立即
    bool latch;                 // 置位后保持到 clear_latched()
};

struct HealthState
{
    const char *name;
    core::TimePoint since;      // 当前状态的起始时刻
    std::uint32_t triggers;     // 累计置位次数
    bool is_faulty;
};

class HealthService
{
public:
    using CheckFunction = core::Callback<bool(core::TimePoint)>;

    [[nodiscard]] core::Result<std::size_t> add(const HealthSourceConfig &config,
                                                CheckFunction check) noexcept;
    void update(core::TimePoint now) noexcept;
    void set_on_fault(FaultHandler handler) noexcept;

    std::uint32_t faults() const noexcept;    // bit i 对应第 i 个注册源
    bool is_ok() const noexcept;
    const HealthState *state(std::size_t index) const noexcept;
    std::size_t count() const noexcept;

    void clear_latched(core::TimePoint now) noexcept;
    void reset() noexcept;
};
```

| 成员 | 说明 |
|---|---|
| `add(...)` | 返回源下标；空回调、空名字或负去抖返回 `InvalidArgument`，表已满返回 `Overflow` |
| `update(now)` | 每拍调用，回调返回 true 表示故障 |
| `faults()` | 统一故障字，bit i 对应注册顺序 |
| `is_ok()` | 故障字为 0 |
| `clear_latched(now)` | 清除锁存故障，重新开始去抖；未锁存的不受影响 |

## 2. 去抖与锁存

- 去抖：条件连续成立达到 `debounce` 才置位；中途恢复则重新计时。
  用于过滤 CAN 丢帧、ToF 瞬时越界这类抖动。
- 锁存：置位后保持，直到 `clear_latched()`。用于通信错误、超限等
  需要人工或上层确认的故障。
- 锁存源清除后如果条件仍成立，会按新的去抖周期重新置位。
- 位宽由 `MAX_SOURCES` 决定，故障字是 32 位。
- 通知：`set_on_fault()` 绑定的回调在每次 `update()` 让故障字出现新增位时调用一次，收到整幅故障字。已有故障位未清时新增另一位同样通知；只看「0 变成非 0」会让后续故障悄悄丢掉。，故障字是 32 位。

## 3. 装配

```cpp
system::HealthService health;

// add 成功时带源下标；空回调、空名字或负去抖返回 InvalidArgument，表已满返回 Overflow
const auto imu_source = health.add({"imu", 20ms, false}, {&Robot::imu_faulty, this});
const auto attitude_source = health.add({"attitude", 50ms, false}, {&Robot::attitude_invalid, this});
const auto can_source = health.add({"can", 10ms, true}, {&Robot::can_faulty, this});
const auto rc_source = health.add({"rc", 50ms, false}, {&Robot::rc_faulty, this});
if (!imu_source.is_ok() || !attitude_source.is_ok() ||
    !can_source.is_ok() || !rc_source.is_ok())
{
    // 注册失败,源下标不可用
}

// 采集任务或安全任务每拍
health.update(now);

if (!health.is_ok())
{
    // 暂停运动、换灯色、上报遥测
}

// 人工确认后
health.clear_latched(now);
```

回调把现有信息翻译成"是否故障"，例如：

```cpp
bool Robot::imu_faulty(void *context, core::TimePoint now) noexcept
{
    auto &robot = *static_cast<Robot *>(context);
    return !robot.sampler.is_online(robot.imu_channel, now) ||
           !robot.attitude.state().is_valid;
}
```

## 4. 边界

- 不负责恢复：重初始化、断电重启、总线复位由设备和固件编排
- 不做安全动作：暂停、失能、切模式由应用决定
- `update` 只在同一个任务里调用；跨任务查看故障字时，由项目用 `Snapshot` 发布

## 5. 验证

主机测试覆盖：去抖计时与中途恢复重新计时、锁存保持、`clear_latched` 不影响
未锁存故障、故障字位映射、越界下标、表满、`reset` 与故障通知（含已有故障时新增位）。
