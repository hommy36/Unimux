# 采样调度

`SampleService` 管理多路设备的轮询采样：按各自周期触发，记录每路最后一次有效样本。
它不认识设备类型，也不知道数据去向：读什么由回调决定，读到的数据由回调写进
`SampleQueue` 或 `Snapshot`。

## 1. 接口

```cpp
struct SampleChannelConfig
{
    const char *name;
    core::Duration period;     // 采样周期
    core::Duration timeout;    // 多久没有有效样本判为离线
};

struct SampleHealth
{
    const char *name;
    core::TimePoint last_sample;
    std::uint32_t samples;
    bool has_data;
};

class SampleService
{
public:
    using SampleFunction = core::Callback<bool(core::TimePoint)>;

    [[nodiscard]] core::Result<std::size_t> add(const SampleChannelConfig &config,
                                                SampleFunction function) noexcept;
    void start(core::TimePoint now) noexcept;
    void step(core::TimePoint now) noexcept;

    bool is_online(std::size_t index, core::TimePoint now) const noexcept;
    bool all_online(core::TimePoint now) const noexcept;
    const SampleHealth *health(std::size_t index) const noexcept;
    std::size_t count() const noexcept;
    void reset() noexcept;
};
```

| 成员 | 说明 |
|---|---|
| `add(...)` | 返回通道下标；空回调、空名字或周期/超时非正返回 `InvalidArgument`，表已满返回 `Overflow` |
| `start(now)` | 建立采样节拍；之后第一拍立即到期 |
| `step(now)` | 采集任务每拍调用；`start` 之前不动作 |
| `is_online(i, now)` | 有过有效样本且未超过 `timeout` |
| `all_online(now)` | 至少登记一路，且全部在线 |
| `health(i)` | 只读的累计统计，越界返回 `nullptr` |

## 2. 节拍

每路按绝对节拍推进：`last_call += (elapsed / period) * period`。
任务抖动或某一拍被跳过时，不会补发多次采样，也不会累积漂移。
`step` 的调用间隔必须不大于最小采样周期，否则实际频率会被任务周期限制。

## 3. 回调

```cpp
bool sample_imu(void *context, core::TimePoint now)
{
    auto &robot = *static_cast<Robot *>(context);
    const auto result = robot.imu.read(now);
    if (!result.is_ok())
    {
        // 未初始化或总线事务失败,这一拍没有有效样本
        return false;
    }
    const device::MotionSample &sample = result.value();
    if (!sample.is_valid)
    {
        return false;
    }
    return robot.imu_samples.push(sample);
}
```

- 返回 `true` 才刷新 `last_sample` 和 `samples`
- 返回 `false` 表示这一拍没有有效样本，例如设备没出新帧；不单独计错误，超时由
  `is_online` 反映
- 回调里只做读取和发布，不做恢复、不做业务判断

## 4. 装配

```cpp
system::SampleService sampler;

// add 成功时带通道下标；空回调、空名字或周期/超时非正返回 InvalidArgument，表已满返回 Overflow
const auto imu_channel = sampler.add({"imu", 1ms, 20ms}, {&Robot::sample_imu, this});
const auto tof_channel = sampler.add({"tof", 10ms, 150ms}, {&Robot::sample_tof, this});
if (!imu_channel.is_ok() || !tof_channel.is_ok())
{
    // 注册失败,通道下标不可用
}
sampler.start(now);

// 1 kHz 采集任务
sampler.step(now);

// 控制任务
while (imu_samples.pop(sample))
{
    if (!attitude.update(sample).is_ok())
    {
        // 样本无效或滤波器拒绝输入
    }
}
attitude.expire(now);

// 状态灯、Health
if (!sampler.all_online(now)) { /* 离线处理 */ }
```

- CAN 主动上报的设备（功率计、CAN 型 ToF）不进这张表，由路由器 `feed()` 直接写快照
- 恢复流程不在本服务内，后续由 Module/Health 依据 `health()` 编排
- `SampleService` 的状态快照可跨任务读取。`Runtime::samples()` 返回按值快照,读取遇到并发发布时返回 `Busy`

## 5. 验证

主机测试覆盖：`start` 前不采样、1 ms/10 ms 两路节拍、回调失败不刷新在线、
超时离线、越界下标、表满拒绝和 `reset`。
