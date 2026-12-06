# motion_collector.hpp

把多个 IMU 通道源合并成一条 `MotionSample` 流。

## 为什么需要它

分体式装配里加速度、角速度、磁力计可能来自三颗不同芯片，采样率和采样时刻都不同；一体式驱动的读法（一次总线事务读全）又和它们不一样。`MotionSample` 本身只有一个时间戳和一组 `fresh`，塞不下「三路各自独立」这件事。

所以拆成两层：

- **`MotionChannelSource`**：按通道读，一颗纯磁力计只覆写 `read_mag`，其余默认 `Unsupported`。
- **`MotionCollector`**：每拍把各通道的最新读数收进来，合并成一帧，并用 `fresh` 标出「本次新到」的通道。

`fresh` 的语义是「这一次新读到的」，不是「曾经有过」。这是让滤波器按各通道真实 ODR 更新的前提：磁力计 100 Hz + 采集 1 kHz 时，900 次采集里 `mag` 不在 `fresh` 里，就不会被以 1 kHz 重复喂给姿态估计。

## 接口

```cpp
class MotionCollector
{
public:
    static constexpr std::size_t kMaxSources = 4;

    struct Config
    {
        core::Duration accel_stale{core::ms{50}};
        core::Duration gyro_stale{core::ms{50}};
        core::Duration mag_stale{core::ms{200}};
    };

    MotionCollector() noexcept = default;
    explicit MotionCollector(const Config &config) noexcept;

    core::Result<std::size_t> add(MotionChannelSource &source) noexcept;
    core::Result<std::size_t> add(MotionSource &source) noexcept;

    core::Status poll(core::TimePoint now) noexcept;
    const MotionSample &sample() const noexcept;
};
```

## 两种源

| 源 | 读法 | 收集器怎么处理 |
|---|---|---|
| `MotionChannelSource` | 按通道，每通道一次 | 直接问三个通道 |
| `MotionSource` | 一次事务读全 | 内部适配器每拍只调一次 `read()`，三个通道从这次结果里切片 |

第二条很关键：一体式芯片的一次突发读给出的是**时间对齐**的一组读数，拆成三次独立读反而破坏时间一致性并多付两次总线事务。适配器是私有实现细节，不给 `MotionChannelSource` 增加任何钩子。

## 合并规则

1. 先让所有一体式适配器各读一次。
2. 每个通道向所有源要一次读数，**只保留时间戳最新的那份**（同一个通道被多个源提供时也成立）。
3. 该通道距 `now` 超过对应 `stale` → 从 `fresh` 里摘掉（值保留，只是不再声称新鲜）。
4. `sample().timestamp` 取陀螺的采样时刻：姿态按陀螺积分，取三通道里最新的那个会让状态显得比它实际积分的数据更新，`expire()` 的过期判断随之偏晚。陀螺从未读到过时退化为最新通道的时刻。
5. `sample().is_valid` 只表示结构可用：至少有一个通道读到过值。新鲜度由 `fresh` 表达，两者不混用——上层靠 `is_valid` 区分「来源出错」与「这一拍没有新数据」。
6. 没有任何通道拿到新数据 → `poll()` 返回 `NotReady`。

## 用法

```cpp
device::BMI088 bmi{spi, gpio, clock, cfg, &exti, accel_drdy, gyro_drdy};
device::IST8310 mag{i2c, cfg};          // 只实现 read_mag

device::MotionCollector collector;
(void)collector.add(bmi);               // 一体式 / 每通道都行(BMI088 两种都实现)
(void)collector.add(mag);

// 控制任务里,每拍一次
collector.poll(now);
attitude.update(collector.sample());
```

## 已知取舍

- **采集比通道 ODR 慢会丢样本**：每通道只保留最新一份，没有队列。多速率下丢一帧对低通性质的滤波器影响可忽略，但要保证 `poll()` 频率 ≥ 最快通道的 ODR，并把 `AttitudeParams` 的速率填成实际投喂率。
- **`fresh` 是隐式状态**：一体式驱动若读到 9 轴却忘了把 `Mag` 加进 `fresh`，磁力计会被静默忽略。

## 验证

`Tests/Device/device_tests.cpp` 的 `IMU collector` 段：

- 混合装配：一体式 + 独立磁力计，`fresh` 同时含三通道；
- 一体式源每拍只读一次（哪怕收集器问了三个通道）；
- 磁力计超过 `mag_stale` 后从 `fresh` 摘掉，姿态所需的陀螺仍在；
- 只有磁力计时 `is_valid == true`（结构可用），`fresh` 里没有陀螺；
- 磁力计时间戳比陀螺新时，`sample().timestamp` 仍是陀螺时刻；
- 空装配、源读失败都返回 `NotReady`；
- 槽位用尽返回 `Overflow`。
