# time.hpp

时间点与时长分开表示，精度为微秒，基准是上电时刻。

## SteadyClock

```cpp
struct SteadyClock {
    using duration = std::chrono::microseconds;
    using rep = duration::rep;
    using period = duration::period;
    using time_point = std::chrono::time_point<SteadyClock, duration>;
    static constexpr bool is_steady = true;
};
```

它只是一个标签，不带 `now()`。真正的读时钟能力属于 pal，Core 不实现。这样 Core 不依赖平台，也能在主机测试里用任意构造的时间点。

选微秒的理由：传感器时间戳是微秒级，整数不会引入舍入误差；`int64_t` 微秒可以表示 29 万年。

## Duration 与 TimePoint

```cpp
using Duration = SteadyClock::duration;      // 有符号 64 位微秒
using TimePoint = SteadyClock::time_point;   // 8 字节
```

`TimePoint - TimePoint` 得到 `Duration`，`TimePoint + Duration` 得到 `TimePoint`，这些运算由标准库提供。

不同时钟域应当使用不同的 clock 标签。板间时间戳、RTC 各给一个，跨域相减会编译失败，不需要运行时检查。

## 短别名

```cpp
using sec = std::chrono::seconds;            // 秒
using ms = std::chrono::milliseconds;        // 毫秒
using us = std::chrono::microseconds;        // 微秒，与 core::Duration 是同一个类型
```

字段与接口参数一律是 `core::Duration`（微秒），字面量用短别名写：`core::ms{20}` 会隐式转成 20000 微秒，因为毫秒到微秒是无损换算。反方向不成立，微秒到毫秒要显式换算（`core::to_ms()` 向上取整）。

## is_stale

```cpp
constexpr bool is_stale(TimePoint stamp, TimePoint now, Duration max_age);
```

时间戳超出允许年龄或晚于当前时刻时返回 true。

- `now - stamp == max_age` 时返回 false，边界视为"还没过期"
- `now < stamp` 时返回 true，调用方应把该样本视为无效
- 是否曾收到有效样本由样本的存在性或有效位表示

```cpp
if (is_stale(sample.stamp, now, core::ms{20})) {
    // 20 ms 没有更新
}
```

## TimePoint{} 的含义

`TimePoint{}` 等于上电时刻，是一个合法时间点，不表示"没有数据"。

要表达"还没收到过数据"，用 `std::optional<TimePoint>`，或者在观测结构里另设有效位：

```cpp
struct MotionSample {
    std::optional<TimePoint> stamp;
    float gyro_z;
};
```

否则默认构造的样本会被当成"上电时刻的数据"，`is_stale` 会算出很短的时间差，看起来像新鲜数据。

## 时间从哪来

由 pal 的时钟能力返回 `TimePoint`，例如 DWT 或 tick 换算。Core 只定义类型和比较规则。

测试里不需要真实时钟，直接构造：

```cpp
const TimePoint t0{};
const TimePoint t1 = t0 + core::ms{5};
```

## 常见错误

- 用 `int` 或 `uint32_t` 存毫秒计数，处理回绕时出错。`TimePoint` 本身是 64 位微秒，不会回绕；回绕风险在**来源**：32 位计数必须扩展成 64 位，且扩展要求调用足够频繁（FreeRTOS 后端在 1 kHz 下要求至少每 49.7 天调用一次 `system::now()`）
- 在 Core 或算法里调用系统时钟，破坏可测试性
- 用 `TimePoint{}` 表示无效，导致"上电时的数据"看起来一直新鲜
