# fade.hpp

指数遗忘在线均值与方差。历史权重按 `exp(-dt/tau)` 衰减，给出指数加权总体方差。

## 结构

| 成员 | 含义 |
|---|---|
| `FadeStatistics(tau)` | 构造时给遗忘时间常数，单位秒，必须为正 |
| `update(sample, dt)` | 加入一个样本，`dt` 为距上一样本的时间 |
| `sample_count()` | 已接受的样本数，饱和不回绕 |
| `time_constant_s()` | 当前时间常数 |
| `average()` | 指数加权均值 |
| `variance()` | 指数加权总体方差，不做 `n-1` 校正 |
| `standard_deviation()` | 标准差 |
| `reset()` | 清空均值、方差和计数，保留时间常数 |

## 算法

```cpp
retained = exp(-dt / tau)
alpha = 1 - retained
deviation = sample - average
average += alpha * deviation
variance = retained * (variance + alpha * deviation²)
```

`1 - alpha = exp(-dt/tau)` 保证时间常数是物理秒数，不随采样率变化。和 `FirstOrderLowPass` 的 `1 - exp(-2π fc dt)` 是同一套思路。

## 行为约定

- 首个样本直接作为均值，方差置 0。避免启动阶段被默认零值拉偏。
- 非有限样本返回 `false`，状态不变。
- `dt <= 0` 或非有限属于调用方错误，触发断言。
- 计数达到 `uint32_t` 上限后饱和，不归零。触顶后仍判定为“样本充足”。
- 方差理论非负，浮点舍入产生的极小负值被夹到 0。

## 示例

```cpp
FadeStatistics speed_stats{2.0f};    // 2 秒遗忘
for (;;) {
    const float rpm = read_rpm();
    speed_stats.update(rpm, control_dt);
    if (speed_stats.sample_count() >= 10U) {
        const float jitter = speed_stats.standard_deviation();
    }
}
```

## 验证

- 首样本直接作为均值
- 恒定输入下均值不变、方差趋零
- `tau=1, dt=1` 的阶跃响应等于 `1 - exp(-1)`
- 方差递推与手算值一致
- NaN 被拒绝且不改状态
- `reset()` 保留时间常数
