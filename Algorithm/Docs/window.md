# window.hpp

固定长度滑动窗口统计。保留最近 `Capacity` 个样本，老样本到期后完全移除。

## 结构

`WindowStatistics<Capacity>` 是模板，容量在编译期确定，内存占用 `Capacity * 4` 字节。

| 成员 | 含义 |
|---|---|
| `update(sample)` | 加入一个样本，窗口满时同时移除最老的 |
| `count()` | 当前窗口内样本数 |
| `is_full()` | 窗口是否已满 |
| `average()` | 窗口均值 |
| `variance()` | 窗口内总体方差，分母为当前样本数 |
| `standard_deviation()` | 标准差 |
| `minimum()` / `maximum()` | 窗口内极值，无样本时返回 NaN |
| `peak_to_peak()` | `maximum - minimum`，无样本时返回 NaN |
| `reset()` | 清空窗口 |

## 实现

环形缓冲加 Welford 增量：

- 未满：标准 Welford 加入，O(1)。
- 已满：先用反向 Welford 移除最老样本，再加入新样本，O(1)。

反向 Welford：

```cpp
next_mean = (n * mean - removed) / (n - 1)
m2 -= (removed - mean) * (removed - next_mean)
```

不用 `sum` 和 `sum_squared`。后者在均值远大于波动时会损失有效位，移除样本后误差还会累积。

min/max 在查询时遍历窗口，O(Capacity)。维护单调队列能做到 O(1) 摊销，但容量在几百以内时收益不值复杂度。若每拍查询 `minimum()` 且容量很大，再考虑缓存。

## 行为约定

- 非有限样本返回 `false`，窗口完全不变。
- 窗口未满时统计基于已有样本，不补零、不等待。
- 方差是窗口内总体方差，分母为当前样本数，不做 `n-1` 校正。窗口本身就是“总体”。
- 无样本时 `average()` 和 `variance()` 返回 0，`minimum()`/`maximum()`/`peak_to_peak()` 返回 NaN。因为 0 可能是合法样本值，而极值没有默认值。
- `Capacity` 为 0 时编译期报错。

## 与另外两个统计的区别

| 类型 | 记忆范围 | 内存 | 用途 |
|---|---|---|---|
| `FullStatistics` | 从开机到现在，等权 | O(1) | 标定、长期噪声评估 |
| `FadeStatistics` | 最近约 `tau` 秒，指数衰减 | O(1) | 运行期短期波动监测 |
| `WindowStatistics` | 最近严格 `Capacity` 个样本 | O(Capacity) | 固定长度抖动、峰峰值 |

## 示例

```cpp
WindowStatistics<50> jitter;    // 最近 50 个周期
for (;;) {
    jitter.update(speed_rpm, 0.001f);
    if (jitter.is_full()) {
        const float ripple = jitter.peak_to_peak();
    }
}
```

## 验证

- 容量 3 加入 `1,2,3,4` 后窗口为 `[2,3,4]`，均值 3，方差 `2/3`
- 移除最老样本后均值、方差、极值都正确
- 容量为 1 时每次更新都完全替换
- 非有限样本被拒绝，窗口不变
- `reset()` 后计数归零
