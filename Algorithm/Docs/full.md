# full.hpp

Welford 在线均值与方差。全历史等权，O(1) 内存，不保存历史样本。

## 结构

| 成员 | 含义 |
|---|---|
| `update(sample)` | 加入一个样本，接受返回 `true` |
| `sample_count()` | 已接受的样本数 |
| `average()` | 当前均值 |
| `minimum()` / `maximum()` | 全历史极值，无样本时返回 NaN |
| `peak_to_peak()` | `maximum - minimum` |
| `variance()` | 样本方差，分母 `n-1` |
| `population_variance()` | 总体方差，分母 `n` |
| `standard_deviation()` | 样本标准差 |
| `average_standard_error()` | 均值标准误差 `std / sqrt(n)` |
| `reset()` | 清空计数、均值和离差平方和 |

## 算法

Welford 递推：

```cpp
n += 1
deviation = sample - average
average += deviation / n
squared_deviation_sum += deviation * (sample - average)
```

不用 `sum(x²)/n - mean²`。后者在均值远大于波动时，两个接近的大数相减会损失有效位，高频传感器数据上尤其明显。

## 行为约定

- 非有限样本返回 `false`，状态完全不变。
- 样本计数到 `uint32_t` 上限后拒绝新样本，不回绕。回绕会让方差分母错乱、均值步长失真。
- 标准差和标准误差基于样本方差（`n-1`），不是总体方差。
- 样本不足 2 个时方差返回 0，不返回 NaN。统计在样本不足时是“尚无结论”，不是“计算失败”。
- 中间量出现非有限值时整次更新作废，保留上一次有效状态。
- 极值随样本单调更新，`reset()` 后清空。无样本时返回 NaN，因为 0 可能是合法样本值。

## 示例

```cpp
FullStatistics stats;
for (float sample : samples) {
    if (stats.update(sample)) {
        // 已接受
    }
}
if (stats.sample_count() >= 100U) {
    const float noise_std = stats.standard_deviation();
}
```

## 验证

- 样本 `1..5` 的均值为 3，样本方差 2.5，总体方差 2
- 单样本时方差为 0，不产生 NaN
- NaN 和 inf 被拒绝，计数与均值不变
- `reset()` 后回到初始状态
- 大均值小波动时方差仍准确（对比朴素公式）
