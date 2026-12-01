# math.hpp

标量工具与容差常量。除特别说明外都是 `constexpr`，编译期可求值。

## 常量

| 常量 | 用途 | 不要用于 |
|---|---|---|
| `ZERO_TOLERANCE` | `is_near_zero` 判零 | 限制除法、判断区间退化 |
| `NORMALIZE_TOLERANCE` | 归一化前的最小模长 | 判断"两个数相等" |
| `ANGLE_TOLERANCE` | `wrap_pi` 在 -π 边界的吸附 | 角度偏差比较 |
| `PI` | 圆周率，来自 `core::units` | 无 |

三个容差数值相同（`1e-6f`），含义不同。合并成一个会重演"小数被当成零"的问题：`1e-8` 作为除数是合法的，作为区间宽度也是合法的。

## wrap_pi

```cpp
float wrap_pi(float rad);
```

把角度归约到 `(-π, π]`。

- 已经在范围内直接返回，不调用 libm。
- 超出范围用 `std::remainder(rad, 2π)` 一次归约。不用循环减 2π：`1e10f` 的 ULP 是 1024，减去 2π 后数值不变，循环永不结束。
- 结果为 `-π` 时返回 `π`，保证区间是半开的。
- 非有限输入返回 NaN。

**不是 `constexpr`**，因为 C++20 的 `std::remainder` 不支持常量求值。需要编译期角度归约时另写，不要为了保留 `constexpr` 退回循环实现。

## angle_diff

```cpp
float angle_diff(float from, float to);
```

等于 `wrap_pi(to - from)`，结果是"从 from 转到 to 的最短角度"，范围 `(-π, π]`。

同样不是 `constexpr`。

## clamp

```cpp
constexpr float clamp(float value, float low, float high);
```

限制到 `[low, high]`，两端都包含。

要求 `low <= high`。传反不会报错，但结果没有意义；`std::clamp` 在同样情况下是未定义行为，这里保持自写版本就是为了避免这一点。

## lerp

```cpp
constexpr float lerp(float a, float b, float t);
```

转发 `std::lerp`。标量和标准库一致：

- `t = 0` 得 `a`，`t = 1` 得 `b`
- `t` 超出 `[0, 1]` 时按线性外推
- 端点异号时不会让 `b - a` 溢出，`lerp(-FLT_MAX, FLT_MAX, 0.5f)` 得 0

不自写公式的原因就是最后一条。

## inverse_lerp

```cpp
constexpr float inverse_lerp(float a, float b, float value);
```

由值反算插值参数：`value == a` 得 0，`value == b` 得 1。

- 只有 `a == b` 才返回 0。窄区间（例如 `1e-7`）是合法区间，按真实宽度计算。
- 结果不夹紧，落在区间外时得到小于 0 或大于 1 的值。

典型用法是量程映射：

```cpp
const float t = inverse_lerp(0.0f, 4095.0f, adc);
const float output = lerp(-1.0f, 1.0f, t);
```

## deadzone

```cpp
constexpr float deadzone(float value, float half_width);
```

绝对值小于 `half_width` 时返回 0，否则原样返回。用于摇杆中位抖动和传感器零点漂移。

`half_width` 是半宽，实际死区是 `2 * half_width`。

## is_near_zero

```cpp
constexpr bool is_near_zero(float value);
```

`|value| < ZERO_TOLERANCE`。

这是绝对阈值，只适合量级接近 1 的数值。判断"两个浮点数是否相等"应该用相对误差，不要把这里的结果当作通用比较。

## 常见错误

- 用 `wrap_pi` 的返回值判断两个角度是否相同：`-π` 与 `π` 表示同一朝向，比较应该用 `angle_diff` 的绝对值。
- 拿 `ZERO_TOLERANCE` 去拦截除数，会拒绝合法的 `1e-8`。
- 把 `inverse_lerp` 的结果直接当 0 到 1 的概率使用，区间外会出现负值或大于 1 的值，需要自己 `clamp`。
