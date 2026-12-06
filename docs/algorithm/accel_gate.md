# accel_gate.hpp

加速度模长门控 `AccelGate`。决定这一拍的加速度能不能用于姿态修正，不估状态，只做量测有效性判断。

## 接口

```cpp
AccelGate(const AccelGateParams &params = {});

bool update(float accel_norm, float dt);    // 返回这一拍能否使用
bool is_open() const;
float reject_ratio() const;
void reset();
```

输入是加速度模长，不是向量。调用方通常已经算过模长，门控只关心幅值。

## 判据

```
| ‖a‖ − g | / g ≤ 1/cosθ − 1
```

`θ` 是等效倾角刻度，默认 12°，对应阈值约 2.23%。

对横向加速度 `a⊥`：

```
方向误差 = atan(a⊥ / g)
模长误差 = 1/cosθ − 1
```

两者同源，所以用角度给参数更直观。12° 时的实际灵敏度：

| 加速度方向 | 触发门控所需大小 |
|---|---|
| 沿重力（竖直） | 0.22 m/s² |
| 垂直重力（水平） | 2.08 m/s² |

这个不对称是模长判据的固有性质：

```
竖直：‖a‖ = g + a_v       → 相对误差 = a_v / g        （一阶）
水平：‖a‖ = √(g² + a_h²)  → 相对误差 ≈ a_h² / (2g²)   （二阶）
```

除了 0 和 2g，没有哪个阈值能让两者同时相等。竖直方向更敏感，是因为门限按"最大方向误差"（水平情况）标定，竖直属于保守拒绝。

## 为什么不做方向判据

用估计器自己的姿态预测重力方向，再比较测量方向，会自锁：

- 姿态被线加速度带偏
- 方向残差一直很大
- 门控持续拒绝修正
- 姿态再也回不来

旧实现实测过：循环工况下方向误差 12.44°，而模长判据只有 0.01%。所以这里只保留模长。

如果将来要加方向信息，参考方向必须由陀螺传播，不能来自估计器姿态，并且不能阻止姿态回正。

## 迟滞

- 判为污染：立即关门，`trust_time` 清零
- 判为可信：累计连续时间，满 `trust_streak_s` 才重开门
- 迟滞期间返回 `false`，并计入 `reject_ratio`

门在开关之间来回抖动会给估计器内部注入瞬态，实测比多关一会更差。

## 参数

| 参数 | 默认 | 说明 |
|---|---|---|
| `is_enabled` | true | 关闭时恒返回 `true`，不做拦截 |
| `gravity` | 9.80665 | 当地重力，应把加速度计刻度误差一起标进去 |
| `limit_angle_rad` | 0.2094（12°） | 等效倾角门限 |
| `trust_streak_s` | 0.3 | 连续可信多久重开门 |
| `min_norm` | 1.0 | 模长下限，失重/失效 |

构造时校验：`gravity > 0`、`0 < limit_angle < π/2`、`trust_streak >= 0`、`min_norm > 0`。

## 行为

- 模长非有限、小于 `min_norm`、或相对误差超限：关门
- `is_enabled = false`：恒返回 `true`，不统计拒收
- `reject_ratio()`：实际拒收帧数 / 总帧数，包含迟滞等待帧
- `reset()`：开门、清计时器和统计

## 和估计器怎么接

门控在外层决定调用哪个重载：

```cpp
const bool accel_ok = gate.update(accel.length(), dt);

// ESKF
eskf.predict(gyro, dt);
if (accel_ok) eskf.correct_accel(accel);

// Mahony
if (accel_ok) mahony.update(gyro, accel, dt);
else          mahony.update(gyro, dt);

// VQF
vqf.update_gyro(gyro);
if (accel_ok) vqf.update_accel(accel);
```

VQF 官方实现不使用这个门控，它靠 `tauAcc = 3 s` 的二阶低通平滑加速度；是否在外面再加一层由使用方决定。

## 验证

- 静止时开门，拒收比例为 0
- 1.5g 关门
- 竖直 0.25 m/s² 关门，0.20 m/s² 放行
- 水平 2.5 m/s² 关门，2.0 m/s² 放行
- 关门后需连续可信 0.3 s 才重开
- 零模长、非有限输入关门
- `is_enabled = false` 时全部放行
- `reject_ratio` 与 `reset` 统计正确
