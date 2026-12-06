# quintic.hpp

五次多项式边界插值 `QuinticTrajectory`。给定起点、终点和**外部指定的时长**，生成一条满足两端位置、速度、加速度的解析轨迹。

它解决的是“边界条件”问题，不是“约束满足”问题：不选时长、不校验速度/加速度/jerk 上限，也不保证位置单调。

## 接口

```cpp
static PlanStatus plan(MotionState start, MotionState goal, float duration,
                       QuinticTrajectory& out) noexcept;

MotionSample sample(float time) const noexcept;
float duration() const noexcept;
MotionState end_state() const noexcept;
bool is_valid() const noexcept;

static constexpr bool HAS_BOUNDED_JERK = true;
```

`HAS_BOUNDED_JERK = true` 只表示段内 jerk 是二次多项式、在闭区间上有限，**不代表满足某个 jerk 上限**。与其他动作拼接时 jerk 是否连续，取决于两侧加速度是否一致。

## 系数

令 `τ = t / T`，局部位移写成：

```text
p(τ) = p0 + c1·τ + c2·τ² + c3·τ³ + c4·τ⁴ + c5·τ⁵
c1 = v0·T
c2 = a0·T²/2

D = (p1 - p0) - c1 - c2
V = v1·T - c1 - 2c2
A = a1·T² - 2c2

c3 = 10D - 4V + A/2
c4 = -15D + 7V - A
c5 = 6D - 3V + A/2
```

速度、加速度、jerk 分别乘 `1/T`、`1/T²`、`1/T³`：

```text
v(τ) = (c1 + 2c2τ + 3c3τ² + 4c4τ³ + 5c5τ⁴) / T
a(τ) = (2c2 + 6c3τ + 12c4τ² + 20c5τ³) / T²
j(τ) = (6c3 + 24c4τ + 60c5τ²) / T³
```

静止到静止时的峰值：

```text
v_peak = (15/8)·L/T       = 1.875·L/T
a_peak = (10/√3)·L/T²     ≈ 5.7735·L/T²
j_peak = 60·L/T³
```

反过来，如果要求峰值速度不超过 `v_max`，可以取 `T >= 1.875·L/v_max`。这是使用建议，不是接口行为。

## 采样

- `time < 0` 返回起点状态。
- `0 <= time < duration` 返回多项式值。
- `time >= duration` 返回终点边界状态，jerk 置零。

终点加速度**不会**被归零：它是边界条件的一部分。例如终点要求 `a1 = 0.5`，轨迹结束后采样仍返回 0.5。需要停止前馈时由上层决定接续哪条轨迹，或显式使用静止到静止的轨迹。

## 失败条件

| 情况 | 返回 |
|---|---|
| 起终状态非有限、时长非有限或 `<= 0` | `invalid_argument` |
| 系数或中间量溢出 | `numerical_failure` |
| 终点边界残差超过容差 | `numerical_failure` |

终点残差容差：位置 `1e-4·max(1, |p1|)`，速度与加速度 `1e-3·max(1, |v1|)` / `1e-3·max(1, |a1|)`。它只用于发现公式错误，不用于验证运动限制。

失败时 `out` 保持原内容。默认构造得到无效轨迹，`sample` 返回全 NaN。

## 与梯形、S 曲线的区别

| 项目 | 梯形 | S 曲线 | 五次 |
|---|---|---|---|
| 时间来源 | 由 V/A 算出 | 由 V/A/J 算出 | 外部给定 |
| 边界 | 两端静止或带初速 | 两端静止 | 任意位置/速度/加速度 |
| 运动限制 | 速度、加速度 | 速度、加速度、jerk | 不检查 |
| 单调性 | 是 | 是 | 不保证 |

## 示例

```cpp
// 0.8 s 内从静止到静止走 1.2 个单位
QuinticTrajectory swing;
if (QuinticTrajectory::plan(MotionState{0.0f, 0.0f, 0.0f},
                            MotionState{1.2f, 0.0f, 0.0f}, 0.8f, swing) != PlanStatus::Ok) {
    // 参数或数值问题
}
const MotionSample reference = swing.sample(elapsed_s);
```

## 验证

- 静止到静止：中点位置 0.5，峰值速度 1.875，峰值加速度 `10/√3`
- 任意边界：起点和终点的位置、速度、加速度逐项满足
- 解析导数在区间内求出的极值与预期一致
- 负时间、终端截断
- 非法时长、非有限状态、失败后旧轨迹不变
