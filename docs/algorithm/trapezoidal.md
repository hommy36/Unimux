# trapezoidal.hpp

加速度受限的一维点到点轨迹 `TrapezoidalTrajectory`。把边界条件变成一个最多四段的**恒加速度解析轨迹**，按时间采样，而不是逐拍积分。

## 能力边界

| 能力 | 支持 | 说明 |
|---|---|---|
| 静止到静止 | 是 | 长距离梯形，短距离三角形，零距离保持 |
| 带初速度直达目标 | 是 | 同向或反向；反向会先刹停再折返 |
| 从任意状态刹停 | 是 | `plan_stop`，停止位置由速度和加速度上限决定 |
| jerk 有界 | 否 | `HAS_BOUNDED_JERK = false`，段间加速度允许跳变 |
| 位置范围约束 | 否 | 第一版由上层检查 |
| 末速度非零 | 否 | 终点固定为静止 |

## 接口

```cpp
static PlanStatus plan(float start, float goal, KinematicLimits limits,
                       TrapezoidalTrajectory& out) noexcept;

static PlanStatus plan(MotionState start, float goal, KinematicLimits limits,
                       TrapezoidalTrajectory& out) noexcept;

static PlanStatus plan_stop(MotionState start, KinematicLimits limits,
                            TrapezoidalTrajectory& out) noexcept;

MotionSample sample(float time) const noexcept;
float duration() const noexcept;
MotionState end_state() const noexcept;
bool is_valid() const noexcept;
```

`out` 只在返回 `PlanStatus::Ok` 时被写入；失败时旧内容原样保留。默认构造得到无效轨迹，`sample` 返回全 NaN。

`plan(MotionState, ...)` 只使用位置和速度。**起始加速度不参与求解**：梯形族在段间本来就允许加速度跳变，新轨迹的第一段会按需要重新设定加速度。需要加速度连续的接续请用 S 曲线。

## 静止到静止

设位移 `L = |goal - start|`，速度上限 `V`，加速度上限 `A`。

长距离条件 `L >= V²/A`：

```text
ta = V / A
tc = (L - V²/A) / V
td = ta
```

短距离退化为三角形：

```text
vp = sqrt(A · L)
ta = td = vp / A
tc = 0
```

零时长段在构建时直接跳过，因此三角形天然只有两段。

## 带初速度直达

沿目标方向的速度分量记为 `v0`，刹车距离 `ds = v0² / (2A)`。

- `v0 < 0`（背离目标）：先以 `A` 刹停，刹车过程会越过起点，再从停止位置执行一次静止到静止的规划。最多需要四段。
- `v0 >= 0`：若 `L < ds`，返回 `infeasible`，不会偷偷越过目标再回来。
- `L >= ds` 时先求峰值速度：

```text
vp = sqrt(A · L + 0.5 · v0²)
```

- `vp <= V`：加速到 `vp` 再减速，两段。
- `vp > V`：加速到 `V`、匀速、再减速，三段。当前速度已超过 `V` 时返回 `infeasible`，因为梯形无法从超速状态平滑接管。

这里的 `infeasible` 是设计的一部分：是否接受“先冲出去再返回”由调用方决定，在线规划器据此选择刹车或拒绝。

## 刹停

```text
duration = |v| / A
位移 = v² / (2A) · sign(v)
```

速度为零时得到零时长保持轨迹，停止位置就是当前位置。

## 采样

- `time < 0` 返回起点状态（可能带非零速度）。
- `0 <= time < duration` 返回对应段的解析值。段边界取右侧段的加速度。
- `time >= duration` 返回**终点保持状态**：位置为目标，速度和加速度都为零。这一步很关键，否则末段的非零加速度会在轨迹结束后一直作为前馈输出。

`sample` 是纯查询，不修改轨迹，也不依赖调用周期。

## 数值处理

- 上限必须有限且大于零，否则返回 `invalid_argument`。
- 计算中检查 `V²/A`、`A·L`、峰值速度等中间量是否有限，溢出返回 `numerical_failure`。
- 终点残差只用于发现公式错误：位置容差 `1e-4 · max(1, |goal|)`，速度容差 `1e-3 · max(1, V)`。残差超限返回 `numerical_failure`，不会把剩余速度硬钉成零来掩盖问题。
- 位移接近刹车距离时，峰值速度被钳到不小于当前速度，避免浮点误差产生负的加速时长。

## 示例

```cpp
KinematicLimits limits{0.5f, 2.0f};        // 0.5 m/s，2 m/s²

TrapezoidalTrajectory lift;
if (TrapezoidalTrajectory::plan(0.0f, 0.3f, limits, lift) != PlanStatus::Ok) {
    // 参数或数值问题
}
const MotionSample reference = lift.sample(elapsed_s);
// reference.state.position / velocity / acceleration 直接给控制器
```

在线使用：

```cpp
TrapezoidalTrajectory stop;
TrapezoidalTrajectory::plan_stop(current_reference, limits, stop);
```

## 验证

- 长行程：加速、匀速、减速三段的边界值与解析式一致
- 短行程：退化三角形，时长 `2·sqrt(L/A)`，峰值 `sqrt(A·L)`
- 零行程：有效保持，`sample` 恒返回起点
- 正反方向对称
- 带初速度：同向直达、峰值不到上限、达到上限、刹车距离不足
- 反向目标：先越过起点刹停，再折返到目标
- 刹停与静止刹停
- 终端采样速度、加速度同时为零
- 非法参数、非有限输入、失败后旧轨迹不变
