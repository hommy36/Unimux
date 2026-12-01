# s_curve.hpp

七段有界 jerk 的静止到静止轨迹 `SCurveTrajectory`，以及从任意状态的有界 jerk 刹停。

jerk 序列固定为：

```text
+J, 0, -J, 0, -J, 0, +J
```

对应时长 `tj, ta, tj, tv, tj, ta, tj`。相邻段之间加速度连续，jerk 只在段边界跳变。

## 能力边界

| 能力 | 支持 | 说明 |
|---|---|---|
| 静止到静止 | 是 | 对称 V/A/J 上限 |
| 带初速度直达目标 | 否 | 返回 `unsupported_boundary` 不在本类，调用方应使用梯形或先刹停 |
| 从可行状态刹停 | 是 | `plan_stop`，先把加速度降到零，再对称减速 |
| 非对称加/减速上限 | 否 | 第一版只用对称上限 |
| jerk 有界 | 是 | `HAS_BOUNDED_JERK = true` |

## 静止到静止的求解

符号约定：`L` 为位移，`s = sign(goal - start)`。

先求能达到速度上限的加速半程：

```text
若 V >= A²/J:
    tj = A/J
    ta = V/A - tj
否则:
    tj = sqrt(V/J)
    ta = 0

vp = J·tj·(tj + ta)
Lmin = vp·(2tj + ta)
```

- `L >= Lmin`：保留上述阶段，匀速时长 `tv = (L - Lmin) / vp`。
- `L < Lmin`：没有匀速段，重新求峰值：

```text
若 L <= 2A³/J²:
    tj = cbrt(L/(2J))
    ta = 0
否则:
    tj = A/J
    ta = (sqrt(tj² + 4L/A) - 3tj)/2
```

三个分支分别对应：能达到速度和加速度上限、只达到加速度上限、两者都达不到。

## 段构造

加速半程：

| 段 | 起点加速度 | jerk | 时长 |
|---|---|---|---|
| 1 | 0 | `+sJ` | `tj` |
| 2 | `s·A_peak` | 0 | `ta` |
| 3 | `s·A_peak` | `-sJ` | `tj` |

其中 `A_peak = J·tj`。减速半程是镜像：`0 / -sJ`、`-s·A_peak / 0`、`-s·A_peak / +sJ`。零时长段在追加时直接跳过。

位置和速度由内核逐段积分得到，终点残差只用于发现公式错误。

## 刹停

`plan_stop(MotionState, JerkLimits, out)` 要求整段满足速度、加速度与 jerk 上限。若撤去初始加速度的过程中速度必然超限，则返回 `PlanStatus::Infeasible`。求解分两步。

1. 若当前加速度非零，以 `-sign(a0)·J` 把加速度降到零，时长 `|a0|/J`。
2. 从零加速度出发，用 `-sign(v)J, 0, +sign(v)J` 对称减速：

```text
若 |v| >= A²/J:
    tj = A/J
    ta = |v|/A - tj
否则:
    tj = sqrt(|v|/J)
    ta = 0
```

速度为零且加速度为零时得到零时长保持。初始加速度超过上限返回 `infeasible`，不尝试削峰。

停止位置由当前状态决定，可能越出原目标。需要检查运动范围时由上层完成。

## 采样

- `time < 0` 返回起点状态。
- `0 <= time < duration` 返回对应段的解析值，边界取右侧段。
- `time >= duration` 返回终点保持状态，速度、加速度、jerk 都为零。

## 数值处理

- `A²/J`、`A³/J²`、`tj² + 4L/A` 等中间量都检查有限性，避免直接形成 `A³`、`J²` 的大乘积。
- 判据附近的微小负时长按 `1e-6` 容差归零，较大的负值返回 `numerical_failure`。
- 终点位置容差 `1e-4·max(1, |goal|)`，速度容差 `1e-3·max(1, V)`。

## 与梯形的区别

- 梯形每段加速度恒定，段边界加速度可以跳变，整体 jerk 无界。
- S 曲线加速度连续，段内 jerk 恒为 `±J` 或 0，适合对冲击敏感的机构。
- 同样的距离和速度上限下，S 曲线时长更长，因为加速和减速都要额外花时间把加速度建立和撤掉。

## 示例

```cpp
JerkLimits limits{2.0f, 1.0f, 4.0f};        // 2 m/s，1 m/s²，4 m/s³

SCurveTrajectory trajectory;
if (SCurveTrajectory::plan(0.0f, 10.0f, limits, trajectory) != PlanStatus::Ok) {
    // 参数或数值问题
}
const MotionSample reference = trajectory.sample(elapsed_s);
```

## 验证

- 长行程：`tj`、`ta`、`tv` 三段边界值与解析式一致，匀速段速度等于上限
- 中距离：有 `ta` 无 `tv`，时长与峰值速度符合重解公式
- 极短行程：`tj = cbrt(L/(2J))`，加速度上限不参与
- 正反方向对称
- 零距离保持
- 刹停：零加速度、带初始加速度、静止刹停、初始加速度超限
- 终端速度、加速度为零
- 非法上限、非有限输入、失败后旧轨迹不变
