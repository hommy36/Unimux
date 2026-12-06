# online.hpp

轨迹播放与在线重规划。包含两个层次：

- `TrajectoryRunner<T>`：单条轨迹的播放器，只管理时间游标。
- `OnlinePlanner`：在播放器之上，根据当前参考状态重建轨迹，支持中途换目标。

## TrajectoryRunner

模板参数 `T` 由 concept `TrajectoryLike` 约束，只要求 `sample(time)`、`duration()`、`is_valid()`，不要求虚基类或 variant。

| 操作 | 说明 |
|---|---|
| `start(trajectory)` | 验证后按值安装，时间归零；失败时原轨迹和游标不变 |
| `advance(dt, out)` | 推进相对时间并返回样本；超过终端时间后钳住并进入 `finished` |
| `current()` | 最后一次采样 |
| `elapsed()` | 相对时间 |
| `state()` / `is_finished()` | `idle / running / finished` |

约定：

- `idle` 时 `advance` 返回 `invalid_argument`。
- `finished` 后继续 `advance` 只重复终点样本，时间不再增长。
- `dt` 必须有限且非负；`dt = 0` 合法，用于只读取当前样本。
- `is_finished()` 只表示**参考轨迹时间走完**，不代表电机反馈到位。到位判定属于 Module/Application。
- 不提供暂停、变速、自动保持非零终速。冻结时间会让参考速度不连续，时间缩放会改变 v/a/j 的量级。

## OnlinePlanner

内部持有一条 `TrapezoidalTrajectory` 和时间游标，从**上一拍参考状态**重建，而不是从实测状态。

```cpp
struct OnlinePlannerParams
{
    KinematicLimits limits{};
    ReplanPolicy policy{ReplanPolicy::DirectOrStop};
    float replan_tolerance{1.0e-4f};
};
```

| 操作 | 说明 |
|---|---|
| `reset(reference)` | 显式锚定到给定状态，清空目标；之后 `update` 只保持该状态 |
| `set_target(target)` | 从当前参考样本立即求解。成功后安装新轨迹，失败时原轨迹继续执行 |
| `update(dt, out)` | 按时间推进当前轨迹。刹停结束时从静止状态求解后续轨迹 |
| `current()` | 当前参考样本 |
| `is_finished()` | 当前没有待执行的轨迹 |
| `last_status()` | 最近一次求解结果 |

由同一个任务调用 `set_target()` 和 `update()`。中断或其他任务通过数据通道提交目标，由规划任务读取后调用 `set_target()`。

重建使用当前参考位置和速度，允许加速度跳变。`DirectOnly` 直接报告不可达。`DirectOrStop` 在无法直达时先求刹停轨迹，随后从静止状态继续追目标。

### 目标去抖

`set_target` 与当前目标之差不超过 `replan_tolerance` 时直接忽略，避免遥控器或上层的小幅抖动造成每拍重建。容差是绝对位置量，按机构分辨率配置。

## 示例

```cpp
OnlinePlannerParams params;
params.limits = KinematicLimits{0.5f, 2.0f};
params.policy = ReplanPolicy::DirectOrStop;
params.replan_tolerance = 1.0e-4f;

OnlinePlanner planner{params};
planner.reset(MotionState{0.0f, 0.0f, 0.0f});
if (planner.set_target(0.3f) != PlanStatus::Ok) {
    // 处理目标被拒绝的情况
}

// 固定控制周期
MotionSample reference;
if (planner.update(0.001f, reference) != PlanStatus::Ok) {
    // 参数或数值问题,按上层策略处理
}
```

## 边界

- 不接传感器，不做实测到位判断。
- 第一版不做位置范围检查；带 `MotionRange` 的刹停可行性以后单独加。
- 不做多轴同步。多轴可先用标量进度参数统一缩放，再接到单个轴。
- `try_stop` 是数学解，不替代硬件急停、抱闸和故障保护。

## 验证

- Runner：未开始时拒绝推进、无效轨迹拒绝安装、正常播放到终点、完成后保持、非法 `dt` 拒绝
- 在线：未设目标时保持、静止出发到达目标、完成后换目标、容差内抖动不重建
- 运动中途把目标移到身后：先刹停再折返，最终停在目标
- 速度过大且目标太近：`direct_or_stop` 先停再返回，`direct_only` 返回 `infeasible`
- 新目标被拒绝后，旧轨迹继续按控制周期推进
- 非法 `dt`、非有限目标和非有限锚定状态被拒绝
