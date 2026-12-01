# motion.hpp

一维运动规划的公共定义。本文件不生成轨迹，只提供轨迹对象共用的状态、约束、求解状态、分段恒 jerk 内核和限变化率工具。

## 数据契约

| 类型 | 字段 | 说明 |
|---|---|---|
| `MotionState` | `position`、`velocity`、`acceleration` | 任一时刻的完整状态。带加速度是因为 S 曲线和刹停必须知道当前加速度 |
| `MotionSample` | `state`、`jerk` | 采样输出。`jerk` 是段的属性，不参与状态连续性判断 |
| `KinematicLimits` | `max_velocity`、`max_acceleration` | 梯形与在线重规划使用 |
| `JerkLimits` | 再加 `max_jerk` | S 曲线使用 |
| `MotionRange` | `min_position`、`max_position` | 只在刹停和在线重规划时检查 |

限制结构按算法分开定义，避免梯形收到 `max_jerk` 却静默忽略。单位随机构而定：平移是 m、m/s、m/s²、m/s³，旋转是 rad、rad/s、rad/s²、rad/s³。时间为秒。角度轨迹内部使用连续展开角，不对位置执行 `wrap_pi()`；选择最短转角属于请求生成逻辑。

## PlanStatus

| 值 | 含义 |
|---|---|
| `ok` | 求解成功 |
| `invalid_argument` | 参数非有限、上限非正、时长非正 |
| `unsupported_boundary` | 该轨迹明确不支持这组边界，例如 S 曲线收到非零初速 |
| `infeasible` | 数学上做不到，例如初速度过大刹不住 |
| `numerical_failure` | 有限输入但中间计算溢出或失去精度 |

这是数学求解结果，不是设备故障码，因此放在 Algorithm 内部，不扩展成系统错误中心。轨迹生成是“数值失败返回 NaN”约定的例外：一个 NaN 无法区分“参数写错”和“物理上做不到”。采样函数仍遵守原约定，无效轨迹返回全 NaN 样本。

## 分段恒 jerk 内核

`PiecewiseTrajectory<Capacity>` 是梯形和 S 曲线共用的运动学内核。每段只保存：

```text
duration、start_displacement、start_velocity、start_acceleration、jerk
```

段内相对时间 `u` 的解析解：

```text
a(u) = a0 + j·u
v(u) = v0 + a0·u + j·u²/2
p(u) = p0 + v0·u + a0·u²/2 + j·u³/6
```

接口：

| 操作 | 作用 |
|---|---|
| `reset(initial)` | 设置起点状态并清空所有段 |
| `append(duration, start_acceleration, jerk)` | 追加一段，位置和速度由上一段终点自动推出 |
| `sample(time)` | 纯查询，时间截断到 `[0, duration]` |
| `duration()` / `segment_count()` / `is_valid()` | 读取总时长、段数与有效性 |
| `end_state()` | 终点状态 |

关键约定：

- **只保证段间位置和速度连续**，不检查加速度是否连续。梯形的加速度允许在切换点跳变，S 曲线由构造者自己保证连续。
- **不保证 jerk 有界**。零时长段在 `append` 时直接跳过，不产生除零。
- 阶段边界取**右侧段**的加速度和 jerk，保证同一点只有一个定义。
- `time < 0` 返回起点状态和零 jerk；`time >= duration` 返回终点状态和零 jerk，这是有界区间的截断约定。终点加速度取末段的解析值，静止到静止的轨迹类在终点把速度与加速度归零后再对外输出。
- 零段的轨迹（零位移）是有效的保持轨迹，`sample` 恒返回起点状态。
- 参数非有限、容量不足或累加溢出时 `append` 返回 `false`，已有内容不变。
- 固定容量 `std::array`，无堆分配。

## RateLimiter

连续标量指令的限变化率，限制的是每秒变化量而不是幅值。

```text
max_step = max_rate · dt
value += clamp(target - value, -max_step, +max_step)
```

| 操作 | 说明 |
|---|---|
| `update(target, dt)` | 返回本拍允许的输出；目标非有限、`dt` 非有限或 `dt <= 0` 时返回 NaN 且状态不变 |
| `reset(value)` | 直接设置当前输出 |
| `value()` / `max_rate()` | 读取状态与配置 |
| `set_max_rate(max_rate)` | 验证后修改配置 |

上升和下降使用同一个速率。需要“刹车比加速快”时再扩展成两个参数，现在不提前加。

和相邻概念的区别：低通是指数逼近，永远差一点；输出限幅限制幅值，不限制变化速度；`RateLimiter` 限制变化速度，斜率恒定，到点就停。

## 示例

```cpp
RateLimiter speed_ramp{3.0f};                  // 每秒最多变 3 m/s
const float target = speed_ramp.update(stick_speed, 0.001f);

PiecewiseTrajectory<3> trajectory;
trajectory.reset(MotionState{0.0f, 0.0f, 0.0f});
trajectory.append(2.0f, 1.0f, 0.0f);           // 加速 2 s
trajectory.append(3.0f, 0.0f, 0.0f);           // 匀速 3 s
trajectory.append(2.0f, -1.0f, 0.0f);          // 减速 2 s
const MotionSample sample = trajectory.sample(1.5f);
```

## 验证

- 段内 `a/v/p` 与解析式一致，段间位置和速度连续
- 阶段边界取右侧段的值
- 负时间、恰好终点、超过终点的截断行为
- 零时长段被跳过，零位移轨迹是有效保持
- 容量不足和中间溢出时 `append` 拒绝且不修改
- `RateLimiter` 每拍变化不超过 `max_rate * dt`，一步可达时直接到位
- 非有限目标、非有限 `dt`、非正 `dt` 都返回 NaN 且状态不变
