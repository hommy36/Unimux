# pid.hpp

位置式 PID。微分对测量值，积分限幅加饱和停止积分，输出在内部限幅。

## 结构

| 成员 | 含义 |
|---|---|
| `kp_` / `ki_` / `kd_` | 比例、积分、微分增益，公开可改 |
| `output_min_` / `output_max_` | 输出限幅，构造后一般不改 |
| `update(target, measurement, dt)` | 输入目标值和测量值，返回控制量 |
| `set_integral_limit(min, max)` | 单独收紧积分限幅，默认等于输出限幅 |
| `set_derivative_filter(cutoff_hz)` | 启用微分滤波并设置截止频率 |
| `reset()` | 清空积分和微分历史 |

构造参数：`PID{kp, ki, kd, output_min, output_max}`。微分滤波默认关闭，D 直接用原始微分。

## 计算顺序

```cpp
error = target - measurement
P = kp * error
D = 一阶低通( -kd * (feedback - last_feedback_) / dt )
output = P + I + D
```

- **微分先行**：微分作用在测量值上，不改目标值。目标阶跃时 D 不产生冲击，测量值突变时才有。
- **第一拍 D = 0**：没有上一拍测量值，不硬造微分。
- **微分滤波默认关闭**：需要时调 `set_derivative_filter(cutoff_hz)`，内部用 `FirstOrderLowPass` 过滤 D。

## 抗饱和

先算未限幅输出：

```cpp
if (output >= output_max && error > 0) 冻结积分
if (output <= output_min && error < 0) 冻结积分
```

误差还在往饱和方向推时停止积分，误差一反向就恢复积分。积分本身另外限幅在 `[integral_min_, integral_max_]`，默认等于输出限幅。

## 行为约定

- `dt <= 0` 触发断言。
- 目标值或测量值非有限时返回 NaN，不更新积分和微分历史。故障交给调用方处理，PID 不隐藏。
- `reset()` 后积分归零，下一拍 D 重新从 0 开始。
- `set_derivative_filter()` 会重置微分滤波的状态，改完的第一拍 D 从 0 收敛。
- PID 内部不做死区、输入输出滤波、输出偏移和前馈。滤波用 `Signal/Filter/`，前馈和死区在 Module 里叠加。

## 示例

```cpp
PID speed_pid{5.0f, 0.5f, 0.01f, -20.0f, 20.0f};
const float current_ref = speed_pid.update(target_rpm, measured_rpm, 0.001f);
```

## 验证

- 只有 P 时输出等于 `kp * error`
- 输出限幅生效
- 持续同向误差时积分停在限幅
- 误差反向后输出立刻离开限幅
- 目标值阶跃不产生微分冲击
- 测量值跳变产生正确极性的微分
- 降低微分滤波截止频率会明显削弱微分脉冲
- `reset()` 清空历史
- 非有限输入返回 NaN 且不改状态
