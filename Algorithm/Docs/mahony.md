# mahony.hpp

Mahony 非线性互补姿态观测器。六轴用重力修正倾斜，九轴再加磁力计修正航向。

## 接口

```cpp
Mahony(const MahonyParams &params = {},
       Quaternion initial_attitude = {},
       Vec3 initial_bias = {});

bool update(const Vec3 &gyro_rads, float dt);                          // 只积分
bool update(const Vec3 &gyro_rads, const Vec3 &accel_mps2, float dt);  // 六轴
bool update(const Vec3 &gyro_rads, const Vec3 &accel_mps2,
            const Vec3 &mag, float dt);                                // 九轴

void reset(Quaternion attitude, Vec3 bias = {});
```

三个重载对应三种门控结果。加速度不可信时调用只积分版本，滤波器不需要知道门控为什么关闭：

```cpp
if (!accel_ok)
{
    mahony.update(gyro, dt);
}
else if (!mag_ok)
{
    mahony.update(gyro, accel, dt);
}
else
{
    mahony.update(gyro, accel, mag, dt);
}
```

量测门控、轴映射、零偏扣除都在上层完成。

## 参数

| 参数 | 默认值 | 单位 | 含义 |
|---|---|---|---|
| `kp` | 0.5 | 1/s | 比例增益，倾斜收敛速度 |
| `ki` | 0.05 | 1/s² | 积分增益，零偏收敛速度；0 表示不估零偏 |
| `gravity_direction` | (0,0,1) | 单位向量 | 导航系重力方向 |
| `mag_direction` | (1,0,0) | 单位向量 | 导航系磁场方向，含倾角 |

两个方向在构造时归一化，传入零向量会断言。

## 公式

```
ω = ωm - b
e = â × ĝb                      (ĝb = q⁻¹ ⊗ g_nav)
[九轴] e += m̂ × m̂b              (m̂b = q⁻¹ ⊗ m_nav)
ω = ω + kp·e
ḃ = -ki·e
q⁺ = normalize(q ⊗ Exp(ω·dt))
```

`b_` 本身就是积分状态，不另设 `integral_`。它表示真实陀螺零偏，和 ESKF 的 `b_` 语义一致，不是“加回陀螺的修正量”。

## 误差的符号

设真值 `q_true = q ⊗ Exp(δ)`，则测量方向约为 `a ≈ v + v×δ`，于是：

```
a × v = δ
```

所以 `e = â × ĝb` 在小角度下就是机体系姿态误差。比例项 `+kp·e` 让估计值朝真值转，积分项 `-ki·e` 把持续误差积成零偏。

九轴磁力计同理：`m × w = δ`。两个叉积直接相加，不额外加权。

## 增益与动态

```
kp = 2ζωn
ki = ωn²
```

默认值对应 `ωn ≈ 0.22 rad/s`、`ζ ≈ 1.1`，略过阻尼。零偏收敛比倾斜慢一个量级，初始航向或倾斜误差大时，`b_` 要十几秒才稳定。

旧 `AHRS_Mahony` 的 `kp=0.5`、`ki=0.05` 可以直接沿用：旧实现内部用半向量再乘 `2*kp`，实际比例增益就是 `kp`。

`ki = 0` 退化为常增益互补滤波，零偏完全由外部提供。

## 六轴与九轴

- 六轴：偏航不可观，会随陀螺零偏漂移；`b_.z` 只能靠 `reset` 或外部写入。
- 九轴：磁力计同时观测倾斜和航向。`mag_direction` 必须是含倾角的完整磁场方向，不是只给水平航向；倾角填错会把倾斜拉歪。

磁干扰检测不在滤波器内。电机、电流、金属结构造成的模长或倾角偏差，由调用方决定是否调用九轴重载。

## 与小角度积分的关系

`q⁺ = q ⊗ Exp(ω·dt)` 是精确的旋转积分，不是一阶近似。静止时每拍归一化，长时间不会累积模长误差。

## 行为约定

- `dt` 非有限或 `<= 0` 触发断言。
- 陀螺、加速度、磁力计含 NaN/inf 时返回 `false`，`q_`、`b_` 保持不变。
- 带加速度的重载里，加速度模长 `<= 1e-6` 返回 `false`，不会被当成“跳过修正”。
- 带磁的重载里，磁模长 `<= 1e-6` 返回 `false`。
- 结果先算在局部变量里，全部有限才提交，失败不会留下改了一半的状态。
- `reset` 会归一化输入四元数；模长为零或非有限时断言。

## 与 ESKF 的区别

| | Mahony | AttitudeESKF |
|---|---|---|
| 状态 | `q_`、`b_` | `q_`、`b_`、`P_` |
| 更新 | 单次 `update` | `predict` + `correct_*` |
| 调参 | `kp`、`ki` | `Q`、`R`、`P₀` |
| 磁力计 | 全向量叉积 | 标量航向 |
| 不确定性 | 无 | 有协方差 |
| 计算量 | 几十次乘加 | 6×6 矩阵运算 |

需要不确定度或多传感器融合时用 ESKF；只需要一个便宜、稳定的姿态输出时用 Mahony。

## 示例

```cpp
Mahony mahony{};

// 每个控制周期
if (!mahony.update(gyro, accel, dt))
{
    // 本拍数据非法，状态未变
}
const Quaternion attitude = mahony.q_;
const Vec3 bias = mahony.b_;
```

## 验证

- 六轴从单位姿态收敛到 10° 倾斜，5 s 后四元数点积 > 0.9999
- 恒定陀螺零偏 0.02 rad/s、姿态静止，30 s 后 `b_.x` 收敛到 0.02 ± 0.004
- 九轴初始偏航误差 0.4 rad，40 s 后收敛
- 只积分重载：1 rad/s 输入 1 s，横滚约 1 rad
- 非有限输入返回 `false`，状态不变
- 零加速度、零磁向量在对应重载里返回 `false`
