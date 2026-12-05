# attitude_eskf.hpp

姿态误差状态 Kalman 滤波器。名义状态是四元数与陀螺零偏，误差状态 6 维：姿态误差 3 + 陀螺零偏误差 3。

## Z 零偏与可观测性

加速度计的观测矩阵后三列全零，它观测不到任何零偏；磁力计提供航向后，绕重力轴的偏航和 Z 零偏才同时变得可观。

所以 Z 零偏用一个构造期开关控制：

| `is_z_bias_estimated` | 行为 |
|---|---|
| `false`（默认） | `P₀(5,5) = 0`、`Q(5,5) = 0`，第 6 维方差恒为 0，`bz` 永远不会被量测更新；等价于 5 维状态 + 可选磁航向 |
| `true` | 完整 6 维，`bz` 由磁航向在线估计 |

`false` 时 `bz` 只能由 `set_z_gyro_bias()` 从 ZARU 或标定结果同步。`true` 时该方法作为初值或外部覆盖，之后滤波器继续修正。

开关只在构造时生效，没有运行时切换接口。

## 状态

```
名义：q（机体系到导航系）、b（陀螺零偏）
误差：δθ（旋转向量 3）、δb（3，第 6 维可关）
```

约定与 `Quaternion` 一致：`q.rotate(v)` 是机体到世界，`q.conjugate().rotate(g_world)` 是机体系下的重力方向。

## 预测

输入陀螺读数 `ω_m`：

```
ω = ω_m - b
q⁺ = q ⊗ Exp(ω·dt)

Φ = [[I - [ω]×dt, -dt·I],
     [0,           I    ]]

Q = diag(σg²dt, σg²dt, σg²dt, σb²dt, σb²dt, σb²dt)
P⁺ = Φ P Φᵀ + Q
```

`is_z_bias_estimated = false` 时 `Q(5,5) = 0`。

## 校正

### 加速度

输入加速度 `a`，先归一化，再算机体坐标系下的重力预测：

```
h(q) = q.conjugate().rotate(g_dir)
y    = a/|a| - h
H    = [h]×                     // 3×6，零偏三列全零

S    = H P Hᵀ + R
K    = P Hᵀ S⁻¹
δx   = K y
```

增益的姿态部分再投影到重力切平面 `T = I - h hᵀ`，显式剔除绕重力轴的分量。

### 磁力计

输入磁向量 `m`（机体系，已做硬磁/软磁校准）：

```
m̂_nav = q ⊗ (m/|m|)
ψ_meas = atan2(m̂_nav.y, m̂_nav.x)
ψ_ref  = atan2(m_dir.y, m_dir.x)
y      = wrap_pi(ψ_meas - ψ_ref)

H = [-ĝᵀ, 0, 0, 0]              // 1×6
R = σmag²                       // 标量
S = H P Hᵀ + R
K = P Hᵀ / S
δx = K y
```

`H` 是负号：航向误差是绕导航 z 轴的，乘 `-1` 是因为机体系误差 `δθ` 与导航系航向误差方向相反。这样 `y = H δx` 与加速度那边保持同一套残差定义。

磁力计只修航向，不参与倾斜。磁倾角、磁偏角和软磁残差不会污染横滚/俯仰。

### 注入与重置

两种量测共用：

```
q⁺ = q ⊗ Exp(δθ)
b⁺ = b + δb                     // is_z_bias_estimated = false 时 δbz = 0

P⁺ = Joseph(P, K, H, R)
P⁺ = G P⁺ Gᵀ,  G = [[I - ½[δθ]×, 0], [0, I]]
```

## 参数

`AttitudeESKFParams`：

| 字段 | 默认值 | 含义 |
|---|---|---|
| `gyro_noise_density` | 5e-4 | (rad/s)/√Hz |
| `gyro_bias_random_walk` | 1e-5 | rad/s²/√Hz |
| `accel_direction_noise_rad` | 0.03 rad（1.72°） | 归一化重力方向测量标准差 |
| `mag_heading_noise_rad` | 0.087 rad（约 5°） | 磁航向测量标准差 |
| `initial_tilt_std_rad` | 0.035 rad（约 2°） | 初始横滚/俯仰标准差 |
| `initial_yaw_std_rad` | 0.02 rad（约 1.15°） | 初始航向标准差 |
| `initial_gyro_bias_std_rads` | 0.001 | 初始零偏标准差 |
| `gravity` | 9.80665 | 当地重力加速度 |
| `gravity_direction` | (0,0,1) | 导航系单位重力方向 |
| `mag_direction` | (1,0,0) | 导航系磁场水平方向 |
| `is_z_bias_estimated` | false | 是否在线估计 Z 零偏 |

前 8 项默认值与老 `AHRS_6D_ESKF` 一致；磁相关参数是新加的。

## 接口

```cpp
AttitudeESKF(const AttitudeESKFParams &params, const Quaternion &initial_attitude,
             Vec3 initial_gyro_bias = Vec3{});

bool predict(const Vec3 &gyro_rads, float dt);
bool correct_accel(const Vec3 &accel_mps2);
bool correct_mag(const Vec3 &mag);          // 机体系，已校准
void set_z_gyro_bias(float bias_rads);
void reset_covariance();

Quaternion q_;      // 名义姿态
Vec3 b_;            // 陀螺零偏
ErrorMatrix P_;     // 误差状态协方差
```

调用顺序：每拍 `predict`，加速度到了 `correct_accel`，磁力计到了 `correct_mag`。后两者都不需要 `dt`。

## 与老实现的关系

数学内核逐项对齐老 `AHRS_6D_ESKF`：`Φ`、`Q`、`H`、增益投影、Joseph、`G` 重置、`Exp` 注入都相同。磁航向更新是新加的，没有老实现可对齐。

没有搬过来的部分：

| 老实现 | 现在 |
|---|---|
| `AccelGate` 模长门控与恢复迟滞 | 不做，调用方按需在外部判 `|a|` |
| 门控放行后 R 按 smoothstep 缩放 | 不做，R 固定 |
| 零偏修正按秒限速 | 不做，增益全量注入 |
| `estimate_bias` 开关 | 用 `is_z_bias_estimated` 只控制 Z 轴 |
| 轴映射、`accel_bias`、上电重力对准 | 不做，属于 Device 层职责 |
| 磁干扰检测与磁校准 | 不做，属于 Device / Module 层 |
| 输出侧 `yaw_offset_` 与欧拉角缓存 | 不做，调用方用自己的 `quat_to_euler` |

## 行为约定

- `predict` 的 `dt <= 0` 触发断言。
- 陀螺、加速度、磁向量非有限时返回 `false`，姿态、零偏、协方差都不变。
- 加速度模长小于 `1e-6`、磁向量模长小于 `1e-6` 时拒绝。
- 新息协方差奇异或非正时拒绝。
- 磁干扰（模长异常、倾角异常）不在内部判断，由调用方门控后再调用。
- 初始四元数在构造时归一化。
- `is_z_bias_estimated = false` 时 `b_.z` 只由 `set_z_gyro_bias()` 改变。

## 验证

- 静止时残差为零，姿态不变
- 绕 y 轴倾斜 10°，持续修正后俯仰角收敛到 10°
- 绕 z 轴 1 rad/s 积分 1 s，偏航为 1 rad
- 非有限输入被拒绝且状态不变
- `set_z_gyro_bias` 只改 Z 轴零偏，不影响 X/Y
- 初始航向偏差 0.3 rad，磁修正后收敛
- `is_z_bias_estimated = false` 时磁修正不改变 `b_.z`
- `is_z_bias_estimated = true` 时第 6 维保持正方差
