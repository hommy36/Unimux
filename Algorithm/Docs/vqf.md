# vqf.hpp

VQF 2.1.2 姿态滤波器。同时输出 6D（陀螺 + 加速度）和 9D（再叠加磁力计）姿态，内部包含静止检测、静止/运动陀螺零偏估计、磁干扰检测与拒绝。

## 定位与来源

- 上游：`https://github.com/dlaidig/vqf`，tag `v2.1.2`（2026-07-09），MIT。
- 许可原文：`Algorithm/VQF_LICENSE_MIT.txt`。
- 论文：D. Laidig, T. Seel. "VQF: Highly Accurate IMU Orientation Estimation with Bias Estimation and Magnetic Disturbance Rejection." Information Fusion 91 (2023) 187–204.
- 本文件是 `vqf/cpp/vqf.hpp` + `vqf/cpp/vqf.cpp` 的合并移植，算法、系数计算和默认参数与上游一致。

与上游的差异：

- header-only，放在 `unimux::algorithm`，函数名改为蛇形；`VqfParams` 字段名保留官方驼峰命名。
- 固定采样率在构造时给出，`update_*` 不带 `dt`。
- `vqf_real_t` 固定为 `float`；Butterworth 系数和滤波器状态仍用 `double`。
- 去掉 `updateBatch`、`getState/setState`、`getCoeffs/getParams`、运行时改参和调试 getter，只保留在线滤波接口。
- 输入非有限时返回 `false`，状态不变；上游没有这层检查。
- 上游 `assert` 换成 `UNIMUX_ASSERT`，只检查构造参数。

## 接口

```cpp
explicit Vqf(float sample_ts, const VqfParams &params = {});
Vqf(float gyr_ts, float acc_ts, float mag_ts, const VqfParams &params = {});

bool update_gyro(const Vec3 &gyr_rads);
bool update_accel(const Vec3 &acc_mps2);
bool update_mag(const Vec3 &mag);

Quaternion quat_6d() const;    // 倾角修正 ⊗ 陀螺积分
Quaternion quat_9d() const;    // 6D 再叠加磁航向差
Vec3 bias() const;             // 陀螺零偏估计, rad/s
bool rest_detected() const;
bool mag_dist_detected() const;

void reset();                                        // 状态回到初始值
void set_bias_estimate(const Vec3 &bias, float sigma);
```

### 采样率约定

- 单采样率构造：`Vqf(0.001f)`，所有更新都按 1 kHz 积分。
- 多采样率构造：`Vqf(gyr_ts, acc_ts, mag_ts)`。三个采样时间都必须有限且 `> 0`。
- 采样率只影响积分步长和滤波器系数，构造后不再改变。`update_*` 不带 `dt`。
- 调用顺序按上游约定：`update_gyro` → `update_accel` → `update_mag`。不同采样率时，每个传感器按自己的周期调用对应函数。

### 典型用法

```cpp
Vqf vqf{0.001f};

// 每个控制周期
if (!vqf.update_gyro(gyro_rads)) { /* 本拍非法，状态未变 */ }
if (!vqf.update_accel(accel_mps2)) { /* 本拍非法，状态未变 */ }
if (!vqf.update_mag(mag)) { /* 本拍非法，状态未变 */ }

const Quaternion q6 = vqf.quat_6d();
const Quaternion q9 = vqf.quat_9d();
```

无磁力计时只调用前两个，`quat_6d()` 即可；`quat_9d()` 在整段时间内没有磁更新时等于 6D。

## 参数

字段名与官方一致。默认值也一致。

| 参数 | 默认值 | 单位 | 含义 |
|---|---|---|---|
| `tauAcc` | 3.0 | s | 加速度低通时间常数；越大越信任陀螺 |
| `tauMag` | 9.0 | s | 磁航向修正时间常数；越大越信任陀螺 |
| `motionBiasEstEnabled` | true | - | 运动阶段零偏估计 |
| `restBiasEstEnabled` | true | - | 静止检测与静止阶段零偏估计 |
| `magDistRejectionEnabled` | true | - | 磁干扰检测与拒绝 |
| `biasSigmaInit` | 0.5 | °/s | 零偏初值标准差 |
| `biasForgettingTime` | 100.0 | s | 零偏方差从 0 涨到 (0.1 °/s)² 的时间 |
| `biasClip` | 2.0 | °/s | 零偏估计与残差限幅 |
| `biasSigmaMotion` | 0.1 | °/s | 运动零偏收敛标准差 |
| `biasVerticalForgettingFactor` | 0.0001 | - | 不可观竖直方向的人工零量测权重 |
| `biasSigmaRest` | 0.03 | °/s | 静止零偏收敛标准差 |
| `restMinT` | 1.5 | s | 静止判定所需持续时间 |
| `restFilterTau` | 0.5 | s | 静止检测低通时间常数 |
| `restThGyr` | 2.0 | °/s | 静止角速度偏差阈值 |
| `restThAcc` | 0.5 | m/s² | 静止加速度偏差阈值 |
| `magCurrentTau` | 0.05 | s | 当前磁模长/倾角低通；`<= 0` 关闭 |
| `magRefTau` | 20.0 | s | 磁参考调整时间常数 |
| `magNormTh` | 0.1 | - | 磁模长相对阈值 |
| `magDipTh` | 10.0 | ° | 磁倾角阈值 |
| `magNewTime` | 20.0 | s | 接受新磁场所需时间 |
| `magNewFirstTime` | 5.0 | s | 首次建立参考所需时间 |
| `magNewMinGyr` | 20.0 | °/s | 计入新磁场时间的最小角速度 |
| `magMinUndisturbedTime` | 0.5 | s | 恢复无干扰所需时间 |
| `magMaxRejectionTime` | 60.0 | s | 完全拒绝磁修正的最长时间 |
| `magRejectionFactor` | 2.0 | - | 长时间干扰下的修正减速倍数 |

`VQF_NO_MOTION_BIAS_ESTIMATION` 条件编译保留，但默认不定义，即运动零偏估计开启。

## 核心流程

### 1. 陀螺积分

```
ω = ωm - b
q_gyr ← normalize(q_gyr ⊗ Exp(ω Ts))
```

`q_gyr` 是随体坐标系的捷联积分，不包含倾角修正。

### 2. 加速度低通与倾角修正

```
a_I = q_gyr ⊗ a ⊗ q_gyr⁻¹          // 转到惯性系
a_I_lp = Butterworth2(a_I, tauAcc)  // 二阶低通，double 系数
a_E = normalize(q_acc ⊗ a_I_lp ⊗ q_acc⁻¹)
q_corr = 把 a_E 转到 +z 的最短旋转
q_acc ← normalize(q_corr ⊗ q_acc)
```

加速度低通的前 `tauAcc` 秒用均值初始化，避免单样本决定初值。低通在惯性系进行，所以旋转不会把重力方向抹平。

`tauAcc < Ts/2` 时（截止频率接近奈奎斯特）直接直通，这是 2.1.0 的稳定性保护。

### 3. 6D 与 9D

```
q_6d = q_acc ⊗ q_gyr
q_9d = Rz(δ) ⊗ q_6d
```

### 4. 静止检测

陀螺和加速度分别经过 `restFilterTau` 二阶低通得到参考：

```
d_gyr = |ω - ω_lp|²
d_acc = |a - a_lp|²
```

两者都低于阈值（`restThGyr`、`restThAcc`），且陀螺低通各轴不超过 `biasClip` 时，`restT` 累加；达到 `restMinT` 后 `restDetected = true`。任一路超阈值立即清零。2.0 起静止检测不再使用磁力计。

### 5. 零偏估计

零偏 `b` 和协方差 `P`（3×3，内部单位 `(0.01 °/s)²`）用 Kalman 形式更新：

- 运动：量测来自倾角修正角速率，只观测水平两轴；竖直方向不可观，用人工零量测 `biasVerticalForgettingFactor` 让零偏慢慢回零。量测噪声 `biasMotionW` / `biasVerticalW`。
- 静止：量测直接用静止检测的陀螺低通 `restLastGyrLp`，量测噪声 `biasRestW`。
- 每拍先做 `P += biasV`，再更新，最后把 `b` 限幅到 `±biasClip`。

### 6. 磁干扰检测与拒绝

磁场转到 6D 地球系后计算模长和倾角：

```
norm = |m_E|
dip  = -asin(m_E.z / norm)
```

与已接受参考比较（相对模长阈值 `magNormTh`、倾角阈值 `magDipTh`）：

- 连续 `magMinUndisturbedTime` 内接近参考：判为无干扰，参考缓慢跟随（`kMagRef`）。
- 否则判为干扰：完全关闭航向修正，最长 `magMaxRejectionTime`；超时后把增益除以 `magRejectionFactor`。
- 新磁场需要连续 `magNewTime`（首次为 `magNewFirstTime`）且期间角速度超过 `magNewMinGyr` 才被接受为新参考。

因此，磁干扰拒绝开启时，静止上电不会建立磁参考：机器人必须先转动到角速度超过 `magNewMinGyr` 并持续 `magNewFirstTime` 秒，航向修正才会生效。只在桌面静止测试 9D 收敛时，可以临时关闭 `magDistRejectionEnabled`，或把 `magNewMinGyr` / `magNewFirstTime` 调小。

### 7. 磁航向修正

```
δ̂ = atan2(m_E.x, m_E.y)
δ ← δ + k (δ̂ - δ)
```

`k` 由 `tauMag` 换算的一阶增益；启动阶段用 `kMagInit = 1, 1/2, 1/3, ...` 保证快速初始收敛，`tauMag` 秒后关闭。`δ` 归一到 `(-π, π]`。

磁航向参考是磁场的水平方向：磁场沿导航 `+y` 时 `δ = 0`。移植保持上游这一约定，不额外加 90° 偏移。需要“磁北为 0°”的调用方自己在输出层做偏移。

## 与 Mahony / ESKF 对比

| | VQF | Mahony | AttitudeEskf |
|---|---|---|---|
| 结构 | 陀螺积分 + 倾角修正 + 航向差 | 非线性互补滤波 | 误差状态 Kalman |
| 状态 | 两个四元数、δ、零偏、零偏协方差、静止/磁干扰状态 | `q_`、`b_` | `q_`、`b_`、6×6 `P_` |
| 调参 | `tauAcc`、`tauMag` 及零偏/磁干扰参数 | `kp`、`ki` | `Q`、`R`、`P₀` |
| 零偏 | 静止 + 运动两套 Kalman 更新，自动切换 | 积分项 | 误差状态估计 |
| 静止检测 | 内置 | 无 | 无 |
| 磁干扰处理 | 内置检测、拒绝、新场接受 | 调用方门控 | 调用方门控 |
| 磁力计使用 | 标量航向 `δ` | 全向量叉积 | 标量航向 |
| 计算量 | 中等（含 3×3 矩阵和滤波器） | 小 | 较大 |

选择建议：

- 需要鲁棒的长时航向、零偏自估、磁干扰自动处理：VQF。
- 只要一个便宜稳定的姿态、上层已有门控：Mahony。
- 需要不确定度、要融合轮速/视觉等额外量测：ESKF。

## 行为约定

- 构造时采样时间非有限或 `<= 0`、`tauAcc/tauMag/restFilterTau/magRefTau <= 0`、`biasSigma* < 0` 等非法参数触发 `UNIMUX_ASSERT`。
- `update_gyro/update_accel/update_mag` 输入含 NaN/inf 时返回 `false`，所有状态保持不变。
- 加速度或磁力计为 `[0 0 0]` 时按上游约定忽略，返回 `true`，状态不变。
- 磁向量转换到地球系后模长 `<= 1e-6` 时同样忽略，避免除零污染磁参考。
- `reset()` 恢复：单位四元数、`δ = 0`、零偏 0、协方差 `biasP0·I`、静止/磁干扰标志和全部滤波器状态复位。参数和系数不变。
- `set_bias_estimate` 写入零偏；`sigma > 0` 时把协方差重置为 `σ²I`，`sigma = 0` 只改零偏。
- 所有 float 计算与上游单精度版本一致；Butterworth 设计和滤波器状态用 double，和上游相同。

## 验证项

主机测试覆盖：

- 1 rad/s 绕 z 轴积分 1 s，`quat_6d()` 偏航约 1 rad。
- 六轴 10° 倾斜、1 kHz、10 s，四元数点积 > 0.999。
- 九轴初始偏航 0.3 rad、200 Hz、40 s，`quat_9d()` 点积 > 0.999。
- 静止数据 3 s 后 `rest_detected()` 为 true。
- 非有限输入返回 `false` 且姿态不变。
- `reset()` 后回到单位四元数、零偏清零。
- 非法构造参数的断言只在文档和测试注释中约定，测试框架不做死亡测试。
