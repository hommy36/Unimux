# kalman.hpp

线性 Kalman 滤波器，状态与量测维度在编译期确定，协方差用 Joseph 形式更新。

## 模板

```cpp
template <std::size_t StateDim, std::size_t MeasureDim, std::size_t ControlDim = 0>
struct KalmanFilter;
```

- `StateDim`：状态向量维度。
- `MeasureDim`：量测向量维度。
- `ControlDim`：控制输入维度，默认 0 表示没有已知输入。为 0 时 `predict(control)` 不可用。

## 成员

| 成员 | 含义 |
|---|---|
| `x_` | 状态向量 `x` |
| `P_` | 协方差 `P` |
| `A_` | 状态转移矩阵 `A`，默认单位阵 |
| `Q_` | 过程噪声协方差 `Q`，默认零阵 |
| `H_` | 观测矩阵 `H`，默认零阵 |
| `R_` | 量测噪声协方差 `R`，默认零阵 |
| `B_` | 控制矩阵 `B`，`ControlDim == 0` 时不使用 |
| `predict()` | 无输入预测 |
| `predict(control)` | 带已知输入预测，仅 `ControlDim > 0` |
| `predict_covariance()` | 只传播协方差，不动状态，供 EKF 使用 |
| `correct(measurement)` | 校正 |

构造参数是初始状态和初始协方差：

```cpp
KalmanFilter<2, 1> filter{{0.0f, 0.0f}, Matrix<2, 2>::I()};
```

`A`、`H`、`Q`、`R` 是公开成员，调用方直接赋值。`predict` 不带 `dt`：`dt` 应该体现在 `A` 和 `Q` 的构造里，避免同一含义在两处出现。

## 公式

预测：

```
x⁻ = A x + B u
P⁻ = A P Aᵀ + Q
```

校正：

```
S = H P⁻ Hᵀ + R
K = P⁻ Hᵀ S⁻¹
x⁺ = x⁻ + K (z - H x⁻)
P⁺ = (I - KH) P⁻ (I - KH)ᵀ + K R Kᵀ
```

最后一行是 Joseph 形式。数学上和 `(I-KH)P⁻` 完全等价，但结构上是两个半正定项之和，浮点误差不会朝失去正定的方向累积。代价是多两次 `N×N×N` 矩阵乘。

Joseph 结果的两个三角仍可能有极小差异，最后强制对称 `P = (P + Pᵀ)/2`。

## 失败约定

- 量测含非有限值：`correct` 返回 `false`，状态和协方差都不变。
- 新息协方差 `S` 非正定：`solve_spd` 返回 NaN 矩阵，拒绝更新。
- 预测或校正的中间结果非有限：拒绝，状态不变。
- 所有更新都是“先算到临时变量，验证通过再写回”，不存在半更新的中间态。

## 常速模型示例

状态 `[位置, 速度]`，量测只有位置：

```cpp
KalmanFilter<2, 1> cv{{0.0f, 0.0f}, Matrix<2, 2>::I()};
cv.A_ = Matrix<2, 2>{{
    1.0f, dt,
    0.0f, 1.0f,
}};
cv.H_ = Matrix<1, 2>{{1.0f, 0.0f}};
cv.R_ = Matrix<1, 1>{{0.01f}};
// 加速度白噪声:Q = sigma_a^2 * [[dt^4/4, dt^3/2], [dt^3/2, dt^2]]
const float noise = sigma_a * sigma_a;
cv.Q_ = Matrix<2, 2>{{
    noise * dt * dt * dt * dt / 4.0f, noise * dt * dt * dt / 2.0f,
    noise * dt * dt * dt / 2.0f,      noise * dt * dt,
}};

cv.predict();
cv.correct(Matrix<1, 1>{{measured_position}});
const float position = cv.x_(0, 0);
const float velocity = cv.x_(1, 0);
```

常加速模型把状态扩成 `[位置, 速度, 加速度]`，`F` 第三行对应“加速度保持不变”。库不内置这些模型：状态排列、单位和噪声定义因场景而异，手写更可控。

## EKF 用法

EKF 和线性 KF 的公式相同，只是 `F` 和 `H` 每步按当前状态重新线性化。状态传播是非线性的，由调用方完成；库只负责协方差传播和校正：

```cpp
filter.x_ = f(filter.x_, control);                  // 非线性状态传播
compute_jacobians(filter.x_, filter.A_, filter.H_); // 填 A、H
filter.predict_covariance();                        // P = A P Aᵀ + Q，不动 x
filter.correct(z);                                  // 完全复用
```

`predict_covariance()` 是 EKF 唯一需要的额外接口，不需要单独建 `ExtendedKalmanFilter` 类。

## 控制量

`B u` 是“已知输入”，不是测量。它适合输入可信、且比状态更容易获得的场景，比如用陀螺仪角速度预测姿态。如果输入本身有偏置或延迟，应该把偏差作为状态估计，而不是当精确输入。

## 验证

- 一维单步：`P=1, R=1` 时增益 0.5，状态更新到 1，协方差 0.5
- 连续两次校正：增益变为 1/3，状态 4/3，协方差 1/3
- 常速模型预测：`A P Aᵀ + Q` 与手算一致
- `predict_covariance()` 只更新协方差，状态保持原值
- 速度在预测中传播到位置
- `B u` 进入预测
- 非有限量测被拒绝且状态不变
- `S` 奇异时拒绝校正
- Joseph 更新后协方差严格对称
