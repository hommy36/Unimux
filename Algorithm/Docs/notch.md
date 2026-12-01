# notch.hpp

二阶陷波 `Notch`。用来压某个固定频率的干扰，比如电机转速对应的振动、底盘结构共振。

## 固定采样率接口

```cpp
Notch(float sample_rate_hz, float center_hz, float quality, float initial = 0.0f);

float update(float input);    // 不带 dt
```

系数在构造时按 `sample_rate_hz` 算一次，`update` 不再接收采样间隔。

**为什么不像一阶低通那样按实际 `dt` 更新**：陷波器依赖跨样本的振荡历史。如果每个样本按当前 `dt` 重算系数并重建稳态，轻微的采样间隔抖动就会反复冲掉这段历史，凹口基本失效。实测 50 Hz、Q=5、标称 1 ms 采样，输入在 1 ms 和 1.002 ms 之间交替时，输出与输入的 RMS 比从 `4e-6` 恶化到 `1.0`，干扰几乎完全通过。

采样率或中心频率变化必须走显式操作：

```cpp
void set_parameters(float sample_rate_hz, float center_hz, float quality);
void set_sample_rate(float sample_rate_hz);
```

重配后按上一次输出重建稳态，输出连续，但会有过渡过程。

## 结构

| 成员 | 含义 |
|---|---|
| `sample_rate_hz_` | 标称采样率 |
| `center_hz_` | 陷波中心频率 |
| `quality_` | 品质因数 Q，越大凹口越窄越深 |
| `update(input)` | 输入一个样本，返回滤波结果 |
| `reset(value)` | 复位到“输入恒为 value”的稳态 |
| `set_parameters(...)` | 显式换参数，重建稳态 |
| `set_sample_rate(fs)` | 只换采样率 |

三个参数都是私有的，只能通过 `set_parameters` / `set_sample_rate` 修改。

## 系数

标准二阶陷波，全部系数除以 a0 归一化：

```cpp
omega = 2π * center_hz / sample_rate_hz
alpha = sin(omega) / (2 * quality)
b0 = 1 / (1 + alpha)
b1 = -2cos(omega) / (1 + alpha)
b2 = b0
a1 = b1
a2 = (1 - alpha) / (1 + alpha)
```

Direct Form II Transposed，两个状态 `s1_`、`s2_`。直流增益恰好是 1，中心频率处增益是 0。

系数设计用 `double`：低频时 `1 - cos(omega)` 在 `float` 下会被舍入成 0，极点信息直接丢失。

## 为什么用转置结构

普通 Direct Form II 的稳态状态是 `value / (1 + a1 + a2)`。低频时：

```
1 + a1 + a2 ≈ omega²
```

内部状态被放大到 `1/omega²` 量级，输出再由几个大数相消得到，精度损失严重。实测 1 kHz 采样、Q=5 时，0.1 Hz 的陷波在恒定输入下会出现 0.75 到 1.25 的摆动，0.01 Hz 会输出 -1。

转置结构的状态直接是输出量级：

```
y  = b0·x + s1
s1 = b1·x - a1·y + s2
s2 = b2·x - a2·y
```

稳态 `s1 = s2 = value · alpha/(1+alpha)`，量级是 `value·omega/(2Q)`，不会放大。

## 频率比下限

转置结构解决了状态放大，但极低频时 `float` 系数本身表达不了极点。`a2 = (1-alpha)/(1+alpha)` 与 1 的差约为 `2alpha = omega/Q`，`omega` 小到 `float` 的 ULP 以下时，极点就退化到单位圆上。

因此限制：

```
center_hz >= sample_rate_hz * 1e-3
```

1 kHz 采样时最低 1 Hz。低于这个比例，构造和 `set_parameters` 都会触发断言。需要更低的频率时，可以在满足抗混叠要求的前提下降采样，或换用双精度实现。提高采样率只会让 `center_hz / sample_rate_hz` 更小，不能解决这个问题。

## 行为约定

- **非有限输入**：原样返回，状态不变。
- **奈奎斯特检查**：`center_hz * 2 >= sample_rate_hz` 时断言。
- **频率比检查**：`center_hz < sample_rate_hz * 1e-3` 时断言。
- **复位**：`reset(v)` 把状态置于“恒定输入 v”的稳态 `s1 = s2 = v·alpha/(1+alpha)`。
- **重配**：`set_parameters` / `set_sample_rate` 才重算系数，`update` 路径上没有三角函数。
- **发散保护**：算出的状态或输出非有限时，按当前输入复位并直通本样本。

## 不等间隔采样

如果数据确实不是等间隔，不应该靠每拍重算系数来适配。两个方向：

1. 在进入陷波器前做重采样，转成固定采样率。
2. 换适合变步长的方法，比如基于连续时间模型的状态估计，而不是标准数字 IIR。

一阶低通、高通按实际 `dt` 更新是合理的，它们的状态只依赖上一拍，没有跨样本的振荡记忆。陷波和二阶节不同，需要固定采样率。

## 示例

```cpp
Notch motor_vibration{1000.0f, 120.0f, 5.0f};    // 1 kHz 采样，120 Hz，Q = 5
const float clean = motor_vibration.update(raw);
```

## 验证

- 直流输入稳态输出等于输入
- 中心频率正弦，稳定后幅值衰减到 10% 以下
- 远离中心频率（5 Hz）的正弦幅值基本不变
- 构造时给初值，第一个样本就处于稳态
- 1 Hz / 1 kHz 的低频边界上，恒定输入保持 1，不出现大幅摆动
- `set_sample_rate` 后直流输出不跳变
- 非有限输入直通
