# high_pass.hpp

高通滤波器集合：

- `FirstOrderHighPass`：一阶，去直流和零漂。
- `ButterworthHighPass`：二阶巴特沃斯，通带最大平坦。

## FirstOrderHighPass

### 结构

| 成员 | 含义 |
|---|---|
| `cutoff_hz_` | 截止频率，私有，只能通过 `set_cutoff` 修改 |
| `value_` | 当前输出，滤波器状态之一 |
| `last_input_` | 上一个输入样本 |
| `update(input, dt)` | 输入样本和采样间隔，返回滤波结果 |
| `reset(new_value)` | 输出清零，把输入历史设为 `new_value` |
| `set_cutoff(fc)` | 修改截止频率，极点缓存失效、状态保留 |

构造参数里的 `initial` 作为第一帧的输入历史，输出从 0 开始：上电时如果输入本来就是 `initial`，不会冲出一个阶跃脉冲。`update` 的 `dt` 必须有限且大于 0。

## 系数

```cpp
alpha = exp(-2π * cutoff_hz * dt)
delta = input - previous_input
value = alpha * (value + delta)
```

`alpha` 是极点位置，恒在 (0, 1) 内。恒定输入下 `delta` 精确为 0，输出按 `alpha` 衰减到 0，所以直流增益为 0。

必须先算差分再相加。如果写成 `alpha * (value + input - previous_input)`，`value`（小量）会先被加到 `input`（可能是 1e6 量级的基线）上，在 float 的 ULP 里被舍入掉，之后减去 `previous_input` 也无法恢复，结果是输出停在大基线附近不衰减。对编码器累计值、里程计这类带大偏置的输入，这个顺序差别是决定性的。

和低通一样，`exp` 只在第一次调用和 `dt` 变化超过 0.1% 时重算。

## 行为约定

- **非有限输入**：原样返回，`value_` 和 `last_input_` 都不变。
- **复位**：`reset(v)` 后输出是 0，`last_input_` 是 `v`。适合"当前输入为 v、但只想保留变化量"的场景。
- **阶跃响应**：第一个样本输出等于 `alpha`，随后逐拍衰减。
- **`set_cutoff`**：只让极点缓存失效，状态保留，下一拍按新系数继续。
- **中间溢出**：有限输入也可能让 `input - last_input_` 溢出成无穷。检测到结果非有限时回到“当前输入为新基线”的初始状态并返回 0，避免状态永久污染。

## 示例

```cpp
FirstOrderHighPass accel_hp{0.5f};              // 去掉 0.5 Hz 以下的漂移
const float dynamic_accel = accel_hp.update(accel_z, 0.001f);
```

## 验证

- 阶跃第一拍等于 `exp(-2π·fc·dt)`
- 恒定输入长时间后收敛到 0
- 非有限输入直通

## ButterworthHighPass

二阶巴特沃斯高通，内部用一个 `Biquad`。固定采样率接口。

```cpp
ButterworthHighPass filter{1000.0f, 0.5f};    // 1 kHz 采样，0.5 Hz
const float filtered = filter.update(raw);
```

没有 `initial` 参数：直流被阻断，稳态输出恒为 0，`reset()` 只清状态。

双线性变换，预畸变 `k = tan(π·fc/fs)`，`fs` 是采样率：

```
D  = 1 + √2·k + k²
b0 = 1/D,  b1 = -2b0,  b2 = b0
a1 = 2(k² - 1)/D
a2 = (1 - √2·k + k²)/D
```

直流增益为 0，奈奎斯特处增益为 1，截止频率处幅度约 0.707。

`update` 不接收 `dt`。采样率或截止频率变化必须显式调用 `set_parameters(fs, fc)` / `set_sample_rate` / `set_cutoff`，内部按上一拍输出重建稳态。原因与低通相同：DF-II 的状态依赖系数，换系数后直接沿用旧状态会跳变。

频率约束与低通一致：`cutoff_hz * 2 < sample_rate_hz`，且 `cutoff_hz >= sample_rate_hz * 1e-3`。系数转成 `float` 后还要通过 `Biquad` 的极点稳定判据，见 [biquad.md](biquad.md)。
