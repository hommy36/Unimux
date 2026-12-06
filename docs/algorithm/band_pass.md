# band_pass.hpp

带通滤波器集合：

- `BandPass`：一阶高通串一阶低通，直线代码，两级各 -20 dB/dec。
- `SecondOrderBandPass`：单个二阶节，RBJ 形式，两个边界分别预畸变。

## BandPass

先一阶高通去掉直流，再一阶低通去掉高频。两级一阶的滚降是每侧 -20 dB/dec。

### 结构

| 成员 | 含义 |
|---|---|
| `high_pass_` | 第一级，私有，截止频率等于 `low_hz` |
| `low_pass_` | 第二级，私有，截止频率等于 `high_hz` |
| `update(input, dt)` | 串联处理，返回两级之后的结果 |
| `reset(new_value)` | 高通把输入基线记为 `new_value`，低通复位到 0 |

构造要求 `0 < low_hz < high_hz`，否则断言。两级都不暴露成员，需要改截止频率时重新构造。

构造参数和 `reset` 的 `new_value` 表示**当前原始输入的基线**，不是带通输出。高通在这个基线下的稳态输出是 0，所以第二级低通必须从 0 起步，否则第一拍会人为产生一个衰减脉冲。

```cpp
BandPass band{5.0f, 50.0f, 10.0f};
band.update(10.0f, 0.001f);    // 约 0,不是 7.3
```

## 顺序

先高通后低通。原因是高通把直流分量压掉之后，低通只需要处理剩余的高频噪声，数值范围更小。反过来先低通也能工作，但遇到大直流偏置时低通输出会长期停在偏置上，没有实际收益。

## 行为

两级的约定自动继承：

- 非有限输入直通（高通直通，低通也直通），状态不变
- `dt` 变化只重算两级各自的系数，输出连续
- `dt` 非有限或 `<= 0` 触发断言

## 示例

```cpp
BandPass vibration{5.0f, 200.0f};               // 只留 5~200 Hz
const float signal = vibration.update(raw, 0.001f);
```

## 验证

- 恒定的直流输入，稳定后输出趋于 0
- 20 Hz 正弦（5~50 Hz 通带内）幅值基本保留
- 200 Hz 正弦（高于 50 Hz）明显衰减

## SecondOrderBandPass

单个二阶节，RBJ 带通，0 dB 峰值增益。固定采样率接口。

```cpp
SecondOrderBandPass vibration{1000.0f, 10.0f, 100.0f};    // 1 kHz 采样，10~100 Hz
const float filtered = vibration.update(raw);
```

重配走 `set_parameters(fs, low_hz, high_hz)` / `set_sample_rate`。直流稳态输出恒为 0，`reset()` 只清状态，重配后同样按 0 重建。

### 参数换算

接口直接给两个 -3 dB 边界，不暴露 `Q`。先把两个边界分别预畸变，再在模拟域里展开：

```
t1 = tan(π · low_hz / fs)
t2 = tan(π · high_hz / fs)
bandwidth = t2 - t1
center²   = t1 · t2
```

只预畸变中心频率、用 `Q = f0 / (high - low)` 的 RBJ 写法不能保证数字域的 -3 dB 点还落在 `low_hz`、`high_hz`。接近奈奎斯特时偏差很明显：`{200, 400}` / 1 kHz 时两处增益会变成约 0.539 和 0.319，都不是 0.707。

### 系数

```
D  = 1 + bandwidth + center²
b0 = bandwidth / D,  b1 = 0,  b2 = -b0
a1 = 2(center² - 1) / D
a2 = (1 - bandwidth + center²) / D
```

两个边界处增益精确为 0.707，峰值增益为 1。峰值在预畸变域的几何中点：

```
f_peak = atan(sqrt(t1 · t2)) · fs / π
```

`{200, 400}` / 1 kHz 时峰值约 312 Hz，明显高于 Hz 上的几何中点 283 Hz；这是双线性变换的频率压缩造成的，不是实现误差。`low_hz` 与 `high_hz` 越接近，通带越窄，极点越靠近单位圆。

约束：`high_hz * 2 < sample_rate_hz`，`low_hz >= sample_rate_hz * 1e-3`，且系数转成 `float` 后要通过 `Biquad` 的极点稳定判据，见 [biquad.md](biquad.md)。

### 与 BandPass 的区别

| | `BandPass` | `SecondOrderBandPass` |
|---|---|---|
| 阶数 | 两个一阶节串联 | 一个二阶节 |
| 中心频率定义 | 两个独立截止点 | 预畸变后的几何中点，峰值略高于 Hz 几何中点 |
| 相位 | 两级累积 | 单节 |
| 通带边缘 | 两个 -3 dB 点近似独立 | `low_hz`、`high_hz` 就是 -3 dB 点 |

需要精确控制中心频率和带宽时用二阶版；只需要粗略去掉两头时，级联一阶更直观。

### 验证

- 峰值处幅度接近 1
- `{200, 400}` / 1 kHz：200 Hz 与 400 Hz 幅度都约 0.707
- 1 Hz（远低于 10 Hz）幅度小于 0.2；300 Hz（高于 100 Hz）约 0.21，小于 0.25
- 非有限输入直通
