# low_pass.hpp

低通滤波器集合：

- `FirstOrderLowPass`：一阶，压传感器高频噪声。
- `ButterworthLowPass`：二阶巴特沃斯，通带最大平坦。
- `ChebyshevLowPass`：二阶切比雪夫 I 型，过渡带更陡，通带有纹波。

## FirstOrderLowPass

### 结构

| 成员 | 含义 |
|---|---|
| `cutoff_hz_` | 截止频率，私有，只能通过 `set_cutoff` 修改 |
| `value_` | 当前滤波输出，同时是滤波器状态，公开便于检查 |
| `update(input, dt)` | 输入一个样本和采样间隔，返回滤波结果 |
| `reset(new_value)` | 把输出复位到 `new_value`，用于上电对准或模式切换 |
| `set_cutoff(fc)` | 修改截止频率，alpha 缓存失效、状态保留 |

`update` 里 `dt` 必须有限且大于 0，否则触发断言。参数 `cutoff_hz` 必须有限且大于 0。

## 系数

```cpp
alpha = -expm1(-2π * cutoff_hz * dt)
```

这是指数形式的精确离散化，比 `dt / (rc + dt)` 更接近模拟原型。`rc + dt` 那种写法在截止频率接近采样率四分之一时偏差明显，例如 100 Hz、1 ms 时 alpha 差 20%。

用 `expm1` 而不是 `1 - exp(-x)`：`x` 很小时后者会因两个接近 1 的数相消而舍入成 0，直接丢掉整个滤波作用。

`exp` 只在第一次调用和 `dt` 变化超过 0.1% 时计算一次，结果缓存在内部，稳态每次 `update` 只有两次乘法和一次加法。缓存只以 `dt` 为键，所以截止频率必须走 `set_cutoff`，不能直接改私有成员。

## 行为约定

- **非有限输入**：原样返回，不更新状态。NaN 继续往上层走，让调用方看到传感器异常，而不是被滤波器藏起来。
- **复位**：`reset(v)` 后 `value_` 直接等于 `v`。紧接着 `update(v, dt)` 返回 `v`，不会产生渐近过程。
- **`dt` 变化**：只重算 alpha，`value` 保持，输出连续。
- **`set_cutoff`**：只让 alpha 缓存失效，`value_` 保留，下一拍按新系数继续，不会跳变。
- **中间溢出**：有限输入也可能让 `input - value_` 溢出成无穷。检测到结果非有限时按当前输入复位并返回输入，避免状态永久污染。

## 示例

```cpp
FirstOrderLowPass gyro_lpf{100.0f};             // 100 Hz
const float filtered = gyro_lpf.update(raw, 0.001f);
```

## 验证

- 阶跃输入经过一个时间常数（`1 / (2π·fc)`）后到 63.2%
- 长时间恒定输入收敛到输入值
- 非有限输入直通且 `value_` 不变
- `reset` 后立即处于稳态

## ButterworthLowPass

二阶巴特沃斯低通，内部用一个 `Biquad`。固定采样率接口。

| 成员 | 含义 |
|---|---|
| `sample_rate_hz_` | 标称采样率 |
| `cutoff_hz_` | 截止频率 |
| `biquad_` | 二阶节，系数在构造和重配时算一次 |
| `update(input)` | 输入样本，返回结果 |
| `reset(value)` | 复位到 `value` 的稳态 |
| `set_parameters(fs, fc)` | 显式重配采样率与截止频率 |
| `set_sample_rate(fs)` / `set_cutoff(fc)` | 只改其中一项 |

参数是私有的。直接改成员不会重算系数，只能通过上面三个 `set_*` 修改。

```cpp
ButterworthLowPass filter{1000.0f, 10.0f};    // 1 kHz 采样，10 Hz
const float filtered = filter.update(raw);
```

双线性变换，预畸变，`fs` 是采样率：

```
k = tan(π · fc / fs)
D = 1 + √2·k + k²
b0 = k²/D,  b1 = 2b0,  b2 = b0
a1 = 2(k² - 1)/D
a2 = (1 - √2·k + k²)/D
```

直流增益为 1，截止频率处幅度约 0.707（-3 dB）。`Q = √2/2`，通带最平坦，没有纹波。

### 为什么用固定采样率

DF-II 的内部状态依赖当前系数，不是可以沿用的输入输出历史。换系数后保持同样的状态数值，不等于保持同样的滤波状态。实测 1 kHz、10 Hz 巴特沃斯低通，恒定输入 1 到稳态后把采样间隔改成 2 ms，输出从 `0.999979` 跳到 `3.823375`。高通、切比雪夫、二阶带通同样会跳，高通从 0 跳到 `-2.592667`。

因此系数只按标称采样率算一次，`update` 不接收 `dt`。采样率或截止频率变化必须显式调用 `set_parameters` / `set_sample_rate` / `set_cutoff`，内部按上一拍输出 `reset(last_output_)` 重建稳态，输出连续但会有过渡过程。

需要真正平滑的参数过渡（不能有任何瞬态）时，状态映射或双滤波器交叉过渡都不在本类职责内，应在上层完成。

### 频率约束

- `cutoff_hz * 2 < sample_rate_hz`
- `cutoff_hz >= sample_rate_hz * 1e-3`（`BIQUAD_MIN_FREQUENCY_RATIO`）

低于下限时 `float` 系数无法准确表示极点，构造和重配都会断言。频率上限之外，系数转成 `float` 后还要通过 `Biquad` 的极点稳定判据；接近奈奎斯特时舍入会让极点落到单位圆上，同样会断言。

## ChebyshevLowPass

二阶切比雪夫 I 型低通，通带内有等波纹，过渡带比巴特沃斯更陡。固定采样率接口，用法与 `ButterworthLowPass` 相同。

```cpp
ChebyshevLowPass filter{1000.0f, 10.0f, 0.5f};    // 1 kHz 采样，10 Hz，通带波纹 0.5 dB
const float filtered = filter.update(raw);
```

波纹参数 `ripple_db` 常用 0.5 或 1.0。波纹越大，过渡带越陡，通带起伏也越大。重配走 `set_parameters(fs, fc, ripple_db)`。

系数：

```
k       = tan(π · fc / fs)
epsilon = sqrt(10^(ripple_db/10) - 1)
phi     = 0.5 · asinh(1/epsilon)
Q       = sqrt(1 + 2sinh²(phi)) / (2sinh(phi))
D       = 1 + k/Q + k²
b0 = k²/D,  b1 = 2b0,  b2 = b0
a1 = 2(k² - 1)/D
a2 = (1 - k/Q + k²)/D
```

`cutoff_hz_` 按老实现的约定是二阶节的自然频率，不是严格的纹波边缘或 -3 dB 点。需要精确幅频特性时，应以实际扫频结果为准。

直流增益为 1。
