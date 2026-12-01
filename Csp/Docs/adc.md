# adc.hpp

规则组 ADC 批次采样:阻塞轮询,按 rank 顺序读原始值并换算电压。

## 1. 接口

```cpp
class AdcPort
{
public:
    virtual bool read(std::uint16_t *values, std::size_t count,
                      std::uint32_t timeout_ms) noexcept = 0;
    [[nodiscard]] virtual std::size_t channels() const noexcept = 0;
    [[nodiscard]] virtual float to_voltage(std::uint16_t raw) const noexcept = 0;
};
```

- `read`:启动一次转换,按 rank 顺序读 `count` 个值;`count` 必须等于 `channels()`。
- `channels`:CubeMX 里配置的规则组 rank 数量。
- `to_voltage`:按 Vref 和分辨率换算成伏特。
- 失败是原子的:超时或参数非法时 `values` 完全不变。

## 2. STM32 实现

```cpp
class Stm32Adc final : public AdcPort
{
public:
    static constexpr std::size_t MAX_RANKS = 16U;

    explicit Stm32Adc(ADC_HandleTypeDef &handle, std::uint32_t vref_mv = 3300U) noexcept;
};
```

- `HAL_ADC_Start` → 逐个 rank `HAL_ADC_PollForConversion` + `HAL_ADC_GetValue` → `HAL_ADC_Stop`。
- 先读到局部缓冲,全部成功后才拷给调用方。
- 分辨率从 `handle.Init.Resolution` 推导;F1 固定 12 位。
- `vref_mv` 是板级参数,由应用显式传入;默认 3300 mV。
- 不修改通道、采样时间和 rank 顺序,这些由 CubeMX 配置。

## 3. CubeMX 前提

1. ADC 使能,按需要的顺序配置规则组 rank 和采样时间。
2. 引脚配置为模拟输入。
3. 不使用连续转换、扫描 DMA 或模拟看门狗,本实现每次调用自行启停。
4. `NbrOfConversion` 与实际使用的 rank 数一致。

## 4. 典型用法

```cpp
platform::Adc battery_adc{hadc1, 3300U};    // Vref 3.3 V

std::uint16_t raw[2]{};
if (battery_adc.read(raw, battery_adc.channels(), 5U))
{
    const float voltage_v = battery_adc.to_voltage(raw[0]);
    // 分压比换算属于板级,由应用自己做
}
```

- 换算只负责 ADC 引脚电压,分压、运放增益和零偏由应用处理。
- 多路采样一次 `read` 完成,不要在循环里反复 `read` 单路。

## 5. 失败语义

| 情况 | 结果 |
|---|---|
| `values` 为空、`count == 0` | `false` |
| `count != channels()` 或超过 16 | `false` |
| 中断上下文或关中断状态调用 | `false` |
| `HAL_ADC_Start` 返回非 OK | `false` |
| 任一 rank 转换超时 | `false`,`values` 不变 |

`timeout_ms` 是每个 rank 的超时,不是整批的总超时。

## 6. 验证清单

- 输入已知电压(如 1.65 V),`to_voltage` 结果误差在 ADC 分辨率范围内。
- 两路同时采样,顺序与 CubeMX 的 rank 一致。
- 断开输入后读数接近 0,不出现卡死。
- 中断里调用返回 `false`。
