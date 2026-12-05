# pwm.hpp

单路 PWM 输出:频率和周期由外设决定,软件只改占空比。

## 1. 接口

```cpp
class PWMPort
{
public:
    virtual core::Status set_duty_ratio(float ratio) noexcept = 0;
    [[nodiscard]] virtual float duty_ratio() const noexcept = 0;
    virtual core::Status start() noexcept = 0;
    virtual core::Status stop() noexcept = 0;
    [[nodiscard]] virtual bool is_running() const noexcept = 0;
};
```

> 名字是 `PWMPort` 而不是 `PWMChannel`：`Channel` 在嵌入式语境里指「定时器的一个从属通道句柄」，而这里是一个完整可独立控制的 PWM 输出。

- `set_duty_ratio`:0.0~1.0,超出范围钳到边界,非有限值返回 `InvalidArgument` 且不改占空比。
- `duty_ratio`:读回当前比例,按 `CCR / (ARR + 1)` 换算。
- `start` / `stop`:启停输出;`stop` 后引脚回到无效电平,占空比设置保留。
- 构造时比较值为 0,`start` 前设置的占空比会立即生效。

## 2. STM32 实现

```cpp
class STM32PWM final : public PWMPort, public PWMStream
{
public:
    STM32PWM(TIM_HandleTypeDef &handle, std::uint32_t channel) noexcept;
};
```

- 直接写 `CCR`,不经过 HAL 的 `__HAL_TIM_SET_COMPARE` 封装以外的逻辑。
- 比例 1.0 对应 `CCR = ARR + 1`,保证全程有效,不会残留一个计数周期的窄脉冲。
- 不修改 `ARR`、预分频和引脚;这些由 CubeMX 配置。
- 只支持 `TIM_CHANNEL_1` ~ `TIM_CHANNEL_4`。

### 流式输出

HAL1 的 `STM32PWM` 同时实现 `PWMStream`，用 DMA 逐拍写 CCR，供 WS2812 这类把数据编码在占空比里的负载使用。HAL2 在 `USE_HAL_TIM_DMA=1` 时提供同样的 `write_stream()`；未开启时该方法返回 `Unsupported`，但类型仍可交给 `WS2812PWM`。HAL2 的 DMA 缓冲按 32 位比较值配置，长度以字节传入。

**契约留白**：`write_stream()` 返回后，该通道的占空比状态是**未定义**的。调用方不得依赖「停在最后一拍」还是「归零」——换一个后端行为就变，依赖它会让 WS2812 偶发把最后一颗灯的颜色保持住。这是刻意留白，不是实现缺陷。

## 3. CubeMX 前提

1. 定时器配置为 PWM Generation,选择对应通道。
2. 计数周期和预分频按目标频率设置,库不改频率。
3. 引脚配置为复用推挽,按驱动需求选择上拉/下拉。
4. 不需要开定时器中断或 DMA。

## 4. 典型用法

```cpp
platform::PWM fan_pwm{htim1, TIM_CHANNEL_1};

fan_pwm.set_duty_ratio(0.35f);
fan_pwm.start();

// 急停
fan_pwm.stop();
```

- 频率在 CubeMX 里定,换频率要改工程配置,不在运行时改。
- 需要反相输出时在 CubeMX 里设置通道极性,不要在软件里用 `1.0 - ratio` 模拟。

## 5. 失败语义

| 情况 | 结果 |
|---|---|
| 比例是 NaN / Inf | `InvalidArgument`,占空比不变 |
| 外设句柄为空 | `InvalidArgument` |
| `HAL_TIM_PWM_Start` 失败 | `PlatformError`,`is_running()` 保持原值 |
| 比例小于 0 或大于 1 | 钳到 0 或 1,返回 `Ok` |

## 6. 验证清单

- `set_duty_ratio(0.5)` 后示波器测得高电平时间约为周期的 50%。
- 比例 0 时输出常低,比例 1 时输出常高,没有窄毛刺。
- `stop()` 后输出回到无效电平,重新 `start()` 恢复原占空比。
- 传入 NaN 返回 `InvalidArgument`,输出不变。
