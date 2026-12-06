# 定时器

硬件定时器的周期中断。存在的理由：1 kHz 控制环靠 RTOS tick 唤醒时抖动受 tick 限制（1 kHz tick 下没有余量），硬件定时器 + 高优先级更新中断是机器人控制的常规做法。裸机工程也用它做周期基准。

不负责：PWM 输出（`PWMPort`）、计时读秒（`ClockPort`）。

## 契约

```cpp
class TimerPort
{
public:
    using Callback = core::Callback<void(bool in_isr) noexcept>;

    [[nodiscard]] virtual core::Status start(core::Duration period) noexcept = 0;
    [[nodiscard]] virtual core::Status stop() noexcept;
    virtual void set_callback(Callback callback) noexcept;
    [[nodiscard]] virtual bool is_running() const noexcept;
};
```

## 约束与坑

- **周期超范围返回 `OutOfRange`，不钳位。** 静默钳到边界值会让控制环的节拍悄悄变成别的值，比启动失败更难查。HAL1 后端的重装值按最保守的 16 位判断（`0x10000` 上限），高级定时器虽然有更宽的位宽，也不放宽这个判断。
- **`set_callback` 只允许在 `start()` 之前调用。** 运行期改绑需要平台临界区保护，目前后端只在赋值时关中断，没有做完整的两阶段保护。
- **回调在临界区外触发，可被更高优先级中断重入。** 目标必须可重入。
- **`start()` 在已运行时只改周期。** 更新重装值并清零计数器，不重复启动更新中断；下一次更新事件就按新周期触发。
- **和 PWM 共用 TIM 外设但语义不同。** 一个要更新中断，一个要输出波形；同一个定时器不要同时当两种用。

## 后端支持

| 后端 | 实现 | 说明 |
|---|---|---|
| HAL1 | `include/unimux/pal/platform/stm32/hal1/stm32_timer.hpp、src/pal/platform/stm32/hal1/stm32_timer.cpp` | `STM32Timer(TIM_HandleTypeDef &, std::uint32_t counter_hz)` |
| HAL2 | — | 目前只暴露输出比较（OC）API，没有基础定时器的周期中断接口，因此没有后端 |

`counter_hz` 是**已过分频后**的计数器速率，不是总线时钟。后端按 `ARR = counter_hz × period − 1` 换算，所以调用方必须把 CubeMX 里 `Prescaler` 之后的频率传进来。

```cpp
platform::Timer timer{*mx_tim6_gethandle(), 1'000'000U};   // 1 MHz 计数
timer.set_callback(pal::TimerPort::Callback{&on_tick, &ctrl});
(void)timer.start(core::us{1000});                          // 1 kHz
```

## 验证

- 主机侧只验证契约默认实现（`stop` 返回 `Unsupported`、`is_running` 为 `false`）。
- 板上：1 kHz 周期中断连续跑，用示波器或翻转引脚确认周期抖动小于一个计数周期；把周期设成重装值放不下的值，确认返回 `OutOfRange` 而不是就地钳位。
