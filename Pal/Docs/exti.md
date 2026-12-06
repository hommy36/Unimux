# 外部中断端口

## 1. 职责

把引脚绑定到外部中断，并在中断到来时把控制权交给注册的回调：

- `attach`：配置引脚为中断输入，登记回调。
- `detach`：解除绑定，引脚恢复为模拟态。

不负责：NVIC 使能与优先级、去抖、业务判断、等待队列。这些属于 CubeMX 配置或 Device/Module 层。

## 2. 契约

| 接口 | 返回 | 说明 |
|---|---|---|
| `attach(pin, edge, pull, callback)` | `core::Status` | 线已占用返回 `Busy`，引脚非法或回调为空返回 `InvalidArgument` |
| `detach(pin)` | `core::Status` | 未绑定或引脚不匹配返回 `InvalidArgument` |

回调签名：

```cpp
using EXTICallback = core::Callback<void(bool in_isr) noexcept>;
```

上下文装在 `Callback` 内部，用来区分多个引脚。

- `in_isr` 由后端现场判定，不硬编码；应用不需要自己判断「我在不在中断里」。
- 签名带 `noexcept`：异常穿过中断边界在裸机是 HardFault，没有兜底。目标必须自身声明 `noexcept`，由 `core::Callback` 构造函数的 `static_assert` 保证，详见 [callback.md](../../Core/Docs/callback.md)。

## 3. EXTI 线共享规则

STM32 的 EXTI 线按**引脚编号**编号，不按端口：`PA5`、`PB5`、`PC5` 共用 `EXTI5`。因此：

- 实现以引脚编号 `0..15` 作为槽位，每个槽位最多一个绑定。
- `attach` 时如果该编号已被其他端口占用，返回 `Busy`，不做抢占。
- `detach` 校验完整引脚一致，防止误释放别人的线。

这条规则来源于硬件，端口层不做额外抽象。

## 4. 中断上下文约束

回调在 ISR 中执行，必须满足：

- 执行时间短，不做浮点长运算、不做阻塞等待、不做动态分配。
- 只调用 RTOS 的 `FromISR` 接口。
- 需要搬运数据时，用队列或信号量把工作交给任务。
- 目标函数必须自身声明 `noexcept`，编译期由 `static_assert` 保证。

`dispatch_exti` 只在中断里调用，本身不加锁。

## 5. NVIC 配置

`attach` 只配置 GPIO 和 EXTI 线，**不改 NVIC**。中断能否进入 CPU 取决于：

- CubeMX 中使能了对应的 `EXTIx_IRQn` 和 `EXTI9_5_IRQn`、`EXTI15_10_IRQn`；
- 优先级已按系统要求设置。

这样 pal 不替系统决定中断优先级，符合分层约定。

## 6. 回调接线

本模块定义 HAL 的弱回调并分发：

```cpp
extern "C" void HAL_GPIO_EXTI_Callback(uint16_t pin_mask)
{
    unimux::pal::stm32::dispatch_exti(pin_mask);
}
```

应用侧不要重复定义同名函数，否则链接会报重复符号。`dispatch_exti` 也对外公开，便于主机测试或在自定义中断入口里调用。

HAL 的 `EXTIx_IRQHandler` 会调用 `HAL_GPIO_EXTI_IRQHandler`，后者清除挂起位后再调用回调，因此回调里不需要手动清标志。

## 7. 引脚状态

- `attach` 用 HAL 把引脚配置为 `GPIO_MODE_IT_RISING`、`IT_FALLING` 或 `IT_RISING_FALLING`，并按参数设置上下拉。
- `detach` 调用 `HAL_GPIO_DeInit`，H7 上会恢复为模拟态，降低漏电。
- 同一个引脚如果之前被 `GPIO` 配成输出，`attach` 会覆盖为输入，调用方要自行保证不冲突。

## 8. 用法

```cpp
#include "unimux/pal/ports/exti.hpp"
#include "unimux/pal/platform/stm32/stm32_pin_codec.hpp"

struct ButtonContext
{
    volatile bool is_pressed{false};
};

void on_button(void *context, bool in_isr) noexcept
{
    auto *button = static_cast<ButtonContext *>(context);
    button->is_pressed = true;
}

ButtonContext button_context;

const core::Status status = exti.attach(unimux::pal::stm32::PC13, unimux::pal::Edge::Falling,
                                        unimux::pal::PinPull::Up, {&on_button, &button_context});
if (!status.is_ok())
{
    // Busy 表示该 EXTI 线已被占用,InvalidArgument 表示引脚非法或回调为空
}
```

任务侧轮询标志并把工作搬到任务：

```cpp
if (button_context.pressed)
{
    button_context.pressed = false;
    // 处理按键
}
```

## 9. 验证清单

- [ ] 同一编号的第二个 `attach` 返回 `Busy`，原有绑定不受影响。
- [ ] `detach` 后引脚为模拟态，无输入电流。
- [ ] 上升沿、下降沿、双边沿三种模式触发次数正确。
- [ ] 回调里只置标志，不阻塞。
- [ ] 未使能 NVIC 时 `attach` 成功但中断不触发，行为符合预期。
- [ ] 应用侧没有重复定义 `HAL_GPIO_EXTI_Callback`。
