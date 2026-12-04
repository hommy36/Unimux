# Pal 说明

`Unimux/Pal` 按平台契约与芯片实现分两层，旧的 `Pal/Inc`、`Pal/Src` 已移除。

```text
Pal/Ports/    平台无关契约,只依赖 Core,不出现 HAL 头
Pal/STM32/    上述契约的 STM32 实现,允许使用 CMSIS/HAL
```

STM32 的经典 HAL 驱动位于 `Hal1/`，C593 HAL2 驱动位于 `Hal2/`。时钟和引脚编码共用。USB CDC 适配同样按后端放在 `Hal1/stm32_usb_cdc.*`（ST USB Device）和 `Hal2/stm32_usb_cdc.*`（USBX）。[C593 HAL2 接入与端口支持](Docs/hal2.md)

## 已实现

| 契约 | 实现 | 文档 |
|---|---|---|
| `Ports/clock.hpp` | `STM32/stm32_clock.hpp/.cpp` | `Docs/clock.md` |
| `Ports/gpio.hpp` | `STM32/Hal1/stm32_gpio.hpp/.cpp` | `Docs/gpio.md` |
| `Ports/exti.hpp` | `STM32/Hal1/stm32_exti.hpp/.cpp` | `Docs/exti.md` |

SPI、CAN、UART、I2C、PWM、ADC、Flash 和 USB CDC 都已有端口与后端。可用性取决于板卡启用的 HAL 模块。各外设的配置及使用约束见 [Docs](Docs)。

## 约束

- `Ports/` 只允许包含 Core 和标准库，不得出现 `stm32h7xx_hal.h`。
- `STM32/` 允许使用 CMSIS/HAL，但不认识 Device 和业务类型。
- 芯片系列由 `STM32/stm32_series.hpp` 选择，构建系统根据 CubeMX 的设备宏自动定义 `UNIMUX_STM32_Hx`。
- 不使用动态分配；回调在 ISR 上下文执行时必须短小。
- 新代码直接依赖 Ports 接口，不提供旧 pal 的转发层。

## 构建目标

- `unimux_pal_ports`：INTERFACE，include 根为 `Unimux/pal`，因此写 `#include "Ports/clock.hpp"`。
- `unimux_pal_stm32` 在 HAL1 下链接 `stm32cubemx`。HAL2 下通过 INTERFACE 源文件继承 CubeMX2 固件目标的组件配置和 CPU 参数。

## 验证

主机侧通过假端口验证 Device。Chassis 和 Booster 可启用 `UNIMUX_BOARD_LINK_CHECK` 验证应用侧头文件和链接。外设时序需要在实板上验证。
