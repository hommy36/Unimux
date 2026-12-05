# Pal 说明

`Unimux/Pal` 按平台契约与芯片实现分两层，旧的 `Pal/Inc`、`Pal/Src` 已移除。

```text
Pal/Ports/    平台无关契约,只依赖 Core,不出现 HAL 头
Pal/Platform/STM32/    上述契约的 STM32 实现,允许使用 CMSIS/HAL
```

STM32 的经典 HAL 驱动位于 `Hal1/`，C593 HAL2 驱动位于 `Hal2/`。时钟和引脚编码共用。后端引脚映射在 `Hal1/stm32_pin_map.hpp` 和 `Hal2/stm32_pin_map.hpp`，公共 Pin 编码/解码在 `Platform/STM32/stm32_pin_codec.hpp`。USB CDC 适配同样按后端放在 `Hal1/stm32_usb_cdc.*`（ST USB Device）和 `Hal2/stm32_usb_cdc.*`（USBX）。[C593 HAL2 接入与端口支持](Docs/hal2.md)

## 已实现

| 契约 | 实现 | 文档 |
|---|---|---|
| `Ports/clock.hpp` | `Platform/STM32/stm32_clock.hpp/.cpp` | `Docs/clock.md` |
| `Ports/gpio.hpp` | `Platform/STM32/Hal1/stm32_gpio.hpp/.cpp`、`Platform/STM32/Hal2/stm32_gpio.hpp/.cpp` | `Docs/gpio.md` |
| `Ports/exti.hpp` | `Platform/STM32/Hal1/stm32_exti.hpp/.cpp`、`Platform/STM32/Hal2/stm32_exti.hpp/.cpp` | `Docs/exti.md` |
| `Ports/can.hpp` | `Platform/STM32/Hal1/stm32_fdcan.hpp/.cpp`、`Platform/STM32/Hal1/stm32_bxcan.hpp/.cpp`、`Platform/STM32/Hal2/stm32_fdcan.hpp/.cpp` | `Docs/can.md` |
| `Ports/uart.hpp` | `Platform/STM32/Hal1/stm32_uart.hpp/.cpp`、`Platform/STM32/Hal2/stm32_uart.hpp/.cpp`；USB CDC 后端 `Platform/STM32/Hal1/stm32_usb_cdc.hpp/.cpp`、`Platform/STM32/Hal2/stm32_usb_cdc.hpp/.cpp` | `Docs/uart.md`、`Docs/usb_cdc.md` |
| `Ports/spi.hpp` | `Platform/STM32/Hal1/stm32_spi.hpp/.cpp`、`Platform/STM32/Hal2/stm32_spi.hpp/.cpp` | `Docs/spi.md` |
| `Ports/i2c.hpp` | `Platform/STM32/Hal1/stm32_i2c.hpp/.cpp`、`Platform/STM32/Hal2/stm32_i2c.hpp/.cpp` | `Docs/i2c.md` |
| `Ports/pwm.hpp` | `Platform/STM32/Hal1/stm32_pwm.hpp/.cpp`、`Platform/STM32/Hal2/stm32_pwm.hpp/.cpp` | `Docs/pwm.md` |
| `Ports/adc.hpp` | `Platform/STM32/Hal1/stm32_adc.hpp/.cpp`、`Platform/STM32/Hal2/stm32_adc.hpp/.cpp` | `Docs/adc.md` |
| `Ports/flash.hpp` | `Platform/STM32/Hal1/stm32_flash.hpp/.cpp`、`Platform/STM32/Hal2/stm32_flash.hpp/.cpp` | `Docs/flash.md` |
| `Ports/watchdog.hpp` | `Platform/STM32/Hal1/stm32_watchdog.hpp/.cpp`、`Platform/STM32/Hal2/stm32_watchdog.hpp/.cpp` | `Docs/watchdog.md` |
| `Ports/timer.hpp` | `Platform/STM32/Hal1/stm32_timer.hpp/.cpp`(HAL2 暂无后端) | `Docs/timer.md` |

USB CDC 后端（`Hal1/stm32_usb_cdc.hpp/.cpp`、`Hal2/stm32_usb_cdc.hpp/.cpp`）实现的是 `pal::UARTPort` 契约，所以归在 UART 那一行，没有单独的 USB CDC 契约；它的用法见 [Docs/usb_cdc.md](Docs/usb_cdc.md)。

看门狗有两代 STM32 后端：Hal1 走 HAL 的 IWDG 模块（工程需打开 `HAL_IWDG_MODULE_ENABLED`），Hal2 直接写 IWDG 寄存器（LL 层，不依赖 HAL 模块开关）。可用性取决于板卡启用的 HAL 模块。各外设的配置及使用约束见 [Docs](Docs)。

## 约束

- `Ports/` 只允许包含 Core 和标准库，不得出现 `stm32h7xx_hal.h`。
- `Platform/STM32/` 允许使用 CMSIS/HAL，但不认识 Device 和业务类型。
- 芯片系列由 `Platform/STM32/stm32_series.hpp` 选择，构建系统根据 CubeMX 的设备宏自动定义 `UNIMUX_STM32_Hx`。
- 不使用动态分配；回调在 ISR 上下文执行时必须短小。
- 新代码直接依赖 Ports 接口，不提供旧 pal 的转发层。
- `Ports/` 是 Device/Module 看到的接口；板级装配持有 `platform::Xxx` 对象。HAL1/HAL2 的构造签名不保证一致（`SPI`、`EXTI`、`I2C`、`Flash`、`USBCDC` 等），移植时改板级装配和构建宏即可，Device/Module 代码不变。
- CAN/UART/Clock 的生命周期也进了契约：板级装配应通过 `pal::XXXPort&` 调用 `start()` / `stop()` / `init()`，这样换后端只改构造参数。
- 能力以编译期 `#if`/别名是否存在为准；配置相关的能力（CAN FD、PWM 流式 DMA）由调用方按板级配置直接使用，失败时以 `Status` 为准。不额外提供 `supports_*` 运行时查询接口。

## 构建目标

- `unimux_pal_ports`：INTERFACE，include 根为 `Unimux/pal`，因此写 `#include "Ports/clock.hpp"`。
- `unimux_pal_stm32` 对消费方统一是 INTERFACE：HAL1 下转发到内部静态库 `unimux_pal_stm32_hal1`（链接 `stm32cubemx`），HAL2 下通过 INTERFACE 源文件继承 CubeMX2 固件目标的组件配置和 CPU 参数。消费方只链接 `unimux_pal_stm32`。

## 验证

主机侧通过假端口验证 Device。Chassis 和 Booster 可启用 `UNIMUX_BOARD_LINK_CHECK` 验证应用侧头文件和链接。外设时序需要在实板上验证。
