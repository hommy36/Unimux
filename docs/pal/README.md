@page pal Pal 说明

`Unimux/Pal` 按平台契约与芯片实现分两层，旧的 `Pal/Inc`、`Pal/Src` 已移除。

```text
Pal/Ports/    平台无关契约,只依赖 Core,不出现 HAL 头
Pal/Platform/STM32/    上述契约的 STM32 实现,允许使用 CMSIS/HAL
```

STM32 的经典 HAL 驱动位于 `Hal1/`，C593 HAL2 驱动位于 `Hal2/`。时钟和引脚编码共用。后端引脚映射在 `include/unimux/pal/platform/stm32/hal1/stm32_pin_map.hpp` 和 `include/unimux/pal/platform/stm32/hal2/stm32_pin_map.hpp`，公共 Pin 编码/解码在 `include/unimux/pal/platform/stm32/stm32_pin_codec.hpp`。USB CDC 适配同样按后端放在 `Hal1/stm32_usb_cdc.*`（ST USB Device）和 `Hal2/stm32_usb_cdc.*`（USBX）。[C593 HAL2 接入与端口支持](hal2.md)

## 已实现

| 契约 | 实现 | 文档 |
|---|---|---|
| `include/unimux/pal/ports/clock.hpp` | `include/unimux/pal/platform/stm32/stm32_clock.hpp、pal/platform/stm32/stm32_clock.cpp` | `clock.md` |
| `include/unimux/pal/ports/gpio.hpp` | `include/unimux/pal/platform/stm32/hal1/stm32_gpio.hpp、pal/platform/stm32/hal1/stm32_gpio.cpp`、`include/unimux/pal/platform/stm32/hal2/stm32_gpio.hpp、pal/platform/stm32/hal2/stm32_gpio.cpp` | `gpio.md` |
| `include/unimux/pal/ports/exti.hpp` | `include/unimux/pal/platform/stm32/hal1/stm32_exti.hpp、pal/platform/stm32/hal1/stm32_exti.cpp`、`include/unimux/pal/platform/stm32/hal2/stm32_exti.hpp、pal/platform/stm32/hal2/stm32_exti.cpp` | `exti.md` |
| `include/unimux/pal/ports/can.hpp` | `include/unimux/pal/platform/stm32/hal1/stm32_fdcan.hpp、pal/platform/stm32/hal1/stm32_fdcan.cpp`、`include/unimux/pal/platform/stm32/hal1/stm32_bxcan.hpp、pal/platform/stm32/hal1/stm32_bxcan.cpp`、`include/unimux/pal/platform/stm32/hal2/stm32_fdcan.hpp、pal/platform/stm32/hal2/stm32_fdcan.cpp` | `can.md` |
| `include/unimux/pal/ports/uart.hpp` | `include/unimux/pal/platform/stm32/hal1/stm32_uart.hpp、pal/platform/stm32/hal1/stm32_uart.cpp`、`include/unimux/pal/platform/stm32/hal2/stm32_uart.hpp、pal/platform/stm32/hal2/stm32_uart.cpp`；USB CDC 后端 `include/unimux/pal/platform/stm32/hal1/stm32_usb_cdc.hpp、pal/platform/stm32/hal1/stm32_usb_cdc.cpp`、`include/unimux/pal/platform/stm32/hal2/stm32_usb_cdc.hpp、pal/platform/stm32/hal2/stm32_usb_cdc.cpp` | `uart.md`、`usb_cdc.md` |
| `include/unimux/pal/ports/spi.hpp` | `include/unimux/pal/platform/stm32/hal1/stm32_spi.hpp、pal/platform/stm32/hal1/stm32_spi.cpp`、`include/unimux/pal/platform/stm32/hal2/stm32_spi.hpp、pal/platform/stm32/hal2/stm32_spi.cpp` | `spi.md` |
| `include/unimux/pal/ports/i2c.hpp` | `include/unimux/pal/platform/stm32/hal1/stm32_i2c.hpp、pal/platform/stm32/hal1/stm32_i2c.cpp`、`include/unimux/pal/platform/stm32/hal2/stm32_i2c.hpp、pal/platform/stm32/hal2/stm32_i2c.cpp` | `i2c.md` |
| `include/unimux/pal/ports/pwm.hpp` | `include/unimux/pal/platform/stm32/hal1/stm32_pwm.hpp、pal/platform/stm32/hal1/stm32_pwm.cpp`、`include/unimux/pal/platform/stm32/hal2/stm32_pwm.hpp、pal/platform/stm32/hal2/stm32_pwm.cpp` | `pwm.md` |
| `include/unimux/pal/ports/adc.hpp` | `include/unimux/pal/platform/stm32/hal1/stm32_adc.hpp、pal/platform/stm32/hal1/stm32_adc.cpp`、`include/unimux/pal/platform/stm32/hal2/stm32_adc.hpp、pal/platform/stm32/hal2/stm32_adc.cpp` | `adc.md` |
| `include/unimux/pal/ports/flash.hpp` | `include/unimux/pal/platform/stm32/hal1/stm32_flash.hpp、pal/platform/stm32/hal1/stm32_flash.cpp`、`include/unimux/pal/platform/stm32/hal2/stm32_flash.hpp、pal/platform/stm32/hal2/stm32_flash.cpp` | `flash.md` |
| `include/unimux/pal/ports/watchdog.hpp` | `include/unimux/pal/platform/stm32/hal1/stm32_watchdog.hpp、pal/platform/stm32/hal1/stm32_watchdog.cpp`、`include/unimux/pal/platform/stm32/hal2/stm32_watchdog.hpp、pal/platform/stm32/hal2/stm32_watchdog.cpp` | `watchdog.md` |
| `include/unimux/pal/ports/timer.hpp` | `include/unimux/pal/platform/stm32/hal1/stm32_timer.hpp、pal/platform/stm32/hal1/stm32_timer.cpp`(HAL2 暂无后端) | `timer.md` |

USB CDC 后端（`include/unimux/pal/platform/stm32/hal1/stm32_usb_cdc.hpp、pal/platform/stm32/hal1/stm32_usb_cdc.cpp`、`include/unimux/pal/platform/stm32/hal2/stm32_usb_cdc.hpp、pal/platform/stm32/hal2/stm32_usb_cdc.cpp`）实现的是 `pal::UARTPort` 契约，所以归在 UART 那一行，没有单独的 USB CDC 契约；它的用法见 [usb_cdc.md](usb_cdc.md)。

看门狗有两代 STM32 后端：Hal1 走 HAL 的 IWDG 模块（工程需打开 `HAL_IWDG_MODULE_ENABLED`），Hal2 直接写 IWDG 寄存器（LL 层，不依赖 HAL 模块开关）。可用性取决于板卡启用的 HAL 模块。各外设的配置及使用约束见[本目录](.)。

## 约束

- `Ports/` 只允许包含 Core 和标准库，不得出现 `stm32h7xx_hal.h`。
- `Platform/STM32/` 允许使用 CMSIS/HAL，但不认识 Device 和业务类型。
- 芯片系列由 `include/unimux/pal/platform/stm32/stm32_series.hpp` 选择，构建系统根据 CubeMX 的设备宏自动定义 `UNIMUX_STM32_Hx`。
- 不使用动态分配；回调在 ISR 上下文执行时必须短小。
- 新代码直接依赖 Ports 接口，不提供旧 pal 的转发层。
- `Ports/` 是 Device/Module 看到的接口；板级装配持有 `platform::Xxx` 对象。HAL1/HAL2 的构造签名不保证一致（`SPI`、`EXTI`、`I2C`、`Flash`、`USBCDC` 等），移植时改板级装配和构建宏即可，Device/Module 代码不变。
- CAN/UART/Clock 的生命周期也进了契约：板级装配应通过 `pal::XXXPort&` 调用 `start()` / `stop()` / `init()`，这样换后端只改构造参数。
- 能力以编译期 `#if`/别名是否存在为准；配置相关的能力（CAN FD、PWM 流式 DMA）由调用方按板级配置直接使用，失败时以 `Status` 为准。不额外提供 `supports_*` 运行时查询接口。

## 构建目标

- `unimux_pal_ports`：INTERFACE，与其它层共用同一个 include 根 `include/`，因此写 `#include "unimux/pal/ports/clock.hpp"`。
- `unimux_pal_stm32` 对消费方统一是 INTERFACE，转发到后端库 `unimux_pal_stm32_hal1` 或 `unimux_pal_stm32_hal2`。HAL1 与提供 `stm32cubemx` 目标的 HAL2 工程把后端编成静态库，源码只编译一次；CubeMX2 工程不提供 `stm32cubemx` 目标，HAL2 源码仍随固件目标编译，继承其组件配置和 CPU 参数。消费方只链接 `unimux_pal_stm32`。

## 验证

主机侧通过假端口验证 Device。Chassis 和 Booster 可启用 `UNIMUX_BOARD_LINK_CHECK` 验证应用侧头文件和链接。外设时序需要在实板上验证。

## 文档索引

@subpage md_docs_2pal_2adc

@subpage md_docs_2pal_2can

@subpage md_docs_2pal_2clock

@subpage md_docs_2pal_2dma__buffer

@subpage md_docs_2pal_2exti

@subpage md_docs_2pal_2flash

@subpage md_docs_2pal_2gpio

@subpage md_docs_2pal_2hal2

@subpage md_docs_2pal_2i2c

@subpage md_docs_2pal_2platform

@subpage md_docs_2pal_2pwm

@subpage md_docs_2pal_2spi

@subpage md_docs_2pal_2timer

@subpage md_docs_2pal_2uart

@subpage md_docs_2pal_2usb__cdc

@subpage md_docs_2pal_2watchdog
