# STM32 平台入口

应用的板级装配包含 `include/unimux/pal/platform/platform.hpp`，并链接 `unimux_pal_stm32`。CMake 将平台和芯片系列宏随目标传给使用方。公共端口由 `unimux_pal_ports` 提供。

板级装配持有后端对象，通过构造函数把所需端口传给 Device。平台头提供 `Clock`、`GPIO`、`EXTIPort`、`CAN`、`UART`、`Watchdog`、`Timer` 等后端类型别名，以及统一的 `UARTMode`。

两代后端在**端口类型**上同构：驱动类型都在 `unimux::pal::stm32`，别名都在 `Platform/STM32/` 下，按 `UNIMUX_HAL1` / `UNIMUX_HAL2` 二选一。别名跟随 HAL 模块开关，**模块没启用就不提供对应别名**，应用可以用 `#if defined` 判断能力。

## 装配约定

`Ports/` 是 Device/Module 看到的接口；板级装配负责创建具体后端对象。HAL1/HAL2 的别名同名，但构造参数按后端不同：

| 类型 | HAL1 | HAL2 |
|---|---|---|
| `SPI` | `STM32SPI{SPI_HandleTypeDef&}` | `STM32SPI{hal_spi_handle_t&, GPIO&}` |
| `EXTIPort` | 默认构造 | `STM32EXTI{std::span<hal_exti_handle_t* const>}` |
| `I2C` | `STM32I2C{I2C_HandleTypeDef&}` | `STM32I2C{hal_i2c_handle_t&, Reinitialize}` |
| `Flash` | `STM32Flash{region_start, region_size}` | `STM32Flash{hal_flash_handle_t&, region_start, region_size}` |
| `USBCDC` | `STM32USBCDC{USBD_HandleTypeDef&}` | 默认构造 + `activate()` |

因此移植时只改**构建宏和板级装配**，Device/Module 代码不变。这和 LibXR 的做法一致：应用代码只持有抽象接口的引用，板级代码负责 `STM32UART{&huart1, ...}` 这类具体构造。

后端引脚映射在 `include/unimux/pal/platform/stm32/hal1/stm32_pin_map.hpp` / `include/unimux/pal/platform/stm32/hal2/stm32_pin_map.hpp`，公共 Pin 编码/解码在 `include/unimux/pal/platform/stm32/stm32_pin_codec.hpp`。

配置相关的能力（CAN FD 是否启用、PWM 流式 DMA 是否配置）由板级代码按实际配置直接使用，失败时以 `send()` / `write_stream()` 返回的 `Status` 为准；模块级能力仍由 `#if` 别名判断。库不额外提供 `supports_*` 运行时查询接口。

别名块之前会 `#undef` 掉 `CAN` / `SPI` / `UART` / `FDCAN` / `I2C`:f0 / f3 / l4 的设备头把 `CAN` 定义成外设基址宏,不清掉的话 `platform::CAN` 在这三族直接编不过。

`UARTMode` 定义在 `include/unimux/pal/ports/uart.hpp`，只有 `Interrupt` 和 `DMA` 两个取值，表达"字节由谁搬运"；两个后端的 `DMA` 都使用 direct/normal DMA + IDLE 重挂：Hal1 在 F4/H7 用经典 DMA Normal，在 H5/U5 用 GPDMA direct；Hal2 在 C5 用 GPDMA direct。

```cpp
namespace platform = unimux::pal::platform;

platform::Clock clock;
platform::GPIO gpio;
platform::EXTIPort exti;
```

两个 H7 固件都可用 `-DUNIMUX_BOARD_LINK_CHECK=ON` 启用应用侧编译及链接检查。
