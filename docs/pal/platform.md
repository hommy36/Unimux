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

别名块之前会 `#undef` 掉 `CAN` / `SPI` / `UART` / `FDCAN` / `I2C`：f0 / f3 / l4 的设备头把 `CAN` 定义成外设基址宏,不清掉的话 `platform::CAN` 在这三族直接编不过。

`UARTMode` 定义在 `include/unimux/pal/ports/uart.hpp`，只有 `Interrupt` 和 `DMA` 两个取值，表达"字节由谁搬运"；两个后端的 `DMA` 都使用 direct/normal DMA + IDLE 重挂：Hal1 在 F4/H7 用经典 DMA Normal，在 H5/U5 用 GPDMA direct；Hal2 在 C5 用 GPDMA direct。

```cpp
namespace platform = unimux::pal::platform;

platform::Clock clock;
platform::GPIO gpio;
platform::EXTIPort exti;
```

两个 H7 固件都可用 `-DUNIMUX_BOARD_LINK_CHECK=ON` 启用应用侧编译及链接检查。

## DMA 缓冲区段

H7/F7 的 DTCM 不能被 DMA 访问,且 D-Cache 与 DMA 之间需要一致性维护。库把 UART / SPI / I2C 的 DMA 暂存缓冲和 PWM 的比较值数组放进 `.dma_buffer` 段,链接脚本必须提供这一输出段,并把它落到 DMA 可达的 RAM(AXI SRAM 或 SRAM1/2/3)。只定义 `UNIMUX_DMA_BUFFER_SECTION` 而不在链接脚本里引用该段,缓冲仍可能落进 DTCM,DMA 会一直搬不动数据。

段位置、RAM 选择、MPU non-cacheable 与验证方法见 [dma_buffer.md](dma_buffer.md)。

## M0/M0+ 的原子符号兜底

ARMv6-M（Cortex-M0 / M0+）没有 LDREX/STREX，GCC 对 `std::atomic` 的 `fetch_add` / `fetch_or` / `exchange` / `compare_exchange` 一律生成 `__atomic_*` 调用，期望由 `libatomic` 提供。STM32CubeCLT 的工具链不带 `libatomic.a`，链接期会直接缺符号。

`pal/platform/stm32/stm32_atomic_shim.cpp` 在 `__ARM_ARCH_6M__` 下用 PRIMASK 临界区提供这些符号，编进 `unimux_pal_stm32_hal1`。单核上关中断同时挡住 ISR 与任务切换，临界区隐含全序，因此 `memory_order` 参数可以忽略。非 ARMv6-M 目标下该文件不产生任何代码，M3+ 仍由编译器内联。

两点约束：

- 覆盖范围只有 1 字节与 4 字节的读改写。将来若用到 2 / 8 字节的读改写，链接会明确报缺符号，届时在该文件补齐。
- 签名必须与 GCC 的内置声明逐字一致。4 字节版本用 `unsigned int` 而不是 `std::uint32_t`：ARM EABI 上 `std::uint32_t` 是 `unsigned long`，与内置声明的 `unsigned int` 类型不同，写成后者会报 `ambiguates built-in declaration`。

`RingBuffer` 与 `LatestValue` 只做 load/store，不受影响。
