# STM32 平台入口

应用的板级装配包含 `Platform/platform.hpp`，并链接 `unimux_pal_stm32`。CMake 将平台和芯片系列宏随目标传给使用方。公共端口由 `unimux_pal_ports` 提供。

板级装配持有后端对象，通过构造函数把所需端口传给 Device。平台头提供 `Clock`、`Gpio`、`Exti`、`Can`、`Uart` 等后端类型别名，以及统一的 `UartMode`。

两代后端同构：驱动类型都在 `unimux::pal::stm32`，别名都在 `Platform/Stm32/` 下，按 `UNIMUX_HAL1` / `UNIMUX_HAL2` 二选一。别名跟随 HAL 模块开关，**模块没启用就不提供对应别名**，应用可以用 `#if defined` 判断能力。

`UartMode` 定义在 `Pal/Ports/uart.hpp`，只有 `Interrupt` 和 `Dma` 两个取值，表达"字节由谁搬运"；Hal1 的 `Dma` 用 Normal DMA + IDLE，Hal2 的 `Dma` 用循环链表 DMA，差异留在后端内部。

```cpp
namespace platform = unimux::pal::platform;

platform::Clock clock;
platform::Gpio gpio;
platform::Exti exti;
```

两个 H7 固件都可用 `-DUNIMUX_BOARD_LINK_CHECK=ON` 启用应用侧编译及链接检查。
