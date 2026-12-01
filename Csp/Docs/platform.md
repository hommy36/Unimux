# STM32 平台入口

应用的板级装配包含 `Platform/platform.hpp`，并链接 `unimux_csp_stm32`。CMake 将平台和芯片系列宏随目标传给使用方。公共端口由 `unimux_csp_ports` 提供。

板级装配持有后端对象，通过构造函数把所需端口传给 Device。平台头提供 `Clock`、`Gpio`、`Exti`、`Can`、`Uart` 等后端类型别名，以及统一的 `UartRxMode`。

两代后端同构：驱动类型都在 `unimux::csp::stm32`，别名都在 `Platform/Stm32/` 下，按 `UNIMUX_HAL1` / `UNIMUX_HAL2` 二选一。别名跟随 HAL 模块开关，**模块没启用就不提供对应别名**，应用可以用 `#if defined` 判断能力。

`UartRxMode` 定义在 `Csp/Ports/uart.hpp`，三个取值全后端可见；`DmaIdle` 只由 Hal1 实现，`CircularDmaIdle` 只由 Hal2 实现，不支持的取值在 `start()` 返回 `false`。

```cpp
namespace platform = unimux::csp::platform;

platform::Clock clock;
platform::Gpio gpio;
platform::Exti exti;
```

两个 H7 固件都可用 `-DUNIMUX_BOARD_LINK_CHECK=ON` 启用应用侧编译及链接检查。
