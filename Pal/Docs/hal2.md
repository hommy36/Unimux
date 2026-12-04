# 在 STM32C593 上使用 HAL2

C593 后端使用 CubeMX2 工程自带的 CMSIS、STM32C5 HAL2 和板级初始化。完成板级初始化后，由装配对象持有驱动，通过 `Pal/Ports` 把端口传给 Device。

`STM32/Hal2/` 和 `STM32/Hal1/` 都按外设配对组织源码，类型同处 `unimux::pal::stm32`，平台别名同处 `Platform/Stm32/platform_hal2.hpp` 与 `platform_hal1.hpp`。例如，两代 FDCAN 实现均位于各自的 `stm32_fdcan.hpp/.cpp`。SPI 和 I²C 的同步传输、DMA 收发和回调分别集中到各自的驱动。应用继续包含 `Platform/platform.hpp`，通过 `platform::Can`、`platform::Spi` 等名称装配设备。`UartRxMode` 由 `Pal/Ports/uart.hpp` 统一定义，两个后端共享同一套取值。共用的 DWT 时钟位于 `STM32/`，USBX CDC 适配位于 `STM32/Hal2/stm32_usb_cdc.*`，与 HAL1 的 ST USB Device 适配在 `STM32/Hal1/` 对应。

## CMake 接入

在 C593 顶层 CMakeLists.txt 的 `include(cmake/components.cmake)` 之后加入以下内容。`UNIMUX_DIR` 指向本库的 Unimux 目录。CubeMX2 生成工程使用普通形式的 `target_link_libraries`，这里沿用相同形式。

```cmake
set(UNIMUX_STM32_BACKEND HAL2)
set(UNIMUX_STM32_USBX_CDC ON) # 使用 USBX Device Standalone CDC ACM 时开启
add_subdirectory("${UNIMUX_DIR}" unimux)
target_link_libraries(${CMAKE_PROJECT_NAME} unimux_pal_stm32 unimux_device)
```

保留生成工程的 GCC preset、CPU_FLAGS 与组件列表。使用支持生成文件中 `$<QUOTE>` 表达式的 CMake 3.30 或更新版本。HAL2 源码随固件目标编译，直接继承 SDK 头文件、芯片宏和预包含文件。H723 工程继续通过已有的 `stm32cubemx` 目标选择 HAL1。

## 板级装配

```cpp
#include "Platform/platform.hpp"
#include "mx_usart1.h"

namespace platform = unimux::pal::platform;

// 在 mx_usart1_uart_init() 成功之后执行。对象的生命周期覆盖所有接收回调。
static platform::Uart remote_uart{*mx_usart1_uart_gethandle(),
                                  platform::UartRxMode::CircularDmaIdle};
const bool receiving = remote_uart.start();
```

| 端口 | C593 实现和板级条件 |
|---|---|
| Clock | 共用 CMSIS DWT 时钟，初始化后至少每个 CYCCNT 回绕周期调用一次 now() |
| GPIO、EXTI | CubeMX2 打开端口时钟和 NVIC。Exti 接收板级 EXTI 句柄数组，使用 REGISTER_CALLBACKS 和 USER_DATA。绑定前交出该线及句柄的所有权 |
| UART | 默认单字节中断。CircularDmaIdle 要求单节点循环 RX DMA、字节宽度、内存递增；DmaIdle 是 Hal1 专用，传入时 start() 返回 false。128 字节 DMA 区位于 DMA 可访问的 SRAM。HT、TC 和 IDLE 按当前位置合并数据，IRQ 延迟必须短于 DMA 写满一圈的时间 |
| SPI | 同步轮询，异步全双工 SPI DMA 通过 SpiAsync::submit()。需要配置两个字节宽度的普通 DMA 通道，TX 在提交时复制，RX 缓冲保持到回调。每次异步事务最多 352 字节 |
| FDCAN | 经典 CAN 数据帧。CubeMX2 配置接收过滤器，应用调用 receive() 轮询硬件 FIFO0、FIFO1。调用周期需满足硬件 FIFO 深度 |
| ADC、PWM | ADC 支持软件触发、单次规则序列。PWM 使用 HAL2 通道枚举，计数器由通道共享 |
| I²C | 打开 HAL I²C 组件后提供同步 I2cBus。开启 USE_HAL_I2C_DMA 可通过 I2cAsync 提交最长 256 字节的 DMA 收发。寄存器组合读支持 1 或 2 字节寄存器地址。板级重初始化函数负责恢复引脚、时钟及配置 |
| Flash | 同时启用 PROGRAM_BY_ADDR、ERASE_BY_ADDR 和相应驱动源文件后可用。构造时传入已初始化句柄和链接脚本保留的数据区，擦除单位 8 KiB，写入单位 16 字节 |
| USB CDC | 开启 UNIMUX_STM32_USBX_CDC，使用 USBX Device Standalone 的 CDC ACM 类 |

## USBX 接线

由同一 USB 服务上下文持有一个长生命周期的 `platform::UsbCdc`。在生成的 CDC ACM activate / deactivate 回调中，将收到的 `UX_SLAVE_CLASS_CDC_ACM` 实例分别传给对象的 `activate()` 和 `deactivate()`。在每轮 USBX 设备处理后调用 `poll()`，推进超时后在途的发送并收集接收数据。应用在此上下文调用 `write/read`，其他任务通过队列通信。

USB 发送暂存区为 256 字节，单次接收缓冲为 64 字节。发送超时后驱动继续持有缓冲，下一次调用会先检查上一笔传输。USBX 的主循环必须持续运行以处理连接状态。

## 构建验证

C593 专用的 Tests/Board/stm32c5_board_link.cpp 引用 CubeMX2 的生成句柄。可将它加入固件目标，并添加链接选项 `-Wl,--undefined=unimux_stm32c5_board_link_check` 来检测符号集成。该探针只用于链接，运行时由应用初始化真实外设。Tests/Pal/hal2_circular_rx.cpp 在主机验证重复通知、回绕以及重新启动时的接收位置。
