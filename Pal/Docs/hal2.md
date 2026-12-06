# 在 STM32C593 上使用 HAL2

C593 后端使用 CubeMX2 工程自带的 CMSIS、STM32C5 HAL2 和板级初始化。完成板级初始化后，由装配对象持有驱动，通过 `Pal/Ports` 把端口传给 Device。

`Platform/STM32/Hal2/` 和 `Platform/STM32/Hal1/` 都按外设配对组织源码，类型同处 `unimux::pal::stm32`，平台别名同处 `include/unimux/pal/platform/stm32/platform_hal2.hpp` 与 `include/unimux/pal/platform/stm32/platform_hal1.hpp`。例如，两代 FDCAN 实现均位于各自的 `stm32_fdcan.hpp/.cpp`。SPI 和 I²C 的同步传输、DMA 收发和回调分别集中到各自的驱动。应用继续包含 `include/unimux/pal/platform/platform.hpp`，通过 `platform::CAN`、`platform::SPI` 等名称装配设备。`UARTMode` 由 `include/unimux/pal/ports/uart.hpp` 统一定义，两个后端共享同一套取值。共用的 DWT 时钟位于 `Platform/STM32/`，USBX CDC 适配位于 `Platform/STM32/Hal2/stm32_usb_cdc.*`，与 HAL1 的 ST USB Device 适配在 `Platform/STM32/Hal1/` 对应。

## CMake 接入

在 C593 顶层 CMakeLists.txt 的 `include(cmake/components.cmake)` 之后加入以下内容。`UNIMUX_DIR` 指向本库的 Unimux 目录。CubeMX2 生成工程使用普通形式的 `target_link_libraries`，这里沿用相同形式。

```cmake
set(UNIMUX_STM32_BACKEND HAL2)
set(UNIMUX_STM32_USB_CDC ON) # 使用 USBX Device Standalone CDC ACM 时开启
add_subdirectory("${UNIMUX_DIR}" unimux)
target_link_libraries(${CMAKE_PROJECT_NAME} unimux_pal_stm32 unimux_device)
```

保留生成工程的 GCC preset、CPU_FLAGS 与组件列表。使用支持生成文件中 `$<QUOTE>` 表达式的 CMake 3.30 或更新版本。HAL2 源码随固件目标编译，直接继承 SDK 头文件、芯片宏和预包含文件；工程若另外提供 `stm32cubemx` 目标，后端改为静态库 `unimux_pal_stm32_hal2`，源码只编译一次。H723 工程继续通过已有的 `stm32cubemx` 目标选择 HAL1。

## 板级装配

```cpp
#include "unimux/pal/platform/platform.hpp"
#include "mx_usart1.h"

namespace platform = unimux::pal::platform;

// 在 mx_usart1_uart_init() 成功之后执行。对象的生命周期覆盖所有接收回调。
static platform::UART remote_uart{*mx_usart1_uart_gethandle(),
                                  platform::UARTMode::DMA};
// 端口契约:使能接收。start_rx() 是后端方法,start() 才是端口接口
const unimux::core::Status rx_status = remote_uart.start();
```

| 端口 | C593 实现和板级条件 |
|---|---|
| Clock | 共用 CMSIS DWT 时钟，初始化后至少每个 CYCCNT 回绕周期调用一次 now() |
| GPIO、EXTI | CubeMX2 打开端口时钟和 NVIC。EXTI 接收板级 EXTI 句柄数组，使用 REGISTER_CALLBACKS 和 USER_DATA。绑定前交出该线及句柄的所有权 |
| UART | 默认单字节中断。`DMA` 要求 **direct** RX DMA、字节宽度、内存递增；CubeMX2 里不要选 linked-list circular。128 字节 DMA 区位于 DMA 可访问的 SRAM。TC/IDLE 回调复制本次收到的字节并重新挂载，HT 回调忽略。发送为 3 槽 × 128 字节队列，DMA 通道可用时走 DMA，否则走中断；`tx_drop_count()`、`is_running()`、`rx_restart_fail_count()` 用于诊断 |
| SPI | 同步段式轮询；异步全双工 SPI DMA 通过 `SPIPort::submit()`。需要配置两个字节宽度的普通 DMA 通道，TX 在提交时复制，RX 缓冲保持到回调。每次异步事务最多 352 字节，同步事务按段处理，片选由 RAII 守卫恢复 |
| FDCAN | 经典 CAN 与 CAN FD 数据帧。`start()` 使能 RX FIFO0/1 和错误中断，帧进入软件队列，`receive()` 不依赖调用周期；中断不可用时 `receive()` 会主动轮询硬件 FIFO。`dropped()` 统计队列满丢弃，`error_events()` 统计错误回调。FD 发送要求 CubeMX2 把控制器配置为 FD 模式 |
| ADC、PWM | ADC 支持软件触发、单次规则序列，接口为 `read(span, Duration)`。PWM 使用 HAL2 通道枚举，计数器由通道共享；`PWMStream::write_stream()` 需要 CubeMX2 打开 `USE_HAL_TIM_DMA`，否则返回 `Unsupported` |
| I²C | 打开 HAL I²C 组件后提供同步 `I2CPort`。开启 `USE_HAL_I2C_DMA` 可通过 `submit()` 提交最长 256 字节的 DMA 收发。寄存器组合读支持 1 或 2 字节寄存器地址。板级重初始化函数负责恢复引脚、时钟及配置；未提供时 `recover()` 返回 `Unsupported` |
| Flash | 同时启用 PROGRAM_BY_ADDR、ERASE_BY_ADDR 和相应驱动源文件后可用。构造时传入已初始化句柄和链接脚本保留的数据区，擦除单位 8 KiB，写入单位 16 字节。返回 `core::Status`，写入前检查目标已擦除 |
| USB CDC | 开启 UNIMUX_STM32_USB_CDC，使用 USBX Device Standalone 的 CDC ACM 类。发送为 3 槽 × 256 字节队列，整包结尾自动补零长包，按 DTR 判断主机是否打开串口 |

## USBX 接线

由同一 USB 服务上下文持有一个长生命周期的 `platform::USBCDC`。在生成的 CDC ACM activate / deactivate 回调中，将收到的 `UX_SLAVE_CLASS_CDC_ACM` 实例分别传给对象的 `activate()` 和 `deactivate()`。在每轮 USBX 设备处理后调用 `poll()`，推进在途发送、补零长包并收集接收数据。应用在此上下文调用 `write/read`，其他任务通过队列通信。

发送队列为 3 槽 × 256 字节。驱动从 `UX_SLAVE_CLASS_CDC_ACM` 读取 DTR，主机撤销 DTR 时清空发送队列；`size % 64 == 0` 的帧会额外发送一个零长包。USBX 的主循环必须持续运行以处理连接状态。

## 构建验证

C593 专用的 Tests/Board/stm32c5_board_link.cpp 引用 CubeMX2 的生成句柄。可将它加入固件目标，并添加链接选项 `-Wl,--undefined=unimux_stm32c5_board_link_check` 来检测符号集成。该探针只用于链接，运行时由应用初始化真实外设。
