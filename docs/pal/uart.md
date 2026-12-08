# uart.hpp

字节流串口，发送按帧非阻塞受理、由 IT/DMA 搬走，任务侧非阻塞读取。接收可选逐字节中断，或 direct/normal DMA + IDLE 后重新挂载。

## 1. 接口

```cpp
class UARTPort
{
public:
    // 生命周期:启动/停止接收,默认返回 Unsupported,支持的后端覆写
    [[nodiscard]] virtual core::Status start() noexcept;
    [[nodiscard]] virtual core::Status stop() noexcept;

    virtual core::Status write(const std::uint8_t *data, std::size_t size) noexcept = 0;
    virtual core::Status write_blocking(const std::uint8_t *data, std::size_t size,
                                        core::Duration timeout) noexcept = 0;
    [[nodiscard]] virtual std::size_t tx_pending() const noexcept = 0;
    [[nodiscard]] virtual core::Result<std::size_t> read(std::uint8_t *data,
                                                        std::size_t capacity) noexcept = 0;
    [[nodiscard]] virtual core::Result<std::size_t> peek(std::uint8_t *data,
                                              std::size_t capacity) const noexcept = 0;
    virtual void consume(std::size_t count) noexcept = 0;
    [[nodiscard]] virtual std::size_t read_available() const noexcept = 0;

    // 默认空实现,不是纯虚:没有异步数据源的后端不实现,钩子不会被触发
    virtual void set_event_hook(core::EventHook hook) noexcept;
};
```

- `write`:非阻塞。数据复制进后端暂存队列后立即返回，`Ok` 表示受理，`Busy` 表示队列满，`OutOfRange` 表示超过单帧上限。
- `write_blocking`:阻塞到全部字节发完，只用在外设初始化、半双工方向切换这类必须确认发完的场合。
- `tx_pending`:已受理但还没发完的字节数，0 表示空闲。
- `read`:最多拷贝 `capacity` 字节并消费,成功时带实际拷贝字节数,不阻塞;暂时没有数据返回 `NotReady`。
- `peek`:只拷贝不消费,返回视图起点序号和数量,用于“看清一帧再决定”。
- `consume_to`:推进到指定绝对序号,只能前进,超出时钳到写位置。
- `read_available`:当前积压字节数。

## 1.1 生命周期

端口只管「开始收」和「停止收」。外设本身的初始化（时钟、引脚）由 CubeMX 生成的代码负责。

```cpp
[[nodiscard]] virtual core::Status start() noexcept;   // 启动接收:使能接收中断
[[nodiscard]] virtual core::Status stop() noexcept;    // 停止接收:关闭接收中断
```

- 默认实现返回 `Unsupported`：没有接收能力的后端不用覆写；支持 `start()` 的后端应一并覆写 `stop()`。
- **发送不需要显式启动**：`write()` / `write_blocking()` 会自己启动发送路径。
- `start()` 使能接收中断，收到的字节进环形缓冲。
- `stop()` 关闭接收中断：不再有新字节进缓冲。**缓冲里已收到的字节仍可读**——`read()` / `peek()` / `read_available()` 照常工作，直到被消费掉。

## 1.2 事件钩子

`UARTPort` 只有一个通知入口：

```cpp
virtual void set_event_hook(core::EventHook hook) noexcept;
```

- **默认空实现**，不是纯虚：没有异步数据源的后端不实现，钩子不会被触发。
- 钩子在「接收缓冲有新字节、发送完成或出错」时触发，**不带数据**。发送完成按帧触发（每帧一次 HAL 回调），不是队列排空；中断模式下每收到 1 字节触发一次。
- **串口没有带数据的 RX 回调**：字节仍留在环形缓冲里，用 `read()` / `peek()` 取。钩子只负责「来读了」。
- 运行期改绑是安全的：后端写侧关中断赋值，中断侧在临界区内取副本、临界区外调用。改绑后旧钩子可能仍在执行最后一次调用。

最短示例（裸机用 `core::EventFlag`）：

```cpp
core::EventFlag uart_flag;
core::EventHook uart_hook = uart_flag.hook();

uart.set_event_hook(uart_hook);     // 启动外设之前绑定

for (;;)
{
    if (uart_flag.take())
    {
        std::uint8_t buffer[64];
        const auto result = uart.read(buffer, sizeof(buffer));
        if (result.is_ok())
        {
            parse(buffer, result.value());
        }
    }
}
```

事件钩子的语义与三种接线范式（回调直连 / 队列 + 唤醒 / 裸机标志位）的完整示例见 [event_hook.md](../core/event_hook.md)。

## 2. STM32 实现

```cpp
class STM32UART final : public UARTPort
{
public:
    static constexpr std::size_t RX_CAPACITY = 256U;
    static constexpr std::size_t TX_SLOTS = 3U;        // 发送队列槽位数
    static constexpr std::size_t TX_SLOT_SIZE = 128U;  // 单帧上限

    explicit STM32UART(UART_HandleTypeDef &handle,
                       UARTMode mode = UARTMode::Interrupt) noexcept;
};
```

- 接收的启停通过端口契约表达:覆写 `pal::UARTPort` 的 `start()` 使能接收中断,`stop()` 关闭接收中断;发送不需要显式启动,`write()` 自己启动。
- 构造函数把实例登记到内部表,`HAL_UART_RxCpltCallback` / `HAL_UART_TxCpltCallback` / `HAL_UART_ErrorCallback` 按句柄分发,分发入口是 `dispatch_*` 静态函数。
- `UARTMode` 定义在 `include/unimux/pal/ports/uart.hpp`,只有 `Interrupt` 和 `DMA` 两个取值,表达"字节由谁搬运",收发都按它选择。两个后端的 `DMA` 都使用 **direct/normal** 模式：启动一次 `ReceiveToIdle_DMA`，在 IDLE/TC 中断里复制本次收到的字节并重新挂载。
- 默认逐字节中断收发。`UARTMode::DMA` 的接收使用 128 字节 DMA 缓冲区；HAL1 在 F4/H7 上使用经典 DMA Normal，在 H5/U5 上使用 GPDMA direct（外设固定、内存递增、字节宽度），HAL2 在 C5 上使用 GPDMA direct。发送用 `HAL_UART_Transmit_DMA`。两种模式都写同一个 256 字节软件环形缓冲区，满时覆盖最旧字节。
- `read` / `peek` / `consume_to` / `read_available` 期间短暂关闭中断,避免正在拷贝的字节被覆盖。
- 发送是 3 槽环形队列,每槽 128 字节。`write` 在临界区内完成"查忙 + 入队 + 启动",所以任务和中断同时发送也不会抢 HAL 的锁;有 `hdmatx` 时用 DMA,否则用中断。每次发送完成中断出队并接着启动下一帧。单帧超过 128 字节返回 `OutOfRange`,由上层拆包。
- `write_blocking` 先等在队帧发完再直接 `HAL_UART_Transmit`,不经过队列;它与 `write()` 不能并发调用:等待在队帧与直接发送之间没有临界区,另一个任务此时 `write()` 会抢同一个 HAL 句柄。`timeout` 为 0 表示不等待。
- 启动发送失败的那一帧会被丢弃,`tx_drop_count()` 累计次数,用于排查偶发少帧;发送完成中断会继续排空队列里剩下的帧,不会因为一次启动失败而停摆。
- 中断里重挂接收失败时接收会停下,`is_running()` 变 `false`、`rx_restart_fail_count()` 累加;任务侧用这两个接口区分"接收已停"和"暂时没数据"。
- 收发互不阻塞:HAL 的 `gState` 管发送、`RxState` 管接收,发送队列运行时接收照常进行。

实例上限为 8 个。HAL 的接收完成、接收事件和错误回调由本模块分发。

HAL2 后端使用同一套接收启停 / 3 槽发送队列 / 诊断计数；`DMA` 接收同样要求 direct 模式，`Interrupt` 仍为逐字节中断。两代后端的差异只在 HAL 调用和 DMA 字段校验，端口语义一致。

## 3. CubeMX 前提

1. USART/UART 模式为 Asynchronous,波特率、校验位、停止位按设备要求配置。
2. NVIC 使能对应的 `USARTx_IRQn`。
3. 若使用 RS485 收发器,方向引脚单独配成推挽输出,不在本模块内处理。
4. DMA + IDLE 模式要求 HAL 提供 ReceiveToIdle、开启 RX DMA 中断、DMA 配置为 **direct/normal**（不要用 linked-list circular）、外设和内存均按字节对齐、内存地址递增。C5 CubeMX2 的 UART RX DMA 要选 Direct；H5/U5 GPDMA 的 `SrcInc` 为固定、`DestInc` 为递增、数据宽度为 byte。H7 的 `.dma_buffer` 须位于 DMA 可访问的 RAM,见 [dma_buffer.md](dma_buffer.md)。direct DMA 重新挂载期间存在接收间隙，连续字节流应在目标波特率下验证。

## 4. 典型用法

```cpp
platform::UART uart1{huart1};
if (!uart1.start().is_ok())
{
    // 后端不支持启动接收,或启动失败
}

// 任务里轮询
std::uint8_t buffer[64];
const auto result = uart1.read(buffer, sizeof(buffer));
if (!result.is_ok())
{
    // NotReady 表示暂时没有数据
}
else
{
    parse(buffer, result.value());
}

// 发送:入队即返回
if (!uart1.write(frame, frame_size).is_ok())
{
    // Busy 表示队列满,可由上层下个周期重试或直接丢弃
}
```

## 4.1 不丢字节地解析变长帧

`read` 取走数据后,半帧只能由调用方另存。用 `peek` + `consume` 可以直接在接收缓冲里等整帧:

```cpp
std::uint8_t view[256];
const std::size_t count = uart1.peek(view, sizeof(view)).value_or(0U);

if (count >= 2U && view[0] == 0x80U)
{
    const std::size_t frame_size = static_cast<std::size_t>(view[1]) + 2U;
    if (count >= frame_size)
    {
        parse(view, frame_size);
        uart1.consume(frame_size);
    }
}
```

- 数据不足一帧时不消费,下一轮 `peek` 会连同之前的半帧一起给出。
- `peek` 返回满缓冲仍凑不齐一帧,说明帧太长或流已错位,应主动 `consume(1U)` 重新同步。
- 帧长必须小于等于 256 字节。
- `peek` 之后到达的新字节不在视图里,`consume` 只按自己看过的长度推进,不会误吃掉新数据。

## 5. RS485 方向控制

方向切换必须确认最后一字节已在线上，因此用 `write_blocking`，不能用会立刻返回的 `write`:

```cpp
de.write(pins::rs485_de, true);
const bool is_ok = uart1.write_blocking(frame, size, core::ms{10}).is_ok();
de.write(pins::rs485_de, false);
```

如果收发器需要额外的建立时间,在拉高 `DE` 后加几微秒延时。

## 6. 失败语义

| 情况 | 结果 |
|---|---|
| 数据为空、`size == 0` | `InvalidArgument` |
| 单帧超过 `TX_SLOT_SIZE` | `OutOfRange` |
| 发送队列已满 | `Busy`,未入队 |
| HAL 启动 DMA/中断失败 | `PlatformError`,该帧丢弃 |
| `write_blocking` 超时 | `Timeout`,已发送的字节不回收 |
| 中断上下文调用 `write_blocking` | `InvalidContext` |
| 中断上下文调用 `write` | 允许,只入队 |
| 接收缓冲空 | `read()` 返回 `NotReady` |
| 接收缓冲满 | 覆盖最旧字节,不阻塞 |
| 调用 `start()` / `stop()`,后端没有覆写 | `Unsupported` |

## 7. 验证清单

- 上电后 `start()` 返回 `Ok`,发送一段数据后回环能读到相同字节。
- 连续发送 300 字节(超过缓冲)不崩溃,读到的是最新 256 字节。
- 拔掉 TX 制造错误后,下一次接收仍能进入中断。
- 连续入队 4 帧,第 4 次 `write` 返回 `Busy`,发送完成后能继续入队。
- 在 1 kHz 任务里连续 `write`,发送帧顺序与入队顺序一致,不丢帧。
