# uart.hpp

字节流串口，阻塞发送，任务侧非阻塞读取。接收可选逐字节中断或 DMA + IDLE。

## 1. 接口

```cpp
class UartPort
{
public:
    virtual bool write(const std::uint8_t *data, std::size_t size,
                       std::uint32_t timeout_ms) noexcept = 0;
    virtual std::size_t read(std::uint8_t *data, std::size_t capacity) noexcept = 0;
    [[nodiscard]] virtual core::RingView peek(std::uint8_t *data,
                                              std::size_t capacity) const noexcept = 0;
    virtual void consume_to(std::uint32_t position) noexcept = 0;
    [[nodiscard]] virtual std::size_t available() const noexcept = 0;
};
```

- `write`:阻塞直到全部字节送入发送寄存器,失败或超时返回 `false`。
- `read`:最多拷贝 `capacity` 字节并消费,返回实际数量,不阻塞。
- `peek`:只拷贝不消费,返回视图起点序号和数量,用于“看清一帧再决定”。
- `consume_to`:推进到指定绝对序号,只能前进,超出时钳到写位置。
- `available`:当前积压字节数。

## 2. STM32 实现

```cpp
class Stm32Uart final : public UartPort
{
public:
    static constexpr std::size_t RX_CAPACITY = 256U;

    explicit Stm32Uart(UART_HandleTypeDef &handle,
                       UartRxMode rx_mode = UartRxMode::Interrupt) noexcept;

    bool start() noexcept;   // 使能接收中断
    void stop() noexcept;    // 关闭接收
};
```

- 构造函数把实例登记到内部表,`HAL_UART_RxCpltCallback` / `HAL_UART_ErrorCallback` 按句柄分发。
- `UartRxMode` 定义在 `Pal/Ports/uart.hpp`,三个取值对两个后端都可见。本后端实现 `Interrupt` 和 `DmaIdle`,传入 `CircularDmaIdle` 时 `start()` 返回 `false`。
- 默认逐字节中断接收。`UartRxMode::DmaIdle` 使用 128 字节的 Normal DMA 缓冲区，在 IDLE 或传输完成时复制收到的字节并重新启动 DMA。两种模式都写同一个 256 字节软件环形缓冲区，满时覆盖最旧字节。
- `read` / `peek` / `consume_to` 期间短暂关闭中断,避免正在拷贝的字节被覆盖。
- `write` 拒绝中断上下文调用,并按 `uint16_t` 分块,单次可发送任意长度。

实例上限为 8 个。HAL 的接收完成、接收事件和错误回调由本模块分发。

## 3. CubeMX 前提

1. USART/UART 模式为 Asynchronous,波特率、校验位、停止位按设备要求配置。
2. NVIC 使能对应的 `USARTx_IRQn`。
3. 若使用 RS485 收发器,方向引脚单独配成推挽输出,不在本模块内处理。
4. DMA + IDLE 模式要求 HAL 提供 ReceiveToIdle、开启 RX DMA 中断、DMA 配置为 Normal、外设和内存均按字节对齐、内存地址递增。H7 的 `.dma_buffer` 须位于 DMA 可访问的 RAM。Normal DMA 重启期间存在接收间隙，连续字节流应在目标波特率下验证。

## 4. 典型用法

```cpp
platform::Uart uart1{huart1};
uart1.start();

// 任务里轮询
std::uint8_t buffer[64];
const std::size_t count = uart1.read(buffer, sizeof(buffer));
if (count > 0U)
{
    parse(buffer, count);
}

// 发送
uart1.write(frame, frame_size, 10U);
```

## 4.1 不丢字节地解析变长帧

`read` 取走数据后,半帧只能由调用方另存。用 `peek` + `consume_to` 可以直接在接收缓冲里等整帧:

```cpp
std::uint8_t view[256];
const core::RingView window = uart1.peek(view, sizeof(view));

if (window.size >= 2U && view[0] == 0x80U)
{
    const std::size_t frame_size = static_cast<std::size_t>(view[1]) + 2U;
    if (window.size >= frame_size)
    {
        parse(view, frame_size);
        uart1.consume_to(window.begin + static_cast<std::uint32_t>(frame_size));
    }
}
```

- 数据不足一帧时不消费,下一轮 `peek` 会连同之前的半帧一起给出。
- `peek` 返回满缓冲仍凑不齐一帧,说明帧太长或流已错位,应主动 `consume_to(window.begin + 1U)` 重新同步。
- 帧长必须小于等于 256 字节。
- `peek` 之后到达的新字节不在视图里,消费时只推进到自己看过的位置。

## 5. RS485 方向控制

`write` 返回时最后一个字节已经进入移位寄存器,可以立刻切回接收:

```cpp
de.write(pins::rs485_de, true);
const bool is_ok = uart1.write(frame, size, 10U);
de.write(pins::rs485_de, false);
```

如果收发器需要额外的建立时间,在拉高 `DE` 后加几微秒延时。

## 6. 失败语义

| 情况 | 结果 |
|---|---|
| 数据为空、`size == 0` | `false` |
| 中断上下文调用 `write` | `false` |
| 发送状态不是 READY | `false` |
| HAL 返回错误或超时 | `false`,已发送的字节不回收 |
| 接收缓冲满 | 覆盖最旧字节,不阻塞 |

## 7. 验证清单

- 上电后 `start()` 返回 `true`,发送一段数据后回环能读到相同字节。
- 连续发送 300 字节(超过缓冲)不崩溃,读到的是最新 256 字节。
- 拔掉 TX 制造错误后,下一次接收仍能进入中断。
- 中断里调用 `write` 返回 `false` 且不卡死。
