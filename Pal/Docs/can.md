# can.hpp

CAN / CAN FD 的收发契约。只负责搬帧，不解析协议。

```cpp
struct CanId
{
    static constexpr std::uint32_t standard_max = 0x7FF;
    static constexpr std::uint32_t extended_max = 0x1FFFFFFF;

    std::uint32_t value{0};
    bool is_extended{false};

    constexpr bool is_valid() const;
};

struct CanFrame
{
    CanId id{};
    std::uint8_t data[8]{};
    std::uint8_t size{0};
};

struct CanFdFrame
{
    static constexpr std::size_t MAX_DATA = 64;

    CanId id{};
    std::uint8_t data[MAX_DATA]{};
    std::uint8_t size{0};
    bool brs{false};
};

class CanPort
{
public:
    [[nodiscard]] virtual core::Status send(const CanFrame &frame, core::Duration timeout) noexcept = 0;
    [[nodiscard]] virtual core::Result<CanFrame> receive() noexcept = 0;
    [[nodiscard]] virtual bool is_bus_ok() const noexcept = 0;

    // 默认返回 Unsupported,有 FD 能力的后端覆盖
    [[nodiscard]] virtual core::Status send(const CanFdFrame &frame, core::Duration timeout) noexcept;
    [[nodiscard]] virtual core::Result<CanFdFrame> receive_fd() noexcept;

    // 诊断计数,默认返回 0,后端可覆盖
    [[nodiscard]] virtual std::uint32_t dropped() const noexcept;
    [[nodiscard]] virtual std::uint32_t error_events() const noexcept;
};
```

## CanId

只表达"这一帧属于哪个 ID"，不含发送、过滤、仲裁、邮箱。

- `value` 是标识符数值：标准帧 11 位，扩展帧 29 位。
- `is_extended` 区分两者，和数值放在一起，避免 `send(id, true, data)` 这种靠位置区分的写法。
- `is_valid()` 按帧格式检查上限，在配置阶段校验一次，运行路径不再判断。
- `operator==` 逐字段比较，标准帧和扩展帧即使数值相同也不相等。
- 8 字节，可平凡复制。

`CanId` 与 `CanFrame` 放在同一层：两者都是总线载荷的表示，拆开会让"ID 属于 Core、帧属于 pal"这类边界反复讨论。协议解码接收 `CanId` 和 `core::ByteView` 即可。

## 为什么 ID 用 CanId

`CanId` 已经区分标准帧和扩展帧，`CanFrame` 直接复用，避免再出现 `id + bool extended` 的第二个版本。

## send

```cpp
core::Status send(const CanFrame &frame, core::Duration timeout) noexcept;
```

- `core::Ok` 表示控制器已接受发送请求。总线应答由协议层确认。
- `timeout` 控制发送邮箱的等待时间。零时长只尝试一次，STM32 后端用 HAL 毫秒 tick 计时。

等应答、重发、周期调度不属于这个接口。

## receive

```cpp
[[nodiscard]] core::Result<CanFrame> receive() noexcept;
```

- STM32 后端从软件环形缓冲取一帧，MCP25625 通过同步 SPI 查询接收寄存器。
- 成功时 `value()` 带出帧；缓冲空返回 `NotReady`，此时拿不到帧。
- 中断里只做拷贝，解析在任务里做。

STM32 软件缓冲满时覆盖最旧的一帧，并增加丢帧计数。

## is_bus_ok

```cpp
bool is_bus_ok() const noexcept;
```

读取 FDCAN 协议状态，进入 bus-off 或 error passive 时返回 `false`。不做自动恢复，重启时机由上层决定。

## 诊断计数

```cpp
std::uint32_t dropped() const noexcept;
std::uint32_t error_events() const noexcept;
```

- `dropped()` 是接收环形缓冲满时丢弃的帧数；`error_events()` 是错误状态中断的累计次数（bxCAN 含 bus-off 与 error passive，FDCAN 当前只使能 bus-off）。
- 两个方法在 `CanPort` 里都有默认实现，返回 0。没有统计能力的后端不用覆盖，调用方把 0 理解为“没有观察到问题”。

## CAN FD

经典帧和 FD 帧走两条独立路径，不做隐式转换。

- `CanFdFrame` 数据上限 64 字节，`brs` 表示数据段是否变速。
- `send(const CanFdFrame&)` / `receive_fd()` 在 `CanPort` 里有默认实现，返回 `Unsupported`。没有 FD 能力的后端不用写这两个函数。
- 有 FD 能力的后端覆盖它们。`Stm32Fdcan` 在发送前检查 `FrameFormat`，CubeMX 配成经典模式时返回 `Unsupported`，不会把 FD 帧降级成经典帧。
- 两条路径互不混用：调用方用哪种类型，就代表当时的总线环境是哪种。经典路径不会收到 FD 帧，FD 路径也不会收到经典帧。

当前 CubeMX 的 FDCAN 配置为经典模式，因此运行中 FD 路径不会激活。启用方式：把 `FrameFormat` 改成 `FDCAN_FRAME_FD_BRS` 并重新生成代码，驱动不用改。

## STM32 实现

两套后端，平台层按芯片自动选择，应用代码只写 `platform::Can`：

| 后端 | 外设 | 系列 |
|---|---|---|
| `Stm32Fdcan` | FDCAN | H7、G4 |
| `Stm32BxCan` | bxCAN | F1、F4、L4 |

```cpp
platform::Can can{hfdcan1};   // F4 上换成 hcan1
can.start();

CanFrame frame{{0x201, false}, {0}, 8};
const auto status = can.send(frame, std::chrono::milliseconds{1});

for (;;)
{
    const auto result = can.receive();
    if (!result.is_ok())
    {
        break;    // NotReady 表示暂时没有数据
    }
    // 按 ID 分发
    dispatch(result.value());
}
```

共同点：

- `start()` 启动外设并打开接收 FIFO0、bus-off 通知，重复调用返回 `true`。
- 接收环形缓冲 32 帧，中断写、任务读。
- bxCAN 注册表有 2 个槽位。FDCAN 注册表在定义 `FDCAN3` 时有 3 个槽位，其余情况有 2 个。每个 HAL 句柄只绑定一个适配器。
- R0/R1 扩充不支持。FD 帧由 `Stm32Fdcan` 覆盖实现；bxCAN 硬件没有 FD 能力，继承基类默认行为，返回 `Unsupported`。

差异：

| 项 | FDCAN | bxCAN |
|---|---|---|
| 发送模型 | FIFO 或优先级队列，由 CubeMX 配置 | 3 个发送邮箱 |
| 发送顺序 | 取决于 FIFO/队列模式及总线仲裁 | 取决于 TXFP 配置及总线仲裁 |
| 接收深度 | 由 CubeMX 配置 | FIFO 固定 3 级，靠软件缓冲补齐 |

## 前提

CubeMX 需要完成：

- CAN 时钟、位时序、模式（Normal）。
- 接收过滤器（pal 不配置过滤，收到的帧由软件分发）。
- NVIC 使能对应的中断：
  - FDCAN：`FDCANx_IT0_IRQn`
  - bxCAN：`CANx_RX0_IRQn`、`CANx_SCE_IRQn`
- 若需要发送完成中断，另行配置，当前接口不依赖。
- HAL2 还要求打开 FDCAN 的 RX FIFO0/1 与错误中断；驱动的 `start()` 会注册/使能这些中断。中断不可用时 `receive()` 会退回轮询硬件 FIFO。

## 失败语义

| 情况 | 结果 |
|---|---|
| 还没 `start()` 就发送 | `NotInitialized` |
| 在中断、全局屏蔽中断期间请求等待 | `InvalidContext` |
| ID 非法、`size > 8` 或负超时 | `InvalidArgument` |
| FD 帧发往无 FD 能力的后端，或 CubeMX 未配置 FD 模式 | `Unsupported` |
| 发送邮箱满，零时长尝试 | `Busy` |
| 发送邮箱一直满，等待到期 | `Timeout` |
| HAL 提交失败 | `PlatformError` |
| 接收缓冲空 | `receive()` 返回 `NotReady` |
| 还没 `start()` 就取帧 | Hal2 返回 `NotInitialized`；Hal1 的 `receive()` 不检查启动状态，缓冲空即 `NotReady` |
| 接收缓冲满 | 丢弃新帧，`dropped()` 增加 |
| bus-off | `is_bus_ok` 返回 `false` |

## 验证清单

- 标准帧、扩展帧各发一帧，用上位机确认 ID 和数据。
- 两个节点互发，确认 `receive` 能取到且顺序正确。
- 在邮箱持续被占用时检查 `Busy` 与 `Timeout`。通过 `is_bus_ok()` 单独检查错误被动和 bus-off 状态。
- 连续 1 kHz 发送，确认不丢帧、不阻塞控制周期。
- 接收缓冲灌满，确认丢帧计数增加、中断不卡死。
