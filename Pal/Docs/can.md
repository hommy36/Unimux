# can.hpp

CAN / CAN FD 的收发契约。只负责搬帧，不解析协议。

```cpp
struct CANId
{
    static constexpr std::uint32_t standard_max = 0x7FF;
    static constexpr std::uint32_t extended_max = 0x1FFFFFFF;

    std::uint32_t value{0};
    bool is_extended{false};

    constexpr bool is_valid() const;
};

struct CANFrame
{
    CANId id{};
    std::uint8_t data[8]{};
    std::uint8_t size{0};
};

struct CANFDFrame
{
    static constexpr std::size_t MAX_DATA = 64;

    CANId id{};
    std::uint8_t data[MAX_DATA]{};
    std::uint8_t size{0};
    bool brs{false};
};

class CANPort
{
public:
    // 生命周期:启动/停止接收,默认返回 Unsupported,支持的后端覆写
    [[nodiscard]] virtual core::Status start() noexcept;
    [[nodiscard]] virtual core::Status stop() noexcept;

    using RXCallback = core::Callback<void(bool in_isr, const CANFrame &) noexcept>;
    using FDRXCallback = core::Callback<void(bool in_isr, const CANFDFrame &) noexcept>;

    // 默认空实现,不是纯虚:没有异步数据源的后端不实现,回调不会被触发
    virtual void set_rx_callback(RXCallback callback) noexcept;
    virtual void set_fd_rx_callback(FDRXCallback callback) noexcept;
    virtual void set_event_hook(core::EventHook hook) noexcept;

    [[nodiscard]] virtual core::Status send(const CANFrame &frame, core::Duration timeout) noexcept = 0;
    [[nodiscard]] virtual core::Result<CANFrame> receive() noexcept = 0;
    [[nodiscard]] virtual bool is_bus_ok() const noexcept = 0;

    // 默认返回 Unsupported,有 FD 能力的后端覆盖
    [[nodiscard]] virtual core::Status send(const CANFDFrame &frame, core::Duration timeout) noexcept;
    [[nodiscard]] virtual core::Result<CANFDFrame> receive_fd() noexcept;

    // 诊断计数,默认返回 0,后端可覆盖
    [[nodiscard]] virtual std::uint32_t dropped() const noexcept;
    [[nodiscard]] virtual std::uint32_t error_events() const noexcept;
};
```

## 生命周期

端口只管「开始收」和「停止收」。外设本身的初始化（时钟、引脚、过滤器）由 CubeMX 生成的代码负责。

```cpp
[[nodiscard]] virtual core::Status start() noexcept;   // 启动接收:使能 FIFO 中断
[[nodiscard]] virtual core::Status stop() noexcept;    // 停止接收:关闭 FIFO 中断
```

- 默认实现返回 `Unsupported`：没有接收能力的后端不用覆写；支持 `start()` 的后端应一并覆写 `stop()`。
- `start()` 使能 FIFO 中断，之后收到的帧进队列并触发回调。
- `stop()` 关闭 FIFO 中断：不再有新帧进队列，也不再触发回调。
- `stop()` 之后端口回到未启动状态，收发都不可用：不再收帧、不再触发回调，发送也不再受理（与「还没 `start()` 就发送」同义，见「失败语义」）。要继续收帧必须重新 `start()`。

## CANId

只表达"这一帧属于哪个 ID"，不含发送、过滤、仲裁、邮箱。

- `value` 是标识符数值：标准帧 11 位，扩展帧 29 位。
- `is_extended` 区分两者，和数值放在一起，避免 `send(id, true, data)` 这种靠位置区分的写法。
- `is_valid()` 按帧格式检查上限，在配置阶段校验一次，运行路径不再判断。
- `operator==` 逐字段比较，标准帧和扩展帧即使数值相同也不相等。
- 8 字节，可平凡复制。

`CANId` 与 `CANFrame` 放在同一层：两者都是总线载荷的表示，拆开会让"ID 属于 Core、帧属于 pal"这类边界反复讨论。协议解码接收 `CANId` 和 `core::ByteView` 即可。

## 为什么 ID 用 CANId

`CANId` 已经区分标准帧和扩展帧，`CANFrame` 直接复用，避免再出现 `id + bool extended` 的第二个版本。

## send

```cpp
core::Status send(const CANFrame &frame, core::Duration timeout) noexcept;
```

- `core::Ok` 表示控制器已接受发送请求。总线应答由协议层确认。
- `timeout` 控制发送邮箱的等待时间。零时长只尝试一次，STM32 后端用 HAL 毫秒 tick 计时。

等应答、重发、周期调度不属于这个接口。

## receive

```cpp
[[nodiscard]] core::Result<CANFrame> receive() noexcept;
```

- STM32 后端从软件环形缓冲取一帧，MCP25625 通过同步 SPI 查询接收寄存器。
- 成功时 `value()` 带出帧；缓冲空返回 `NotReady`，此时拿不到帧。
- 中断里只做拷贝，解析在任务里做。

STM32 软件缓冲满时覆盖最旧的一帧，并增加丢帧计数。

## 接收回调与事件钩子

`CANPort` 提供三个绑定接口，都是**默认空实现**，不是纯虚：没有异步数据源的后端不实现，回调不会被触发。

```cpp
using RXCallback = core::Callback<void(bool in_isr, const CANFrame &) noexcept>;
using FDRXCallback = core::Callback<void(bool in_isr, const CANFDFrame &) noexcept>;

virtual void set_rx_callback(RXCallback callback) noexcept;
virtual void set_fd_rx_callback(FDRXCallback callback) noexcept;
virtual void set_event_hook(core::EventHook hook) noexcept;
```

| 接口 | 载荷 | 用途 |
|---|---|---|
| `set_rx_callback` | 经典帧，按引用传入 | 收到经典帧时通知 |
| `set_fd_rx_callback` | FD 帧，按引用传入 | 收到 FD 帧时通知；没有 FD 能力的后端不实现 |
| `set_event_hook` | 不带数据 | 错误、bus-off、error-passive 等错误事件；发送完成尚未接入 |

### 两条独立消费路径

接收帧有两条消费路径：**RX 回调**和 **`receive()` 队列**。使用者选其一，不要两边都取。

- 用 RX 回调：回调收到的是帧的引用，数据不丢；但帧同时已经在后端队列里，所以不要再用 `receive()` 取同一帧，否则会被处理两次。
- 用 `receive()` 队列：后端把帧放进软件环形缓冲，应用自己 `receive()` 取，此时不要注册 RX 回调。
- 回调只在中断收帧路径 fire；轮询 `receive()` 不会触发回调。

后端**先入队再 fire 回调**，所以回调里调 `receive()` 能取到本帧。队列满时帧照旧丢弃并计入 `dropped()`，但回调仍然 fire——帧按引用传入，不丢数据。

### in_isr 与 noexcept

- `in_isr` 由后端现场判定，不硬编码；应用不需要自己判断「我在不在中断里」。
- 回调签名带 `noexcept`：异常穿过中断边界在裸机是 HardFault，没有兜底。目标必须自身声明 `noexcept`，由 `core::Callback` 构造函数的 `static_assert` 保证，详见 [callback.md](../../Core/Docs/callback.md)。

### 绑定时机

只允许在启动外设之前绑定。运行期改绑需要平台无关的临界区原语（下一轮引入的 `core::Lockable`）；当前后端没有保护，运行期改绑是数据竞争。

### 最短示例

```cpp
static void on_frame(void *context, bool in_isr, const pal::CANFrame &frame) noexcept
{
    auto *robot = static_cast<Robot *>(context);
    robot->on_motor_frame(frame);    // 解析必须极短且 ISR 安全
}

can.set_rx_callback({&on_frame, &robot});
```

回调直连、队列 + 唤醒、裸机标志位三种接线范式的完整代码示例见 [event_hook.md](../../Core/Docs/event_hook.md)。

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
- 两个方法在 `CANPort` 里都有默认实现，返回 0。没有统计能力的后端不用覆盖，调用方把 0 理解为“没有观察到问题”。

## CAN FD

经典帧和 FD 帧走两条独立路径，不做隐式转换。

- `CANFDFrame` 数据上限 64 字节，`brs` 表示数据段是否变速。
- `send(const CANFDFrame&)` / `receive_fd()` 在 `CANPort` 里有默认实现，返回 `Unsupported`。没有 FD 能力的后端不用写这两个函数。
- 有 FD 能力的后端覆盖它们。`STM32FDCAN` 在发送前检查 `FrameFormat`，CubeMX 配成经典模式时返回 `Unsupported`，不会把 FD 帧降级成经典帧。
- 两条路径互不混用：调用方用哪种类型，就代表当时的总线环境是哪种。经典路径不会收到 FD 帧，FD 路径也不会收到经典帧。

当前 CubeMX 的 FDCAN 配置为经典模式，因此运行中 FD 路径不会激活。启用方式：把 `FrameFormat` 改成 `FDCAN_FRAME_FD_BRS` 并重新生成代码，驱动不用改。

## STM32 实现

两套后端，平台层按芯片自动选择，应用代码只写 `platform::CAN`：

| 后端 | 外设 | 系列 |
|---|---|---|
| `STM32FDCAN` | FDCAN | H7、G4 |
| `STM32BxCAN` | bxCAN | F1、F4、L4 |

```cpp
platform::CAN can{hfdcan1};   // F4 上换成 hcan1
if (!can.start().is_ok())
{
    // 后端不支持启动接收,或启动失败
}

CANFrame frame{{0x201, false}, {0}, 8};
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

- `start()` 使能接收 FIFO 中断并打开 bus-off 通知（外设初始化由 CubeMX 负责）；`stop()` 关闭接收 FIFO 中断。
- 接收环形缓冲 32 帧，中断写、任务读。
- bxCAN 注册表有 2 个槽位。FDCAN 注册表在定义 `FDCAN3` 时有 3 个槽位，其余情况有 2 个。每个 HAL 句柄只绑定一个适配器。
- R0/R1 扩充不支持。FD 帧由 `STM32FDCAN` 覆盖实现；bxCAN 硬件没有 FD 能力，继承基类默认行为，返回 `Unsupported`。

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
- HAL2 还要求打开 FDCAN 的 RX FIFO0/1 与错误中断；端口的 `start()` 会注册/使能这些中断。中断不可用时 `receive()` 会退回轮询硬件 FIFO。

## 失败语义

| 情况 | 结果 |
|---|---|
| 还没 `start()` 就发送 | `NotInitialized` |
| `stop()` 之后发送 | `NotInitialized`（端口已回到未启动状态） |
| 调用 `start()` / `stop()`,后端没有覆写 | `Unsupported` |
| 在中断、全局屏蔽中断期间请求等待 | `InvalidContext` |
| ID 非法、`size > 8` 或负超时 | `InvalidArgument` |
| FD 帧发往无 FD 能力的后端，或 CubeMX 未配置 FD 模式 | `Unsupported` |
| 发送邮箱满，零时长尝试 | `Busy` |
| 发送邮箱一直满，等待到期 | `Timeout` |
| HAL 提交失败 | `PlatformError` |
| 接收缓冲空 | `receive()` 返回 `NotReady` |
| 还没 `start()` 就取帧 | Hal2 返回 `NotInitialized`；Hal1 的 `receive()` 不检查启动状态，缓冲空即 `NotReady` |
| 接收缓冲满 | 队列里的帧丢弃，`dropped()` 增加；绑定了 RX 回调时回调仍然 fire |
| bus-off | `is_bus_ok` 返回 `false` |

## 验证清单

- 标准帧、扩展帧各发一帧，用上位机确认 ID 和数据。
- 两个节点互发，确认 `receive` 能取到且顺序正确。
- 在邮箱持续被占用时检查 `Busy` 与 `Timeout`。通过 `is_bus_ok()` 单独检查错误被动和 bus-off 状态。
- 连续 1 kHz 发送，确认不丢帧、不阻塞控制周期。
- 接收缓冲灌满，确认丢帧计数增加、中断不卡死。
- 用 `set_rx_callback` 收帧，确认回调参数 `in_isr` 在中断里为 `true`；确认 RX 回调与 `receive()` 没有同时消费同一帧。
- `start()` 后能收到帧；`stop()` 后不再收帧，且此时 `send()` 返回 `NotInitialized`。
