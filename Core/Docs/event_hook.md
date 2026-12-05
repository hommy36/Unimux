# event_hook.hpp

平台无关的事件唤醒原语：`EventHook` 保存一个“事件已发生”时要调用的回调，可以把它理解成一根「有人该醒了」的线；`EventFlag` 是裸机用的原子标志。零分配、无虚表，可以在中断里 `fire`。

## 1. 职责与边界

- Core 只提供「通知」这一件事：谁该醒、怎么醒，Core 不决定也不该决定。
- 唤醒能力由 System 层（`Signal`）或板级装配提供。Core 不依赖任何 RTOS，裸机和 RTOS 用的是同一套原语。
- Pal 只负责「什么时候 fire」和「fire 时 `in_isr` 是多少」；被唤醒方怎么醒，是应用层的事。

## 2. EventHook

### 2.1 接口

```cpp
class EventHook
{
public:
    using Function = void (*)(void *context, bool in_isr) noexcept;

    constexpr EventHook() noexcept = default;
    template <class F>
    constexpr EventHook(F function, void *context) noexcept;

    [[nodiscard]] constexpr bool is_bound() const noexcept;
    constexpr explicit operator bool() const noexcept;

    void fire(bool in_isr) const noexcept;
};
```

内部只有两个指针：`Function function_{nullptr}` 和 `void *context_{nullptr}`。32 位目标上 8 字节，64 位主机上 16 字节，可平凡复制。

### 2.2 fire(bool in_isr)

后端调用，触发绑定的目标。

- `function_` 为空时什么都不做，空钩子可以随便传。
- `in_isr` 表示「当前是否处于中断上下文」，**必须由后端现场判定**，不许硬编码 `true` / `false`。硬编码会在将来把 fire 点挪到任务上下文时静默传错。
- 平台侧提供判定函数，STM32 是 `pal::stm32::in_interrupt_context()`。

应用不需要自己判断「我在不在中断里」：回调收到的 `in_isr` 就是答案。

### 2.3 目标必须自身声明 noexcept

构造函数写成模板，靠 `static_assert` 拦：

```cpp
template <class F>
constexpr EventHook(F function, void *context) noexcept
{
    static_assert(std::is_same_v<F, std::nullptr_t> || std::is_nothrow_invocable_v<F &, void *, bool>,
                  "事件钩子的目标必须声明 noexcept");
}
```

接受：

| 目标 | 结果 |
|---|---|
| 自身声明 `noexcept` 的函数指针 | 接受 |
| `noexcept` 的无捕获 lambda | 接受 |
| `nullptr`，即 `EventHook{nullptr, nullptr}` | 接受，等价于空钩子 |

拒绝：

| 目标 | 结果 |
|---|---|
| 没有声明 `noexcept` 的目标 | 编译失败，`static_assert` 报错「事件钩子的目标必须声明 noexcept」 |

机制说明：`noexcept` 函数指针类型只保证「调用点视为不抛」——真抛了会 `std::terminate`，而不是穿过中断边界。C++17 起非 `noexcept` 的函数指针能隐式转换成 `noexcept` 函数指针，所以类型本身拦不住任何东西。真正拦住非 `noexcept` 目标的是构造函数里的 `static_assert`，不是类型转换。

默认构造的空钩子不经过这条约束。

### 2.4 绑定时机

只允许在启动外设之前绑定。运行期改绑需要平台无关的临界区原语（下一轮引入的 `core::Lockable`）；当前后端没有保护，运行期改绑就是数据竞争。

## 3. EventFlag

裸机适配器：一个原子标志加主循环检查。

```cpp
class EventFlag
{
public:
    constexpr EventFlag() noexcept = default;

    EventFlag(const EventFlag &) = delete;
    EventFlag &operator=(const EventFlag &) = delete;

    [[nodiscard]] EventHook hook() noexcept;
    [[nodiscard]] bool take() noexcept;
    [[nodiscard]] bool is_pending() const noexcept;
    void clear() noexcept;
};
```

| 接口 | 语义 |
|---|---|
| `hook()` | 返回绑到本对象的 `EventHook`，可以直接交给 Ports 的 `set_event_hook` |
| `take()` | 原子地取走并清标志，`true` 表示自上次调用以来有事件 |
| `is_pending()` | 只读查询，不消费 |
| `clear()` | 丢弃尚未处理的事件 |

标志是 `std::atomic<bool>`：`take()` 用 `exchange(false, acq_rel)`，读用 `acquire`，写用 `release`。

`EventFlag` 不可拷贝，但可以放进静态存储或作为长期成员存在。

**只保证「不漏」，不保证「及时」**：主循环一步阻塞多久，接收延迟就是多久。

## 4. 接线点

| 端口 | 接口 | 载荷 |
|---|---|---|
| `pal::CanPort` | `set_rx_callback(RxCallback)` | 经典帧 |
| `pal::CanPort` | `set_fd_rx_callback(FdRxCallback)` | FD 帧 |
| `pal::CanPort` | `set_event_hook(core::EventHook)` | 不带数据：错误、bus-off、error-passive；发送完成尚未接入 |
| `pal::UartPort` | `set_event_hook(core::EventHook)` | 不带数据：接收缓冲有新字节、发送完成或出错 |

这些接口在 Ports 里是**默认空实现**，不是纯虚：没有异步数据源的后端不实现，回调不会被触发。

CAN 的 RX 回调带帧数据，事件钩子不带数据；UART 只有事件钩子，没有带数据的 RX 回调。细节见 [can.md](../../Pal/Docs/can.md) 与 [uart.md](../../Pal/Docs/uart.md)。

## 5. 三种接线范式

三种范式的区别只在「回调做什么」和「唤醒谁」，数据通路不变。

### 范式 A：回调直连

回调里直接处理数据。解析逻辑必须极短且 ISR 安全：不做阻塞等待、不动态分配、不调用非 `FromISR` 版本的 RTOS API。

```cpp
// 签名与 pal::CanPort::RxCallback 对齐
static void on_frame(void *context, bool in_isr, const pal::CanFrame &frame) noexcept
{
    auto *robot = static_cast<Robot *>(context);
    robot->on_motor_frame(frame);    // 只做分发或置标志
}

can.set_rx_callback({&on_frame, &robot});
```

- 适用：负载极轻，或者下游只要一个标志位。
- 代价：回调跑在中断上下文里，时间预算由中断周期决定；解析一重就会拖累实时性。
- `in_isr` 由后端判定；在中断里 fire 时是 `true`，但不要在回调里写死这个判断。

### 范式 B：队列 + 唤醒

回调只做两件事：把数据放进队列，唤醒等待方。解析放在任务里。

```cpp
class CanLink
{
public:
    void start(pal::CanPort &can)
    {
        wakeup_ = signal_.hook();          // 只在启动时取一次
        can.set_rx_callback({&CanLink::on_frame, this});
    }

    void run()
    {
        pal::CanFrame frame{};
        for (;;)
        {
            signal_.wait(core::ms{10});     // 没有事件就睡
            while (queue_.pop(frame))
            {
                parse(frame);               // 解析在任务上下文
            }
        }
    }

private:
    static void on_frame(void *context, bool in_isr, const pal::CanFrame &frame) noexcept
    {
        auto *self = static_cast<CanLink *>(context);
        self->queue_.push(frame);           // 数据在这里落地
        self->wakeup_.fire(in_isr);         // in_isr 由后端判定
    }

    core::RingBuffer<pal::CanFrame, 32> queue_;
    system::Signal signal_;
    core::EventHook wakeup_{};
};
```

- 唤醒用 `system::Signal`：它的 `hook()` 把 `in_isr` 分派成 `notify_from_isr()` 或 `notify()`，任务侧用 `wait()` 收。
- **需要 RTOS**。裸机请看范式 C。
- 队列满时 `push()` 返回 `false`，这一帧被覆盖（`core::RingBuffer` 的语义是覆盖最旧），应用自己决定要不要计数。
- 消费者取帧时按 `core::RingBuffer` 的约定屏蔽生产者中断（`pal::stm32::InterruptMask`），见 [ring_buffer.md](ring_buffer.md)。
- 通知会合并：收到一次通知不等于恰好一个包，帧数以队列为准。

### 范式 C：裸机标志位

不上 RTOS 时唯一可用的唤醒形态：把 `EventHook` 绑到 `core::EventFlag`，唤醒退化成「置一个原子标志」，主循环轮询这个标志。

UART 只有事件钩子，钩子本身就是唤醒源：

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
    control_step();                  // 这一步阻塞多久，接收延迟就是多久
}
```

CAN 的 RX 数据不在事件钩子上，要用 RX 回调把帧推进自己的队列，同时置标志：

```cpp
class CanLink
{
public:
    void start(pal::CanPort &can)
    {
        wakeup_ = flag_.hook();      // 只在启动时取一次
        can.set_rx_callback({&CanLink::on_frame, this});
    }

    void poll()
    {
        pal::CanFrame frame{};
        while (queue_.pop(frame))
        {
            parse(frame);             // 解析在主循环上下文
        }
    }

    bool take()
    {
        return flag_.take();           // 标志属于本对象,主循环通过它取
    }

private:
    static void on_frame(void *context, bool in_isr, const pal::CanFrame &frame) noexcept
    {
        auto *self = static_cast<CanLink *>(context);
        self->queue_.push(frame);
        self->wakeup_.fire(in_isr);
    }

    core::RingBuffer<pal::CanFrame, 32> queue_;
    core::EventFlag flag_;
    core::EventHook wakeup_{};
};

// 主循环
if (link.take())
{
    link.poll();
}
```

- **只保证「不漏」，不保证「及时」**：主循环一步阻塞多久，接收延迟就是多久。
- 标志会合并多次事件，取到标志后按「队列里实际有多少数据」处理，不要按「来了几次」处理。
- 队列取帧同样要屏蔽生产者中断，规则见 [ring_buffer.md](ring_buffer.md)。

## 6. 验证清单

- [ ] 空钩子 `EventHook{}` 调 `fire()` 不崩。
- [ ] 绑定 `noexcept` 函数指针、`noexcept` 无捕获 lambda、`nullptr` 三种目标都能编译；非 `noexcept` 目标编译期报「事件钩子的目标必须声明 noexcept」。
- [ ] `EventFlag` 的 `take()` 取走后 `is_pending()` 为 false，`clear()` 能丢弃未处理事件。
- [ ] 中断里 fire `EventHook`，主循环能观察到标志。
- [ ] `in_isr` 在中断里为 `true`、在任务里为 `false`，后端没有硬编码。
