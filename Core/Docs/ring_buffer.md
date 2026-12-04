# ring_buffer.hpp

单生产者、单消费者环形缓冲,容量编译期固定,满时覆盖最旧数据。

## 1. 为什么覆盖最旧

实时控制里,过期的数据比缺失更危险。队列满时:

- 丢新数据:控制系统继续用越来越旧的样本,而且不知道已经落后多少。
- 覆盖最旧:队列里始终是最近的 N 条记录,延迟有明确上界。

所以 `push` 在满时丢弃最旧一条,写入新数据,并返回 `false` 表示发生了覆盖。调用方据此累计丢弃次数即可。

## 2. 接口

```cpp
struct RingView
{
    std::uint32_t begin;   // 首元素的绝对序号
    std::size_t size;      // 本次拷贝的元素个数
};

template <typename T, std::size_t Capacity>
class RingBuffer
{
public:
    bool push(const T &value) noexcept;   // 写入方;false 表示覆盖了最旧一条
    bool pop(T &value) noexcept;          // 读取方;队列空时返回 false

    RingView peek(T *destination, std::size_t capacity) const noexcept;
    void consume_to(std::uint32_t position) noexcept;

    std::uint32_t front_position() const noexcept;   // 最早未读的绝对序号
    std::uint32_t back_position() const noexcept;    // 最新元素的绝对序号;空时等于 front_position()

    std::size_t size() const noexcept;
    bool is_empty() const noexcept;
    bool is_full() const noexcept;
    static constexpr std::size_t capacity() noexcept;
    void clear() noexcept;                // 丢弃全部未读数据
};
```

约束:

- `Capacity` 至少为 2,不要求是 2 的幂。索引用 `序号 % Capacity` 计算,容量是编译期常量,编译器会把它强度削减成乘加而不是除法指令。
- `T` 必须可平凡复制,避免在中断里执行构造或析构。
- 需要 32 位无锁原子量,`std::atomic<std::uint32_t>::is_always_lock_free` 不成立时编译失败。
- `is_empty()` / `is_full()` 与其他布尔谓词一样带 `is_` 前缀。
- `back_position()` 返回最新元素的绝对序号。缓冲区为空时返回 `front_position()`,不会回绕成 `0xFFFFFFFF`。

## 3. 并发契约

只有两个角色:

| 角色 | 线程上下文 | 调用 |
|---|---|---|
| 生产者 | 中断或采集任务 | `push` |
| 消费者 | 任务 | `pop`、`size`、`clear` |

**多个生产者或多个消费者都不支持。** 需要时在更上层加锁。

### `pop` 期间必须屏蔽生产者中断

满时 `push` 会推进读位置并覆盖最旧的槽位,而消费者正在拷贝的可能正是这个槽位。因此:

```cpp
// 任务侧
const pal::stm32::InterruptMask mask;
queue_.pop(frame);
```

本类不包含任何平台头,无法自己关中断,这一步由使用方负责。拷贝 `CanFrame` 这类小对象只需十几条指令,屏蔽时间可以忽略。

`push` 在中断里执行时不能被打断,这一点硬件已经保证。

### `peek`、`consume_to` 与 `pop` 的关系

- `pop` 是“取一条并消费”,适合逐条处理的事件流。
- `peek` 只拷贝、不推进读位置,用于“先看清再决定消费多少”。
- `consume_to` 按绝对序号推进读位置,只能前进。

`pop` 等价于 `peek` 一条再 `consume_to(front_position() + 1)`,实现上保留独立路径是为了减少一次函数调用。

`peek` 期间也必须屏蔽写入方中断,原因和 `pop` 相同。

### 消费绝对序号

`peek` 返回的 `view.begin` 是首元素的绝对序号。消费时使用 `consume_to(view.begin + count)`,而不是传入数量:

```text
peek 时 head = 100,view.begin = 100
期间写入方又写了很多,head 已经推进到 400
consume_to(110) → head 不倒退,最多推进到写位置
```

如果用“消费 10 个”,实际消费的是 400 之后的 10 个新元素,和刚才看到的内容不对应。序号比较一律用有符号差值,不能用 `>` 直接比较大小,否则 2^32 回绕后判断失效。

## 4. 内存序

```cpp
// 生产
head_.store(head + 1, std::memory_order_release);   // 覆盖最旧
buffer_[slot_index(tail)] = value;
tail_.store(tail + 1, std::memory_order_release);

// 消费
value = buffer_[slot_index(head)];
head_.store(head + 1, std::memory_order_release);
```

先写数据、后发布索引,消费者先取索引、后读数据,配合 acquire/release 保证数据先于索引可见。Cortex-M 上 32 位原子量无锁,代价只是少量 `DMB`。

## 5. 索引回绕

`head_` 和 `tail_` 都是 32 位无符号数,差值运算按模 2^32 回绕。只要队列中未读数据不超过 `Capacity`(远小于 2^31),差值始终正确。1 kHz 中断下经过 2^32 次压入需要约 49 天才会绕回一次,行为依然正确。

## 6. 典型用法

```cpp
core::RingBuffer<CanFrame, 32> queue;

// 中断
void on_frame(const CanFrame &frame)
{
    if (!queue.push(frame))
    {
        dropped_ = dropped_ + 1U;
    }
}

// 任务
CanFrame frame;
bool received = false;
{
    const pal::stm32::InterruptMask mask;
    received = queue.pop(frame);
}
```

## 7. 验证清单

- 空队列 `pop` 返回 `false`,不修改出参。
- 依次 `push` 后 `pop` 顺序一致。
- 超过容量连续 `push`,只剩最新 `Capacity` 条。
- 满时 `push` 返回 `false`。
- `clear` 后 `size` 为 0。
- 回绕前后 `size` 与顺序正确。
- `peek` 不改变 `size` 和 `front_position`。
- `consume_to` 传入更早的序号被忽略,传入超过写位置的序号被钳到写位置。
- 回绕后 `peek` 拼出的顺序仍然正确。

`try_push()` 提供满时拒绝的 SPSC 模式。生产者只调用 `try_push()`，消费者独占读游标，负责 `pop()`、`consume_to()` 和 `clear()`。使用覆盖模式的 `push()` 时，由调用方串行化读写访问。两种写入策略应各自用于独立的实例。
