# 任务和中断之间的数据通道

| 用途 | 类型 | 容量用尽时 |
|---|---|---|
| 姿态、遥控状态、最新目标 | `Snapshot<T, Guard>` | 替换上一版本 |
| 连续采样 | `SampleQueue<T, N, Guard>` | 覆盖最旧样本并增加 `dropped()` |
| 模式切换、校准、一次性命令 | `CommandQueue<T, N>` | 拒绝新命令并增加 `rejected()`（`push()` 返回 `Overflow`） |

Device 对象由一个执行上下文持有。需要跨任务交接时，由采集任务或 Module 发布带时间戳的值。

`Snapshot::read()` 一次返回 `{value, version}`。守卫覆盖整次复制，读取者无需自旋等待写者。快照与覆盖队列在每次访问时构造一个 `Guard`，板级装配选择能够覆盖实际读写上下文的策略。STM32 单核任务与普通中断可使用 `pal::stm32::InterruptMask`。任务专用策略也可以用互斥锁。

```cpp
using Guard = pal::stm32::InterruptMask;
system::Snapshot<device::MotionSample, Guard> imu_snapshot;
imu_snapshot.write(sample);
const auto reading = imu_snapshot.read();
```

`SampleQueue` 在复制和更新游标时持有守卫。调用方可以在 `peek()` 拷贝后用绝对序号调用 `consume_to()`。缓冲区在两次调用之间可能前进，过期游标会被忽略。按消费者最坏阻塞时间和生产频率设置容量，并监控 `dropped()`。

`CommandQueue` 使用单生产者单消费者模式。生产者独占写游标，消费者独占读游标，并负责 `clear()`。`push()` 成功返回 `Ok`，队列已满返回 `Overflow` 并把消息拒掉，处理返回值决定重试或上报。容量至少为 2。
