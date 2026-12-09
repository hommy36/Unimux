# runtime

OS 适配层与执行统计。上层代码只使用这里的接口,不直接调用 `xTask*` / `xSemaphore*`。

## 0. 跨 OS 的公共接口

公共头是 [include/unimux/system/os/os.hpp](../../include/unimux/system/os/os.hpp),内部不出现任何 RTOS 类型:信号量、互斥量、任务的内部存储都是 `alignas(std::max_align_t)` 的字节数组,实际句柄是 `void*`。每类对象的存储尺寸由构建宏给出,后端在编译期用 `static_assert` 确认放得下:

```text
UNIMUX_OS_SEM_STORAGE / UNIMUX_OS_MUTEX_STORAGE / UNIMUX_OS_TASK_STORAGE
```

后端源文件各自实现,CMake 只编一个。当前提供 FreeRTOS(`system/os/freertos/rtos.cpp`)与主机桩后端(`system/os/host/host_os.cpp`)。所有后端必须遵守同一套语义:

| 语义 | 约定 |
|---|---|
| 时间 | 对外只有 `core::TimePoint` / `core::Duration`(微秒),tick 换算是后端内部实现 |
| 任务栈 | 以**字节**计,不暴露 `StackType_t` |
| 优先级 | **数值越大越紧急**,后端负责转换成各自的顺序 |
| 临界区 | 必须同时覆盖任务与普通中断对同一份数据的访问 |
| 分配 | 全部静态,不经过堆 |

> 契约里的任务只有 `StaticTask`。堆分配的动态任务 `Task` 是契约外的逃生舱:单独一个头、单独一个 CMake target,库内不使用,见 [task.md](task.md)。

## 1. 时间

```cpp
core::TimePoint now() noexcept;
void os_delay(core::Duration duration) noexcept;
```

- `now()` 返回 `core::TimePoint`,`os_delay()` 接受 `core::Duration`(微秒);超时、周期与时间戳共用同一个时间基。
- `os_delay()` 与 pal 的 `Clock::delay()` 同名但语义相反:后者忙等不让出 CPU,前者阻塞并让出 CPU,带 `os_` 前缀是为了在调用点一眼区分。
- tick 换算已收进后端,不再出现在公共头;一律向上取整,既避免 `1 ms` 在 100 Hz tick 下被算成 0,也保证超时不会提前到期。
- 当前工程 tick 1 kHz,但接口不假设这个值;亚毫秒超时只有在更高的 tick 率下才分辨得出来。

## 2. 临界区

```cpp
{
    const system::CriticalSection section;
    // 任务级临界区
}
```

- FreeRTOS 后端使用 `taskENTER_CRITICAL`,屏蔽到 `configMAX_SYSCALL_INTERRUPT_PRIORITY`。
- **只能在任务里使用**。中断里需要屏蔽时用 pal 的 `InterruptMask`(PRIMASK)。
- 临界区只包内存操作,不要在里面延时、打印或等待。

## 3. 信号与互斥

```cpp
system::Signal signal;      // 二值信号,静态分配
signal.notify_from_isr();   // 中断里
signal.wait(core::ms{10});  // 任务里,true 表示收到

system::Mutex mutex;        // 静态分配
system::Lock lock{mutex, core::ms{5}};
if (lock.is_locked()) { /* ... */ }
```

- `Signal` 用于异步完成:pal 的 SPI/I2C DMA 回调里 `notify_from_isr`,任务里 `wait`。
- 通知会合并,不能把“收到一次通知”当成“恰好一个数据包”;数据本身要用队列或快照传递。
- `Mutex` 不是递归锁,同一任务不要重复加锁。
- 两者都使用 `StaticSemaphore_t`,不经过堆。

### 3.1 绑成 EventHook

`Signal` 可以绑成 Core 的 `EventHook`,供 Ports / 板级装配接线:

```cpp
system::Signal signal;
core::EventHook hook = signal.hook();     // 只在启动时取一次

uart.set_event_hook(hook);                 // 启动外设之前绑定
```

- `hook()` 按 `in_isr` 分派:中断里 fire 走 `notify_from_isr()`,任务里 fire 走 `notify()`。`in_isr` 由后端现场判定,应用不需要自己判断。
- `Signal::hook()` 是 **RTOS-only**:裸机没有信号量,请用 `core::EventFlag`,见 [event_hook.md](../core/event_hook.md)。
- 钩子只负责“唤醒”,不携带数据;数据本身要用队列或快照传递。
- 绑定时机:启动前绑定最省事,运行期改绑也安全——后端写侧关中断赋值,中断侧在临界区内取副本、临界区外调用;改绑后旧钩子可能仍在执行最后一次调用。

## 4. 任务

```cpp
static std::uint32_t stack[512];    // 2048 字节
static system::StaticTask task{"control", {&control_entry, nullptr}, stack, sizeof(stack), 3};

const core::Status status = task.start();
if (!status.is_ok())
{
    // Busy 表示已经启动过,InvalidArgument 表示入口或栈非法,PlatformError 表示后端建任务失败
}
```

- 创建时静态分配,栈和控制块由调用方提供,生命周期必须覆盖任务。
- `stack_bytes` 是**字节数**;FreeRTOS 后端内部除以 `sizeof(StackType_t)` 换算成深度。
- `priority` 越大越紧急,超出 `configMAX_PRIORITIES` 时后端钳位到最大值;上限用 `system::max_task_priority()` 查询,需要保证优先级关系的调用方必须先按它校验。
- 入口函数返回后自动删除任务并清空句柄，`is_started()` 随即变回 false；不会触发断言。
- `start()` 只成功一次：已启动返回 `Busy`，入口、栈或栈长非法返回 `InvalidArgument`，后端建任务失败返回 `PlatformError`。
- 任务数量、优先级、栈大小由固件 Task/Robot 层决定,本层不设默认值。
- 需要堆分配的任务见 [task.md](task.md):那是契约外的东西,库内不用,也不进看门狗与监控。

## 5. 周期等待

```cpp
system::PeriodicTimer timer{core::ms{1}};    // 1 ms

for (;;)
{
    timer.wait();                   // 按绝对节拍推进
    // 控制计算
}
```

- 内部使用 `vTaskDelayUntil`,周期误差不累积;不要用 `os_delay(core::ms{1})` 代替。
- 首次 `wait()` 建立基准;`set_period()` 会清掉基准,下一轮重新对齐。
- 任务超时不会自动补偿,恢复后按原节拍继续;掉帧情况交给 `TaskMonitor` 统计。

## 6. 执行统计

```cpp
system::TaskMonitor monitor;

// add 成功时带任务下标,表已满返回 Overflow
const auto index = monitor.add("control", core::ms{1});
if (!index.is_ok())
{
    // 表已满
}
const std::size_t id = index.value();

for (;;)
{
    timer.wait();
    const core::TimePoint start = clock.now();
    monitor.begin(id, start);

    // 控制计算

    monitor.end(id, clock.now());
}

// 别的任务里读统计:按值拿一份一致快照
const auto health = monitor.health(id);
if (health.is_ok())
{
    std::printf("%s runs=%u overruns=%u\n", health.value().name,
                static_cast<unsigned>(health.value().runs),
                static_cast<unsigned>(health.value().overruns));
}
```

- 时间戳由调用方提供,统一是 `core::TimePoint`(微秒);用 pal 的 `Clock::now()` 或 `system::now()`。
- `system::now()` 在 FreeRTOS 后端把 32 位 tick 扩展成 64 位(1 kHz 下原始计数 49.7 天回绕),所以至少每 49.7 天要有一次调用;监督任务每拍都调,实际不会漏。
- 超过周期 1.5 倍记一次 `overruns`,过滤单 tick 抖动;阈值是编译期常量,便于统一调整。
- `max_interval` / `max_duration` 是上电以来的峰值,`reset()` 后重新统计。
- `TaskMonitor` 不做动态分配,最多 8 个任务;需要更多时改 `MAX_TASKS`。
- 统计本身在任务里执行,不屏蔽中断,开销是几次整数运算。
- 同一个下标只由被统计的那个任务调 `begin` / `end`(单写者);`health()` 可以在任意任务里调。
- `health()` 按值返回一份一致快照:下标越界返回 `OutOfRange`,写者正在发布、三次重试都没拿到稳定帧时返回 `Busy`。读者不会读到半更新的一帧,手里的副本也不会被后续 `begin` / `end` 改掉。
- 快照载荷使用 lock-free 原子字节发布,读侧最多重试 `MAX_READ_ATTEMPTS` 次就返回 `Busy`,不会和低优先级写者互相等待。
- `period` 用于执行间隔与超时统计,`deadline` 用于看门狗报到期限。两项分别保存在 `TaskHealth` 中。
- `reset()` 只在注册阶段调用,与 `begin` / `end` / `health` 并发时没有保护。

## 7. 看门狗监督

```cpp
system::WatchdogSupervisor supervisor;
const auto id = supervisor.add("control", core::ms{10});   // 期限 10 ms

// 任务每轮开头报到
supervisor.heartbeat(id.value(), system::now());

// Runtime 在主循环里调用:全部任务都在期限内才喂狗
core::Status kick_status = core::Ok;
if (!supervisor.update(system::now(), watchdog, on_miss, &kick_status))
{
    // 有人超期:没有喂狗,on_miss 已经收到超期位图
}
// kick_status 非 Ok 表示喂狗失败:硬件复位将至,必须立刻进安全态
```

- 喂狗不是「谁记得喂就喂」:只有全部注册任务都在期限内,`update()` 才 `kick()`。
- `kick()` 失败会让 `update()` 返回 false,并把状态写进 `kick_status`:喂狗失败必须向上传播,不能继续装作健康。
- `update()` 由 Runtime 在主循环里调用,不是每个任务自己调。
- 不建第二张期限表:期限与最后报到时刻都读 `TaskMonitor` 的快照,时间基统一。
- 读快照失败(写者正在发布)时视为该任务此刻正在报到,不算超期。
- 从未报到过的任务视为超期:注册之后必须先 `heartbeat()` 一次。
- `on_miss` 必须 `noexcept`;超期位图按注册顺序占位。
- 独立的 `WatchdogSupervisor` 可以给任何任务登记,但两张表都没有注销入口:任务退出后那一条会永久超期,`update()` 从此不喂狗。契约外的动态 `Task` 因此不进看门狗,见 [task.md](task.md)。

## 8. Runtime 装配

`Runtime` 把业务任务、采样、故障汇总与看门狗监督接成一条闭环,应用只提供「每拍做什么」。

```cpp
static system::Runtime<8192U> runtime{
    system::RuntimeConfig{core::ms{1}, 4U, 5U, 1024U, 1024U, core::ms{10}}};

if (!runtime.add_sample_channel({"imu", core::ms{2}, core::ms{10}}, read_imu).is_ok() ||
    !runtime.add_health_source({"imu_offline", core::ms{20}, false}, check_imu).is_ok() ||
    !runtime.add_health_source({"rc_link", core::ms{50}, true}, check_link).is_ok())
{
    return 1;
}

runtime.add_task({"control", core::ms{2}, core::ms{5}, 1024U, 3U,
                  system::TimerSource::Periodic, control_step});
if (!runtime.set_safe_state_handler(enter_safe_state).is_ok()) { return 1; }

const core::Status status = runtime.start(watchdog, core::ms{100});
```

- 业务任务的周期等待、报到、耗时统计与停止都由 Runtime 负责;`entry` 只接收本拍的 `core::TimePoint`。
- `start()` 先准备全部暂停任务,全部成功后才放行;准备失败会取消已创建的暂停任务并归还本次切出的内置任务栈,可安全重试或销毁 Runtime。
- `Runtime` 只装 `StaticTask`:任务表、两张内置任务与栈池全部静态。契约外的动态 `Task` 不参与这条闭环,也不在 `Runtime` 的任何表里,见 [task.md](task.md)。
- 内置监督任务按 `supervisor_period` 推进内部采样、故障汇总与看门狗服务。
- 内置安全任务以 `safe_priority` 等待故障与超期位图;`safe_priority` 必须高于所有业务任务与监督任务,否则 `start()` 返回 `InvalidArgument`。
- 故障与超期只置位并唤醒安全任务,不在监督任务里直接做安全动作:监督任务被业务代码拖住时,安全动作仍然能抢占执行。
- 安全回调收到两个位图:健康故障字与看门狗超期位图。两张表的位序各自独立,合并成一个字会互相覆盖。
- 喂狗失败按故障上报:故障字最高位 `Runtime::WATCHDOG_FAULT` 置位,安全任务立刻接管。
- `start()` 之前必须完成全部登记:启动后 `add_task()`、`add_sample_channel()`、`add_health_source()`、`set_health_fault_handler()` 与 `set_safe_state_handler()` 一律返回 `Busy`。优先级超出 `system::max_task_priority()` 时 `add_task()` 与 `start()` 返回 `OutOfRange`。
- `samples()` 和 `health()` 返回 `core::Result<Snapshot>`,不会暴露 Runtime 内部服务。快照读取最多尝试三次,并发写入时返回 `Busy`。看门狗表不提供登记入口,多一条没人报到的条目会让 `update()` 永不喂狗。
- `set_health_fault_handler()` 绑定的用户回调由监督任务调用,Runtime 内部的安全故障上报仍会执行。
- 锁存故障在启动后无法通过 `Runtime` 清除:`health()` 只读,`clear_latched()` 不可达,锁存语义因此是「置位后保持到复位或重新启动」。独立的 `HealthService` 实例不受此限制。
- 栈从同一个栈池顺序切分,不经过堆;栈池不够时返回 `Overflow`。
- `TimerSource::Hardware` 当前没有接入端口,登记即返回 `Unsupported`。
- 停止是协作式的:`request_stop()` 置位并唤醒安全任务,各任务在下一个节拍退出。
- 看门狗由监督任务首拍武装,不在 `start()` 里武装:武装后到第一次喂狗之间的初始化时间会算进超时。武装失败按 `Runtime::WATCHDOG_FAULT` 上报并且不喂狗;`watchdog_timeout` 必须不小于两个监督周期,否则 `start()` 返回 `InvalidArgument`。监督任务与安全任务不登记进看门狗表:它们自己卡死由硬件看门狗兜底。

## 9. 主机桩后端

`unimux_system_host` 用 `std::thread` 实现任务,用可注入的时钟驱动全部等待类调用,只在主机工具链下构建。控制面在 [include/unimux/system/os/host/host_os.hpp](../../include/unimux/system/os/host/host_os.hpp):

```cpp
host::use_manual_clock(core::TimePoint{});   // now() 只由 advance() 推进
host::advance(core::ms{10});                 // 推进时钟并唤醒到期的等待者
host::wait_for_blocked(mark + 1U);           // 等到下一次阻塞发生,替代 sleep
host::wait_until_idle();                     // 等所有任务停稳在等待里,按节拍单步
host::join_all();                            // 等所有已启动任务结束
```

- `os.hpp` 的 `StaticTask` 入口是 `void()`,没有让出点,所以主机后端用线程而不是协作式调度。
- `block_count()` 单调递增:测试先记标记,再 `wait_for_blocked()`,断言不依赖真实时间。
- `wait_until_idle()` 判定「没有任务在跑,且没有任务已被唤醒还没恢复」:推进时钟前后各调一次,就能按节拍单步驱动整个 Runtime。
- `PeriodicTimer` 直接用 64 位微秒计数,`period()` 原样往返,长时间运行不会在 32 位微秒边界饱和。
- 周期任务落后时会跳过已错过的节拍,等待下一个未来节拍,不会连续立即补跑积压周期。

## 10. 验证

- 主机测试覆盖 `TaskMonitor` 的周期、耗时、超时计数和下标越界。
- 主机测试用写者线程加读者线程验证 `health()` 返回的每一份快照都是完整帧。
- 主机测试覆盖 `Runtime` 的登记校验、周期节拍与喂狗、看门狗超期、健康故障与喂狗失败五条路径。
- 主机测试覆盖契约外动态 `Task` 的启动拒绝、重复启动、注入的 `PlatformError`、协作式停止与重复 `join()`。
- RTOS 接口只在固件工程编译(`unimux_system_freertos`),主机测试不依赖 FreeRTOS。
- 新增后端时,只需按 `include/unimux/system/os/os.hpp` 的语义实现一份 `.cpp`,并在 CMake 里提供四个存储/选择宏。
- 板上验证:1 kHz 任务连续运行 10 分钟,`overruns` 不增长;人为插入 2 ms 忙等,`overruns` 增加一次。
