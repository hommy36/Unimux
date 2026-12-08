# task

契约外的动态任务：栈与控制块由后端从堆里分配。库内不使用它，`os.hpp` 的 `StaticTask` 才是库内路径。

公共头是 [include/unimux/system/os/task.hpp](../../include/unimux/system/os/task.hpp)。它不在 `os.hpp` 里，也不在 `unimux_system_freertos` / `unimux_system_host` 里，要单独链接：

```cmake
target_link_libraries(my_app PRIVATE unimux::system_freertos_dyn)    # 固件
target_link_libraries(my_test PRIVATE unimux::system_host_dyn)       # 主机
```

## 0. 先分清四个东西

| 名字 | 是什么 | 内存 | 谁在用 |
|---|---|---|---|
| `StaticTask`（`os.hpp`） | 静态任务：调用方给栈，对象内联 | 全部静态 | 库内唯一路径，`Runtime` 的任务表就是它 |
| `Task`（本文件） | 动态任务：后端从堆里分配栈与控制块 | 走堆 | 库内零使用点，契约外逃生舱 |
| `Runtime`（`runtime.hpp`） | 装配体：把业务任务、采样、故障汇总与看门狗监督接成一条闭环 | 全部静态 | 应用层 |
| `WatchdogSupervisor` / `TaskMonitor` | 期限与执行统计：全部条目按时才喂狗 | 固定 8 条 | `Runtime` 内置，也可以单独用 |

- `StaticTask` 在 `os.hpp` 里，因为它满足那份契约：全部静态分配，每类对象的存储由构建宏钉在编译期，后端用 `static_assert` 确认放得下。动态 `Task` 违反同一条约定，所以单独一个头、单独一个 target，没有为它改动 `os.hpp` 的契约。
- `Runtime` 只装 `StaticTask`：业务任务加两张内置任务（监督与安全）的栈都从同一个栈池切分。动态 `Task` 不参与这条闭环，也不在 `Runtime` 的任何表里。
- 动态 `Task` 的入口仍复用 `os.hpp` 的 `TaskFunction`（`core::Callback<>`），所以依赖方向是 `task.hpp` → `os.hpp`，反过来不成立。

## 1. 什么时候用它

- 需要在运行期按需增减任务，或者任务数量、栈大小在编译期定不下来。
- 一次性动作：自检、日志转储、OTA 之类的临时任务，跑完就退出。
- 其它情况一律用 `StaticTask`：静态任务的内存上界在编译期与登记期就能算出来，动态任务不行。

用它的人自己承担堆预算、碎片与栈溢出的风险。堆不足只会表现为 `PlatformError`，没有更细的信号。

## 2. 用法

```cpp
#include "unimux/system/os/task.hpp"

#include <atomic>

namespace
{
struct Context
{
    unimux::system::Task *task{nullptr};
    std::atomic<int> runs{0};
};

void worker(void *context) noexcept
{
    auto *ctx = static_cast<Context *>(context);
    while (!ctx->task->wait_stop(unimux::core::ms{100}))
    {
        ctx->runs.fetch_add(1);
    }
}
}    // namespace

static unimux::system::Task task;
static Context context;

void start_worker()
{
    context.task = &task;
    const unimux::core::Status status =
        task.start("worker", {&worker, &context}, 2048U, 3U);
    if (!status.is_ok())
    {
        return;    // Busy / InvalidArgument / OutOfRange / PlatformError
    }
}

void stop_worker()
{
    task.request_stop();    // 入口自己决定何时返回
    if (task.join(unimux::core::ms{500}).is_ok())
    {
        // 现在可以析构，或者重新 start()
    }
}
```

## 3. 接口

| 成员 | 说明 |
|---|---|
| `start(name, function, stack_bytes, priority)` | 创建并启动；`name` 的生命周期必须覆盖任务 |
| `request_stop()` | 置停止标志并唤醒 `wait_stop()`；不会强杀任务 |
| `stop_requested()` | 是否请求过停止 |
| `wait_stop(timeout)` | 入口用：等到停止请求或超时，返回是否已请求停止 |
| `join(timeout)` | 持有者用：等入口返回；`Ok` 之后才能析构或重新 `start()` |
| `is_running()` | 入口是否还在跑 |
| `trampoline()` | 后端专用，应用不调 |

- 入口仍是 `TaskFunction`（`core::Callback<>`）：零堆，捕获上限 2 * sizeof(void *)。要传更多东西就走上下文指针，和 `StaticTask` 一样。
- `stack_bytes` 是**字节数**；FreeRTOS 后端内部向上取整除以 `sizeof(StackType_t)`。深度超出 `configSTACK_DEPTH_TYPE`（默认 `uint16_t`）能表示的范围时返回 `OutOfRange`，不会静默截断成更小的栈。
- `priority` 数值越大越紧急，超过 `system::max_task_priority()` 直接返回 `OutOfRange`；后端里的钳位只是兜底，正常路径走不到。
- 没有 `remove()`：停止是协作式的，入口不返回就没人能收回它的栈。
- 对象本身零堆：内联的原子量加两个 `Signal`；堆只花在后端分配的栈与控制块上。

## 4. 生命周期

`start()` 之后必须 `join()` 成功才能析构或重新 `start()`：

- `trampoline()` 里入口返回后先清 `running_`，再 `done_signal_.notify()`；后端随后删除任务自身，此后不再触碰对象。
- `join()` 只有真的等到这条完成通知才返回 `Ok`，不看 `running_` 就早退——否则调用方析构时，后端线程可能还在 `notify()` 里写这个对象的存储。
- 重复 `join()` 不会再去等一条已经被消费的同步：第二次直接返回 `Ok`。
- 析构里的 `UNIMUX_ASSERT(!running_)` 只拦得住“入口还在跑”。入口刚返回、后端还没收尾时断言拦不住，所以析构前必须 `join()`。
- `join()` 超时返回 `Timeout`：任务还占着堆，这时既不能析构也不能重新 `start()`。
- 重新 `start()` 会清掉停止标志与两条信号的残留通知。

## 5. 状态码

| 场景 | 状态码 |
|---|---|
| 入口还在跑时再次 `start()` | `Busy` |
| `name` 为空、入口无效、`stack_bytes == 0` | `InvalidArgument` |
| `priority > max_task_priority()` | `OutOfRange` |
| 栈深度超出后端深度类型能表示的范围（FreeRTOS 默认 `uint16_t`） | `OutOfRange` |
| 后端分配失败（堆不足） | `PlatformError` |
| `join()` 超时 | `Timeout` |
| 没启动过就 `join()` | `InvalidArgument` |

## 6. 看门狗与监控：能登记，但会拖死链路

`WatchdogSupervisor::add()` 是公开的，技术上可以给动态任务登记一条，入口里自己 `heartbeat(index, now)`。库内不这么做，理由不是「不让」，而是登记了就会出事：

- 两张表都没有注销入口。`TaskMonitor` 与 `WatchdogSupervisor` 只有整体 `reset()`，没有按任务删除，而 `reset()` 只能在注册阶段调。
- `TaskMonitor::add()` 无锁写计数，同样只在登记期安全：运行期再登记会和别的任务的心跳并发。
- `WatchdogSupervisor::missed_at()` 把「从未报到」和「距上次报到超过期限」都判为超期：`task.runs == 0U || now - task.last_start > task.period`。
- `update()` 只要有一位超期就不喂狗。动态任务退出后没人再报到，那一位永久超期，整条看门狗链路从此不再喂狗，直到硬件复位。

所以只有「这个任务永不退出」时登记才成立。`Runtime` 更直接：它内部那张看门狗表由 `add_task()` 自己登记，`watchdog()` 只给只读引用，外面拿不到登记入口。

要监督动态任务，两条路：

- 在入口里自己维护一条独立的监督或喂狗，不进 `WatchdogSupervisor` 与 `TaskMonitor`。
- 需要被监督的任务干脆用 `Runtime` 的静态任务，登记进闭环。

主机后端同理：`host::running_tasks()` 与 `host::join_all()` 都不覆盖动态任务，要等它退出只能用 `Task::join()`。

## 7. 后端

后端只实现一个钩子：

```cpp
core::Status task_backend::create(void **handle, void *context, const char *name,
                                  std::uint32_t stack_bytes, std::uint32_t priority) noexcept;
```

`context` 一定是 `Task *`。后端负责在 `context->trampoline()` 返回之后删除任务自身，并且此后不再触碰 `context`。

- FreeRTOS（`system/os/freertos/task.cpp`）：`xTaskCreate` 加入口里 `vTaskDelete(nullptr)`；堆不足返回 `PlatformError`。
- 主机（`system/os/host/task.cpp`）：`std::thread(...).detach()`，不调度优先级，栈由线程库分配；`host::fail_next_task_create(true)` 让下一次创建返回 `PlatformError`，用来在主机上测失败分支。

## 8. 验证

- 主机测试覆盖 `start()` 的四类拒绝、重复启动、`request_stop()` 加 `join()` 的正常收尾、重复 `join()`，以及注入出来的 `PlatformError`。
- FreeRTOS 侧 `system/os/freertos/task.cpp` 用 `arm-none-eabi-g++ -fsyntax-only -Wall -Wextra -Werror`（h7 配置：ARM_CM4F 端口、Cortex-M7）编译通过，只编不链。
- 板上仍需实测三件事：堆不足返回 `PlatformError`；栈深度换算与截断守卫；`join()` 返回 `Ok` 之后立刻析构不会和后端收尾打架——`xQueueGenericSend` 在让出 CPU 之前是否已经不再触碰队列，工作区里没有 `queue.c`，只能上板确认。

## 9. 常见疑问

**为什么 `StaticTask` 在 `os.hpp` 里，`Task` 在 `task.hpp` 里？**
`os.hpp` 的契约写死了「全部静态分配」，并用 `UNIMUX_OS_TASK_STORAGE` 之类的宏把对象存储钉在编译期。`StaticTask` 满足它，`Task` 违反它；把动态任务放进 `os.hpp` 会让那条约定变成谎话，也会让每个消费方都编译一份堆分配类型。见第 0 节。

**`Runtime` 是干什么的？**
它是装配体：应用只提供「每拍做什么」，周期等待、报到、耗时统计与停止都由 `Runtime` 负责；内置监督任务推进采样、故障汇总与看门狗判定，内置安全任务以最高优先级执行安全动作。它只装 `StaticTask`。见 [runtime.md](runtime.md) 第 8 节。

**看门狗可以登记动态任务吗？**
`WatchdogSupervisor::add()` 能登记，但两张表都没有注销入口，任务一退出那一条就永久超期，`update()` 从此不喂狗。`Runtime` 里的看门狗表根本没有登记入口。见第 6 节。
