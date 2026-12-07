@page core Core 概览

Core 是各层共享的值类型和错误通道，不含 IO、任务、设备知识和时间来源。命名空间 `unimux::core`，目录 `Unimux/Core/`。

## 文件

| 文件 | 作用 | 详细说明 |
|---|---|---|
| `include/unimux/core/status.hpp` | 错误码、来源、`Status`、`Ok` | [status.md](status.md) |
| `include/unimux/core/result.hpp` | 带值返回的 `Result<T>`、`UNIMUX_TRY`、`UNIMUX_TRY_ASSIGN` | [result.md](result.md) |
| `include/unimux/core/assert.hpp` `core/assert.cpp` | 契约断言与停机入口 | [assert.md](assert.md) |
| `include/unimux/core/log.hpp` `core/log.cpp` | 编译期等级门控的日志出口 `LogLevel` / `LogSink` / `UNIMUX_LOG` | [log.md](log.md) |
| `include/unimux/core/bytes.hpp` | 只读字节视图 `ByteView` | [bytes.md](bytes.md) |
| `include/unimux/core/time.hpp` | 单调时钟标签、时间点与时长 | [time.md](time.md) |
| `include/unimux/core/units.hpp` | 边界用物理量与换算 | [units.md](units.md) |
| `include/unimux/core/callback.hpp` | 非拥有回调:可调用对象入口(默认)与函数指针入口(函数指针 + 上下文);含可能从中断触发的 `noexcept` 变体(目标必须自身声明 noexcept,编译期 static_assert 拦住) | [callback.md](callback.md) |
| `include/unimux/core/event_hook.hpp` | 平台无关的事件唤醒原语 `EventHook` 与裸机 `EventFlag` | [event_hook.md](event_hook.md) |
| `include/unimux/core/ring_buffer.hpp` | 单生产者单消费者环形缓冲,满时覆盖最旧 | [ring_buffer.md](ring_buffer.md) |
| `include/unimux/core/latest_value.hpp` | 单写者(中断)/单读者(任务)的最新值发布器,seqlock 实现,读者不关中断 | [latest_value.md](latest_value.md) |
| `include/unimux/core/lockable.hpp` | 平台无关的可加锁对象与 RAII `LockGuard` | — |

## 依赖规则

- Core 不包含 HAL、FreeRTOS、CMSIS 或 `main.h`。
- 头文件各自完整，单独 include 即可编译。
- 上层可以依赖 Core，Core 不反向依赖任何层。
- 判断一个类型能否进 Core：至少两个上层需要，且不含策略、IO、时间来源。

## 谁在用它

`Status` 是只关心成败的函数的主要返回方式；需要同时返回值和失败原因时用 `Result<T>`（`Status` 装在 `Result` 里面，不是替代关系）；`ByteView` 用在协议、总线、遥测的数据交换；`TimePoint` 用于采样时间戳与超时判断；单位类型只用在**边界**——`MotorFeedback`、`MotionSample`、`ActuatorCommand` 这类「给人的接口」，`Algorithm` 内部仍是裸 `float`；`Callback` 用于中断回调与事件通知。

## 验证

```
cmake -S Unimux/Tests -B build/tests
cmake --build build/tests --config Debug
ctest --test-dir build/tests -C Debug --output-on-failure
```

当前 76 项检查通过。同一份测试可用 `arm-none-eabi-g++` 交叉编译，确认不只是在主机上成立。

编译选项：C++20、`-fno-exceptions -fno-rtti`、`-Wall -Wextra -Werror`。主机与固件工具链都是 GCC/Clang，MSVC 不在支持范围内。

## 已知限制

- `Callback` 的可调用对象入口上限是 16 字节（64 位），且目标必须平凡可析构。
- `Result<T>` 平铺存储，尺寸为 `sizeof(T) + sizeof(Status)`；值类型必须可默认构造。
- 轮询类接口约定「暂时没有数据」返回 `StatusCode::NotReady`，与真实错误区分。
- 断言在板上默认走到 `std::abort()`，安全停机由固件实现。
- `PI` 暂放在 `include/unimux/core/units.hpp`，等 Algorithm 建立数学常量后再定归属。

## 文档索引

@subpage md_docs_2core_2assert

@subpage md_docs_2core_2bytes

@subpage md_docs_2core_2callback

@subpage md_docs_2core_2event__hook

@subpage md_docs_2core_2latest__value

@subpage md_docs_2core_2log

@subpage md_docs_2core_2result

@subpage md_docs_2core_2ring__buffer

@subpage md_docs_2core_2status

@subpage md_docs_2core_2time

@subpage md_docs_2core_2units
