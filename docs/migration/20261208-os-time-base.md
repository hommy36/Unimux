# 20261208：OS 时间基统一到 `core::TimePoint`

`UNIMUX_API_VERSION` 从 `20261207` 递增到 `20261208`。破坏性变更只有一处：`os.hpp` 的时间接口。

## 变更内容

| 旧写法 | 新写法 |
|---|---|
| `std::uint32_t now_ms() noexcept` | `core::TimePoint now() noexcept` |
| `void delay_ms(std::uint32_t ms) noexcept` | `void delay(core::Duration duration) noexcept` |

- `now()` 返回 `core::TimePoint`（微秒），与 `pal::Clock::now()`、`HealthService`、`TaskMonitor` 共用同一时间基。
- `delay()` 接受 `core::Duration`，与 `Signal::wait()`、`Mutex::lock()`、`PeriodicTimer` 一致；tick 换算仍由后端完成并向上取整。
- 框架内唯一的调用点是板级链接检查 `Tests/Board/stm32_board_link.cpp`。

## 迁移

- `now_ms()` → `now()`；需要毫秒整数时用 `core::to_ms(now().time_since_epoch())`。
- `delay_ms(ms)` → `delay(core::ms{ms})`。
- 复写 `assert_fail` 的应用需要自己调用 `unimux::core::call_fatal_handler()`，否则 `set_fatal_handler()` 绑定的处理器不会执行。
- `set_fatal_handler()` / `call_fatal_handler()` 与处理器存储都由 `assert_fail` 的实现文件提供（框架 `src/core/assert.cpp`、主机测试 `Tests/Support/assert_stub.cpp`）；自己提供 `assert_fail` 且不链接这两者时，需要一并定义这三个符号。

## 新增（非破坏）

- `unimux::system::HealthService::set_on_fault()`：故障字从 0 变为非 0 的那一次 `update()` 调用回调。
- `unimux::core::set_fatal_handler()`：断言失败时在终止进程之前调用处理器。
