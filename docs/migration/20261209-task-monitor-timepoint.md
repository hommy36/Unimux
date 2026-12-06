# 20261209：`TaskMonitor` 迁到 `core::TimePoint`

`UNIMUX_API_VERSION` 从 `20261208` 递增到 `20261209`。破坏性变更只有 `TaskMonitor`。

## 变更内容

| 旧写法 | 新写法 |
|---|---|
| `add(const char *, std::uint32_t period_us)` | `add(const char *, core::Duration period)` |
| `begin(std::size_t, std::uint32_t now_us)` | `begin(std::size_t, core::TimePoint now)` |
| `end(std::size_t, std::uint32_t now_us)` | `end(std::size_t, core::TimePoint now)` |
| `TaskHealth::period_us` / `start_us` / `last_start_us` | `period` / `start` / `last_start`（`core::Duration` / `core::TimePoint`） |
| `TaskHealth::last_interval_us` / `max_interval_us` / `last_duration_us` / `max_duration_us` | `last_interval` / `max_interval` / `last_duration` / `max_duration`（`core::Duration`） |

`core::TimePoint` 是微秒的 64 位时间点，不再有 32 位微秒计数的回绕问题。

## 迁移

- `monitor.add("control", 1000U)` → `monitor.add("control", core::ms{1})`。
- `monitor.begin(id, DWT_us())` → `monitor.begin(id, clock.now())`。
- 读取统计时把 `health->last_interval_us` 改成 `health->last_interval.count()`。

## 新增（非破坏）

- `unimux::system::WatchdogSupervisor`：所有注册任务都在期限内才喂狗，超期位图交给 `on_miss`。
