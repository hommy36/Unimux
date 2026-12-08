# 20261209：两个 delay 接口统一到 `core::Duration`（不递增 API 版本）

本轮不递增 `UNIMUX_API_VERSION`,仍为 `20261209`:库当前没有外部调用方,
签名变化只影响库内与测试。外部工程接入前请先读一遍本文件。

## 变更内容

| 旧写法 | 新写法 |
|---|---|
| `void pal::Clock::delay_us(std::uint32_t microseconds) noexcept` | `void pal::Clock::delay(core::Duration duration) noexcept` |
| `void unimux::system::delay(core::Duration duration) noexcept` | `void unimux::system::os_delay(core::Duration duration) noexcept` |

- `pal::Clock::delay_us()` 的形参从裸 `std::uint32_t` 换成 `core::Duration`(微秒),
  单位由类型携带,不再靠函数名里的 `_us` 后缀表达。`core::ms{...}` / `core::sec{...}`
  会无损隐式转换成微秒,可以直接传。
- `unimux::system::delay()` 只改名,形参与语义都不变。改名是因为两个 delay 现在同名但
  语义相反:`pal::Clock::delay()` 忙等不让出 CPU,`system::os_delay()` 阻塞并让出 CPU,
  调用点需要一眼区分。
- 上一轮把 `delay_ms(std::uint32_t)` 换成 `delay(core::Duration)` 的记录见
  [20261208-os-time-base.md](20261208-os-time-base.md),本轮是那之后的第二次改名。

## 迁移

- `clock.delay_us(1000)` → `clock.delay(core::us{1'000})`;`core::us` 与 `core::Duration`
  是同一个类型,不需要额外换算。
- 自己实现 `pal::Clock` 的后端或测试替身必须把 `delay_us(std::uint32_t)` 改成
  `delay(core::Duration)`:`delay()` 是纯虚函数,签名不匹配时类会变成抽象类,
  编译期就会报错,不会漏到运行期。
- `unimux::system::delay(d)` → `unimux::system::os_delay(d)`,实参不变。

## 语义变化

| 场景 | 旧行为 | 新行为 |
|---|---|---|
| 时长为 0 | 立即返回 | 立即返回(不变) |
| 时长为负 | 旧签名表达不了 | 立即返回,不进入忙等,也不触发断言 |
| 时长超过 uint32 微秒上限(4 294 967 295 µs,约 71.6 分钟) | 旧签名表达不了 | 钳位到上限,不会溢出 |

- 换算与分段逻辑没有变:先按周期向上取整,再按 `2^31` 个周期分段忙等,
  每段结束更新一次回绕扩展。在旧签名能表达的范围内,新旧实现算出的周期数逐位一致。
- 钳位放在换算之前:`core::Duration` 是 int64 微秒,直接乘核心频率会溢出 uint64。

## 库内改动范围

- 16 处调用点改为 `clock_.delay(core::us{...})`:icm45686 8 处、bmi088 3 处、mcp25625 5 处。
- 内部 `*_US` 常量(`STARTUP_US`、`RESET_US`、`INDIRECT_US` 等)仍是 `std::uint32_t`:
  它们是驱动内部的实现细节,不属于公开接口,只在调用点包一层 `core::us{}`。
- `system::os_delay()` 在库内没有调用点,只有 `Tests/Runtime/runtime_tests.cpp` 用到。

## 验证状态

- 主机构建与 `ctest` 9/9 通过,覆盖 `TestClock` 替身、16 处调用点与 `os_delay` 的主机实现。
- `pal/platform/stm32/stm32_clock.cpp` 不在主机构建范围内(没有 ARM 工具链),
  换算与钳位逻辑只用独立程序验证过,板上仍需按 [clock.md](../pal/clock.md) 的验证清单实测。
- `docs/api/` 是 doxygen 生成物,本轮没有重新生成,里面仍是旧签名。
