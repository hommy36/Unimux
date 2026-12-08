# Clock 端口

## 1. 职责

提供两件事：

- `now()`：单调递增的微秒时间戳，用于测量间隔、打时间戳、判断超时。
- `delay()`：忙等指定的时长（`core::Duration`，微秒），用于传感器上电时序、片选建立时间等短延时。

不负责：定时任务、周期调度、FreeRTOS tick、日历时间、功耗管理。这些属于 System 层或 RTOS。

## 2. 契约

| 接口 | 单位 | 上下文 | 失败行为 |
|---|---|---|---|
| `init()` | — | 启动 | 默认实现返回 `Unsupported`，后端可覆写 |
| `now()` | 微秒 | 任务、中断 | 未初始化时断言失败，不返回 |
| `delay(duration)` | 由类型携带（微秒） | 启动、任务；中断仅限极短延时 | 非正值直接返回；未初始化时断言失败，不返回 |

`now()` 只保证**差分**有意义，不保证绝对值对应芯片上电时刻。

`delay()` 的单位由 `core::Duration` 携带（微秒）；`core::ms{...}`、`core::sec{...}` 会无损隐式转换成微秒，可以直接传，不必自己换算。

### 2.1 init

```cpp
[[nodiscard]] virtual core::Status init() noexcept;
```

- 与其它端口不同：**时钟使能属于框架职责**（CubeMX 不管 DWT），所以 `Clock` 的生命周期由接口自己实现，板级装配通过 `pal::Clock&` 调用 `init()` 即可，不用自己碰 CMSIS。
- 默认实现返回 `Unsupported`：没有可用时钟源的后端不用覆写。
- `init()` 应在系统时钟配置完成之后调用。
- `STM32Clock` 另有带频率的重载 `init(std::uint32_t core_clock_hz)`，它**不参与端口契约**，只给需要显式频率的场合用（见 §6）。

## 3. 时间模型

STM32 实现使用内核的 DWT 周期计数器 `CYCCNT`，它按核心频率递增，32 位，回绕后从 0 重新开始。

```
total_cycles = (wrap_count << 32) | CYCCNT
microseconds = total_cycles / f * 1e6
```

为避免 `total_cycles * 1e6` 在 64 位里溢出，换算拆成两段：

```
seconds    = total_cycles / f
remainder  = total_cycles % f
microseconds = seconds * 1e6 + remainder * 1e6 / f
```

余数项最大为 `f * 1e6`，550 MHz 时约 `5.5e14`，远小于 `2^63`。

回绕检测在 `now()` / `delay()` 内完成：本次 `CYCCNT` 小于上次记录值时，说明计数器已回绕，高 32 位加一。

## 4. 调用频率要求

32 位计数器在 550 MHz 下约 **7.81 秒**回绕一次：

```
2^32 / 550e6 ≈ 7.81 s
```

`now()` 或 `delay()` 必须**在一个回绕周期内至少调用一次**。超过这个间隔，实现无法判断中间回绕过几次，时间会倒退。

规避办法：

- System 层的心跳任务、任务监控本来就会周期调用，正常运行时不会触发。
- `delay()` 在开始和每个等待段结束时都会更新回绕状态，长时间忙等不会让下一次 `now()` 漏计。
- 长时间调试暂停、低功耗停机后，重新调用 `init()` 复位高 32 位并重新锚定。

中断里调用同样计入频率要求，不要只在启动时读一次。

## 5. 并发与临界区

回绕扩展是“读 `CYCCNT`、比较、写回状态”三步，中断打断会造成漏计。因此 `now()` 每次调用、`delay()` 在开始和每个等待段结束时都会短暂关中断（PRIMASK 保存与恢复，约十几条指令）。

代价与边界：

- 1 kHz 控制周期完全无压力。
- 不要在几十 kHz 以上的紧循环里反复调用 `now()`；需要高频计时时直接读 `CYCCNT` 做差值。
- 在中断里调用是安全的，PRIMASK 会恢复到调用前的状态，不会破坏嵌套。

## 6. 初始化

```cpp
unimux::pal::stm32::STM32Clock clock;
const core::Status status = clock.init();                     // 使用 SystemCoreClock(端口契约)
const core::Status status_explicit = clock.init(550'000'000); // 或显式给频率(后端重载)
```

- 必须在系统时钟配置完成后调用，否则频率记录错误。
- 不清零 `CYCCNT`，因为 TaskMonitor 等模块可能已把它用于运行时间统计；重复初始化只重置回绕计数。
- 时钟树变化后需要重新 `init()`，否则频率变了而换算仍用旧值。
- 无参的 `init()` 覆写端口契约；带频率的 `init(550'000'000)` 是后端专有重载，不参与契约。
- 每个内核只创建一个 `STM32Clock` 实例；DWT 是内核级外设，构造函数用断言拦截第二个实例，析构时释放该约束。
- 频率为 0（`SystemCoreClock` 未配置）时返回 `InvalidArgument`；内核没有周期计数器（`DWT_CTRL_NOCYCCNT`）或使能失败时返回 `Unsupported`。

## 7. 精度

- 分辨率是 1 个核心周期，550 MHz 时约 1.82 ns。
- 输出截断到微秒，单次读数有不到 1 us 的向下误差；差分两次读数误差不超过 1 us。
- `delay()` 按周期向上取整，实际延时不少于请求值，误差约一个周期加上循环开销；请求超过 uint32 微秒上限（约 71.6 分钟）时钳位到上限，不会溢出。
- 调试器暂停内核时 `CYCCNT` 是否继续计数取决于 DBGMCU 配置；依赖时间的协议在高频断点调试时可能出现超时。

## 8. 与旧实现的关系

旧 `DWT_BSP` 的 `DWT_Get_Delta_s(&last_cycles)` 由调用方保存上次周期数，只处理一次回绕，且两次采样必须短于 7.8 秒。新 `Clock` 把扩展状态封装在对象内部，对外只给 64 位时间戳，调用方不再关心回绕。

旧 `TICK_BSP` 基于 HAL tick，提供毫秒级 `TICK_Is_Due`、`TICK_Delay_ms`。新分层中：

- 周期判断应由 System 层的调度器完成，不再放在 pal。
- 毫秒级忙等属于 RTOS API，不属于 pal。
- 微秒级忙等由 `delay()` 覆盖。

两者在旧 `thm` target 中继续存在，新代码只依赖 `Clock`。

## 9. 用法

```cpp
#include "unimux/pal/ports/clock.hpp"

// 依赖注入:构造时传入,不在内部取全局对象
class SomeDevice
{
public:
    explicit SomeDevice(unimux::pal::Clock &clock) : clock_{clock} {}

    void poll()
    {
        const core::TimePoint now = clock_.now();
        if ((now - last_poll_) > core::Duration{10'000})
        {
            last_poll_ = now;
            // 10 ms 周期动作
        }
    }

private:
    unimux::pal::Clock &clock_;
    core::TimePoint last_poll_{};
};
```

初始化顺序：

```cpp
clock.init();                  // 系统时钟配置完成之后
sensor.reset();                // 器件复位
clock.delay(core::us{1'000});  // 等待上电稳定
```

## 10. 系列适配

`pal/platform/stm32/stm32_clock.cpp` 不直接包含 `stm32h7xx.h`，而是包含 `include/unimux/pal/platform/stm32/stm32_series.hpp`，由它按宏选择 CMSIS 设备头：

```text
UNIMUX_STM32_H7 -> stm32h7xx.h
UNIMUX_STM32_F4 -> stm32f4xx.h
UNIMUX_STM32_F1 -> stm32f1xx.h
UNIMUX_STM32_G4 -> stm32g4xx.h
UNIMUX_STM32_L4 -> stm32l4xx.h
```

系列宏由 `Unimux/CMakeLists.txt` 自动推断：读取 `stm32cubemx` 目标的 `INTERFACE_COMPILE_DEFINITIONS`，匹配其中的 `STM32H7`、`STM32F4` 等设备宏。CubeMX 生成的设备宏是唯一事实来源，新板子不需要手写系列宏。

单独编译 `pal/platform/stm32/stm32_clock.cpp` 时，需要同时提供 CubeMX 的设备宏和系列宏，例如 `-DSTM32H723xx -DUNIMUX_STM32_H7`。前者让 `stm32h7xx.h` 选中具体型号，后者由 `include/unimux/pal/platform/stm32/stm32_series.hpp` 用来选择系列头。板级构建里两者都会自动带上。

一份实现能覆盖多个系列，是因为只用到内核通用的 CMSIS 接口：`DWT`、`CoreDebug`、`SystemCoreClock`、`__get_PRIMASK`。唯一的内核差异是 Cortex-M7 的 DWT 软件锁：

```cpp
#if defined(__CM7_REV)
    DWT->LAR = 0xC5ACCE55UL;
#endif
```

- Cortex-M3/M4 没有 `LAR` 成员且不需要解锁，所以必须用这个守卫。
- Cortex-M33（H5/U5/C5）的 CMSIS `core_cm33.h` 当前没有把 `LAR` 暴露到 `DWT_Type` 里，不能直接照搬 `DWT->LAR`。这些系列要先确认 DWT 是否被锁：如果 `init()` 返回 `Unsupported`，需要按芯片手册用 `0xE0001FB0` 裸写解锁，或确认该系列不需要软件锁。
- Cortex-M33 在 TrustZone 下还要确认 DWT 是否只允许安全域访问。

新增系列时：

1. 在 `include/unimux/pal/platform/stm32/stm32_series.hpp` 加一个 `#elif`。
2. 在 `Unimux/CMakeLists.txt` 的推断链里加对应映射。
3. Cortex-M33（H5/U5）还要确认 TrustZone 是否把 DWT 限制在安全域，必要时放开访问权限。
4. 非 ST 厂商不放这里，另建 `Pal/<vendor>/`，实现同一套 Ports。

## 11. 验证清单

- [ ] `init()` 在时钟配置后调用，`is_ready()` 为真。
- [ ] `now()` 连续调用严格不减，差值在允许误差内。
- [ ] 用示波器或 GPIO 翻转验证 `delay(core::us{1'000})` 误差小于 5%。
- [ ] 跨过一次 7.81 秒回绕，时间仍连续（可用低频调用 + 人工等待验证）。
- [ ] 中断中调用 `now()` 后，任务时间戳不倒退。
- [ ] 调试暂停恢复后，时间跳变符合预期，不会出现负间隔。
