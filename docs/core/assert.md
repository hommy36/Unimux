# assert.hpp

处理"代码写错了"的情况：越界、用未初始化对象、在失败结果上取值。

## assert_fail

```cpp
[[noreturn]] void unimux::core::assert_fail(const char *expr, const char *file, std::uint32_t line);
```

三个参数只用于定位：出错的表达式文本、源文件名、行号。函数承诺不返回。

默认实现在 `core/assert.cpp`：

```cpp
UNIMUX_ASSERT_WEAK void unimux::core::assert_fail(...)
{
    std::abort();
}
```

`UNIMUX_ASSERT_WEAK` 在 GCC/Clang 上展开为 `__attribute__((weak))`，其他工具链上为空。属性同时写在声明和定义两侧，固件才能用同名强符号覆盖它。

`std::abort()` 在板上通常停在 `HardFault_Handler` 或 newlib 的 `_exit` 死循环里。中断仍在运行，电机继续输出最后一次占空比。它是"这个执行流不再继续"，不是"整车安全停下"。

## UNIMUX_ASSERT

```cpp
#define UNIMUX_ASSERT(expr) \
    ((expr) ? (void)0 : ::unimux::core::assert_fail(#expr, __FILE__, static_cast<std::uint32_t>(__LINE__)))
```

放在头文件里，始终生效，没有关闭开关。条件为真时只做一次比较和跳转；条件为假时把表达式文本和位置传给 `assert_fail`。

关闭开关被刻意去掉：机器人上"契约破坏后继续运行"比停机危险。需要节省 Flash 时，做法是减少断言数量，不是关掉断言。

## 覆盖默认实现

弱符号允许固件定义同名函数替换：

```cpp
void unimux::core::assert_fail(const char *expr, const char *file, std::uint32_t line)
{
    __disable_irq();
    led_set(Red);
    while (true) {
    }
}
```

覆盖后可以做关断输出、记录错误码、软复位。弱符号是 GCC/Clang 扩展，主机测试改用 `Tests/Support/assert_stub.cpp`（不链接 `unimux_core` 的目标）与 `Tests/Support/assert_stub_linked.cpp`（链接 `unimux_core` 的目标）。

## 数据异常不是契约破坏

断言只处理"代码写错"。时间戳、`dt`、传感器读数这类运行时输入可能真的异常，此时应该降级而不是停机：

| 输入 | 行为 |
|---|---|
| `dt` 非有限或 ≤ 0 | 这一拍不推进，返回上一拍输出或 `false` |
| 传感器样本非有限 | 拒绝该样本，保留上次有效值 |
| 队列满 | 覆盖最旧或拒绝写入，并计数 |

```cpp
// Algorithm 里按数据异常处理,不写断言
float update(float input, float dt)
{
    if (!(std::isfinite(dt) && dt > 0.0f)) {
        return value_;      // 保持上一拍
    }
    ...
}
```

当前遵循这条的：`FirstOrderLowPass` / `FirstOrderHighPass` 的 `update`、`AccelGate::update`、`Mahony::update`、`FadeStatistics::update`。时间源是否可信由调用方判断（`core::is_stale`、`SampleService` 的周期检查）。

## 什么时候用

| 场景 | 用断言 | 用 Status |
|---|---|---|
| 数组下标越界 | 是 | 否 |
| 空指针或未绑定的端口 | 是 | 否 |
| 失败结果上调用 `value()` | 是 | 否 |
| 设备没在线 | 否 | 是 |
| CAN 没有应答 | 否 | 是 |
| 收到 CRC 错误的帧 | 否 | 是 |

判断标准：如果这个分支在正常运行中可能出现，用 `Status` 或降级处理；如果它只能说明代码有 bug，用断言。

## 热路径

每个断言点会把表达式文本和文件名放进 Flash，30 到 50 字节，还多一次比较。1 kHz 的控制循环里不要逐次断言，在初始化或配置阶段检查一次。

```cpp
Status configure(const Config &cfg)
{
    UNIMUX_ASSERT(cfg.motor_count <= kMaxMotors);   // 配置期一次
    ...
}

void update()          // 运行期不再检查
{
    ...
}
```

## 中断上下文

`assert_fail` 默认会调用 `abort()`，它本身不分配内存，可以在中断里执行。实际行为取决于覆盖实现：如果覆盖里打串口日志，需要确认日志函数可重入。
