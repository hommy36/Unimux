# status.hpp

一次函数调用的结果：出了什么错、谁报的、细节是什么。

## StatusCode

错误种类，`enum class`，底层类型 `std::uint8_t`。

| 值 | 数值 | 含义 | 典型场景 |
|---|---|---|---|
| `ok` | 0 | 成功 | 无 |
| `invalid_argument` | 1 | 参数本身非法 | 空指针、长度为 0、`dt == 0`、NaN |
| `out_of_range` | 2 | 参数合法但超出允许范围 | 要求 10000 rpm，电机上限 8000 |
| `not_initialized` | 3 | 尚未调用初始化 | 没 bind 端口就读寄存器 |
| `not_ready` | 4 | 硬件还没就绪，稍后重试可能成功 | IMU 上电稳定中 |
| `busy` | 5 | 上一次操作未结束，本次被拒 | SPI 事务在途、发送队列满 |
| `timeout` | 6 | 等待超时 | 等 CAN 应答、等 DMA 完成 |
| `platform_err` | 7 | 底层传输或硬件错误 | HAL 返回 `HAL_ERROR`、CAN NACK |
| `checksum_err` | 8 | 数据校验不通过 | CRC 不匹配、帧结构非法 |
| `overflow` | 9 | 容量或数值装不下 | 队列满、帧长超过 buffer |
| `unsupported` | 10 | 该型号或配置没有这个能力 | 某电机没有位置环 |
| `unknown` | 11 | 未分类 | 迁移期临时使用 |

`ok` 固定为 0，所以结构体清零后就是成功。

容易混的四组：

- `invalid_argument` 与 `out_of_range`：值本身不合法，还是值合法但太大
- `not_initialized` 与 `not_ready`：没调用过初始化，还是调了但硬件没好
- `busy` 与 `timeout`：立刻失败，还是等过之后失败
- `platform_err` 与 `checksum_err`：字节没送出去，还是送到了但内容坏了

## Source

错误由哪一层报出。取值与分层一一对应：

```cpp
enum class Source : std::uint8_t {
    none = 0, core, algorithm, csp, device, module, system, app,
};
```

`none` 表示未指定，`Ok` 常量用它。同一个 `timeout` 可能来自 csp 的总线应答，也可能来自 Device 的设备应答，`source` 用来区分。

## Status

```cpp
struct Status {
    StatusCode code{StatusCode::Ok};
    Source source{Source::None};
    std::uint8_t detail{0};
};
```

`code` 是错误种类；`source` 是报告者；`detail` 是 8 位自由字段，由具体驱动定义含义，Core 不做全局约定。当前约定：

| 返回方 | `detail` 含义 |
|---|---|
| `stm32_fdcan` / `stm32_bxcan` | HAL 返回码：1 `HAL_ERROR`、2 `HAL_BUSY`、3 `HAL_TIMEOUT` |
| `stm32_usb_cdc`（Hal1） | 失败阶段：1 设置发送缓冲、2 启动发送 |
| `stm32_usb_cdc`（Hal2） | USBX 状态码 |
| `mcp25625` | 失败步骤：1 读状态、2 写缓冲、3 写控制、4 请求发送 |

| 成员函数 | 说明 |
|---|---|
| `is_ok()` | `code == StatusCode::Ok` |
| `operator bool()` | 显式转换，允许 `if (s)`、`if (!s)` |
| `operator==` | 逐字段比较（默认生成），`!=` 由 C++20 自动补 |

3 字节，可平凡复制，可以按值传递。

注意 `operator==` 会比较 `detail`。测试里只想判种类时写 `s.code == StatusCode::Timeout`，不要写 `s == Status{StatusCode::Timeout}`。

## Ok

```cpp
inline constexpr Status Ok{};
```

成功常量，放在只读区。`return Ok;` 与 `return Status{};` 等价，前者更能说明意图。

## 示例

```cpp
Status init()
{
    if (!config_valid()) {
        return Status{StatusCode::InvalidArgument, Source::Device};
    }
    if (!spi_ready()) {
        return Status{StatusCode::NotInitialized, Source::csp};
    }
    return Ok;
}
```

调用方：

```cpp
Status s = init();
if (!s) {
    // s.code、s.source、s.detail 都可用
}
```

## 边界

`Status` 只描述一次调用的结果，不承担日志、重试或状态机。需要"某时刻发生过什么"的诊断记录时，另外定义结构，不要往 `detail` 里塞时间。

可预期的运行时失败用 `Status` 返回；代码写错（越界、用未初始化对象、失败结果取值）用断言处理，见 [assert.md](assert.md)。
