# status.hpp

一次函数调用的结果：出了什么错、谁报的、细节是什么。

## StatusCode

错误种类，`enum class`，底层类型 `std::uint8_t`。

| 值 | 数值 | 含义 | 典型场景 |
|---|---|---|---|
| `Ok` | 0 | 成功 | 无 |
| `InvalidArgument` | 1 | 参数本身非法 | 空指针、长度为 0、`dt == 0`、NaN |
| `OutOfRange` | 2 | 参数合法但超出允许范围 | 要求 10000 rpm，电机上限 8000 |
| `NotInitialized` | 3 | 尚未调用初始化 | 没 bind 端口就读寄存器 |
| `NotReady` | 4 | 硬件还没就绪，稍后重试可能成功 | IMU 上电稳定中、轮询暂无数据 |
| `InvalidContext` | 5 | 当前上下文不允许该操作 | 中断里调阻塞接口 |
| `Busy` | 6 | 上一次操作未结束，本次被拒 | SPI 事务在途、发送队列满 |
| `Timeout` | 7 | 等待超时 | 等 CAN 应答、等 DMA 完成 |
| `PlatformError` | 8 | 底层传输或硬件错误 | HAL 返回 `HAL_ERROR`、CAN NACK |
| `ChecksumError` | 9 | 数据校验不通过 | CRC 不匹配、帧结构非法 |
| `Overflow` | 10 | 容量或数值装不下 | 队列满、帧长超过 buffer |
| `Unsupported` | 11 | 该型号或配置没有这个能力 | 某电机没有位置环 |
| `Unknown` | 12 | 未分类 | 迁移期临时使用 |

`Ok` 固定为 0，所以结构体清零后就是成功。

容易混的四组：

- `InvalidArgument` 与 `OutOfRange`：值本身不合法，还是值合法但太大
- `NotInitialized` 与 `NotReady`：没调用过初始化，还是调了但硬件没好
- `Busy` 与 `Timeout`：立刻失败，还是等过之后失败
- `PlatformError` 与 `ChecksumError`：字节没送出去，还是送到了但内容坏了

## Source

错误由哪一层报出。取值与分层一一对应：

```cpp
enum class Source : std::uint8_t {
    None = 0, Core, Algorithm, Pal, Device, Module, System, App,
};
```

`None` 表示未指定，`Ok` 常量用它。同一个 `Timeout` 可能来自 Pal 的总线应答，也可能来自 Device 的设备应答，`source` 用来区分。

## Status

```cpp
struct Status {
    StatusCode code{StatusCode::Ok};
    Source source{Source::None};
    std::uint16_t detail{0};
};
```

`code` 是错误种类；`source` 是报告者；`detail` 是 16 位自由字段，含义由返回方定义。**新增返回方时必须在下表登记一行**，否则调用方无从解释这个值；只在单个驱动内部用、不跨出模块的步骤码可以不登记。

| 返回方 | `detail` 含义 | 取值范围 |
|---|---|---|
| Pal 后端 `stm32_fdcan` / `stm32_bxcan` / `stm32_uart` / `stm32_spi` / `stm32_i2c` / `stm32_pwm` / `stm32_flash` / `stm32_adc` | HAL / HAL2 状态码原值（`HAL_StatusTypeDef`：1 `HAL_ERROR`、2 `HAL_BUSY`、3 `HAL_TIMEOUT`） | 小枚举，≤ `0x0F` |
| `stm32_adc`（`Timeout` / `PlatformError`） | 出错的 rank 序号 | 1–16 |
| `stm32_usb_cdc`（Hal1） | 失败阶段：`0x01` 设置发送缓冲、`0x02` 启动发送 | `0x01`–`0x02` |
| `stm32_usb_cdc`（Hal2） | USBX 状态码原值 | USBX 定义域 |
| `bmi088` | 失败步骤：`0x01` 初始化加速度计、`0x02` 初始化陀螺、`0x03` 读加速度计、`0x04` 读陀螺 | `0x01`–`0x04` |
| `icm45686` | 失败步骤：`0x01` WHO_AM_I、`0x02` 复位、`0x03` 配置、`0x04` 间接寄存器、`0x05` 电源、`0x06` 读数据 | `0x01`–`0x06` |
| `mcp25625` | 收发步骤：`0x01` 读状态、`0x02` 写发送缓冲、`0x03` 写 TXB0CTRL、`0x04` 请求发送、`0x05` 读接收缓冲、`0x06` 清接收标志；初始化步骤：`0x10` 复位、`0x11` 切模式、`0x12` 写位时序、`0x13` 清滤波与屏蔽、`0x14` 写接收与总线控制 | `0x01`–`0x06`、`0x10`–`0x14` |

步骤码从 `0x01` 起连续编号，同一个驱动内部不复用；初始化与运行期分段（`mcp25625` 用 `0x10` 以上）便于日志里一眼区分。

HAL 的状态码是 32 位，塞进 16 位的 `detail` 时后端只取低 8 位（`ErrorCode & 0xFFU`）。这是有意的显式截断：`HAL_StatusTypeDef` 是 ≤ `0x0F` 的小枚举，高位永远为 0，写 `& 0xFFU` 是为了让截断意图在代码里可见，不是防御性代码。

| 成员函数 | 说明 |
|---|---|
| `is_ok()` | `code == StatusCode::Ok` |
| `operator bool()` | 显式转换，允许 `if (s)`、`if (!s)` |
| `operator==` | 逐字段比较（默认生成），`!=` 由 C++20 自动补 |

4 字节（`code` + `source` 各 1 字节、`detail` 2 字节，无填充），可平凡复制，可以按值传递。`Result<T>` 里对 `alignof(T) >= 4` 的 payload 尺寸不变——3 字节的 `Status` 本来就要补一个字节到 4 字节边界；只有 `Result<bool>` / `Result<std::uint8_t>` 这类小 payload 会从 4 字节变成 6 字节。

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
        return Status{StatusCode::NotInitialized, Source::pal};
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
