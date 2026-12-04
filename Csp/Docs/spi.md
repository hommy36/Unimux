# 同步 SPI 总线

## 1. 职责

一次调用完成一次 SPI 事务：按需拉低片选，收发字节，再拉高片选。

- `tx` 非空、`rx` 非空：全双工。
- `tx` 非空、`rx` 为空：只发送。
- `tx` 为空、`rx` 非空：只接收，发送阶段填 `0xFF`。
- `cs` 为 `NO_CS`：不控制片选，由调用方自己用 `Gpio` 拉低和拉高。

不负责：多设备仲裁、寄存器语义、DMA 生命周期。

## 2. 契约

```cpp
struct SpiRequest
{
    Pin cs{NO_CS};
    const std::uint8_t *tx{nullptr};
    std::uint8_t *rx{nullptr};
    std::size_t size{0};
};

bool transfer(const SpiRequest &request, std::uint32_t timeout_ms) noexcept;
```

| 情况 | 结果 |
|---|---|
| `size == 0` | 返回 `true`，不碰片选 |
| `tx` 和 `rx` 都为空 | 返回 `false` |
| `cs` 编码非法 | 返回 `false`，不拉片选 |
| 帧宽不是 8 bit | 返回 `false` |
| 在中断或关中断状态调用 | 返回 `false` |
| HAL 返回错误或超时 | 返回 `false`，片选已经恢复高电平 |

`timeout_ms` 是整次事务中每次 HAL 调用的超时，`0` 表示不等待。

## 3. 用法

```cpp
#include "Platform/platform.hpp"
#include "User_File/pins.hpp"

platform::Spi spi1{hspi1};

void read_imu(std::uint8_t *out, std::size_t size)
{
    std::uint8_t command[2] = {0x80U | 0x3FU, 0x00U};
    SpiRequest request{pins::imu_cs, command, out, 2};
    spi1.transfer(request, 10);    // 片选自动拉低、发送、接收、拉高
}
```

只发送：

```cpp
SpiRequest request{pins::imu_cs, buffer, nullptr, length};
spi1.transfer(request, 10);
```

不控制片选（多设备共用总线时由上层统一处理）：

```cpp
SpiRequest request{NO_CS, tx, rx, length};
```

## 4. 后端选择

同步接口只有一种搬运方式：HAL 轮询，返回 `core::Ok` 时数据已经收完。需要 DMA 就用异步接口：

```cpp
platform::Spi spi{hspi1};                                // 同步,CPU 搬运
spi.write(cs, data, core::ms{5});                        // 阻塞到收完
spi.submit({cs, {&segment, 1U}}, [](core::Status status) { /* DMA 完成 */ });   // 异步,DMA 搬运
```

| 项 | 同步接口 | 异步 `submit` |
|---|---|---|
| 单次长度 | 不限（内部按 65535 分块） | ≤ 352 字节 |
| 依赖 | 无 | `hdmatx`、`hdmarx` 已配置 |
| 等待方式 | HAL 轮询 | 完成回调或 `__WFI()` |

DMA 模式的前提：

- CubeMX 里为该 SPI 勾选 TX/RX DMA，Normal 模式、Byte 对齐、内存地址自增。
- DMA 中断已使能。
- `submit` 之外不需要额外操作，完成后自动拉高片选、拷回 `rx`、清除忙状态。

超过 352 字节的请求请继续用 `polling`，或者拆成多次事务。

### 异步提交（DMA）

`Stm32Spi` 同时实现 `SpiAsync`，阻塞接口就是“提交 + 等待”的包装，底层只有一份 DMA 逻辑：

```cpp
core::Status submit(const SpiRequest &request, SpiCompletion done) noexcept;   // SpiCompletion = core::Callback<void(core::Status)>
core::Status abort() noexcept;
bool is_busy() const noexcept;
```

```cpp
void on_done(void *context, core::Status status)
{
    auto *task = static_cast<Task *>(context);
    task->status = status;
    osSemaphoreRelease(task->semaphore);    // 只做通知
}

spi.submit({pins::imu_cs, command, rx_buffer, 8}, {&on_done, &task});
```

规则：

| 项 | 约定 |
|---|---|
| `tx` 寿命 | 提交时已复制到暂存，返回后可释放 |
| `rx` 寿命 | 必须活到回调触发 |
| 回调上下文 | DMA 完成中断，只能置标志/发信号量/写队列 |
| 回调里再次 `submit` | 不允许，转交任务处理 |
| 超时 | 接口不提供，任务侧用 `is_busy()` + 时间戳判断后调 `abort()` |
| `polling` 后端 | `submit` 返回 `false` |

错误语义：

| 情况 | `submit` | 回调 |
|---|---|---|
| 参数非法、忙、长度超限 | `false` | 不调用 |
| HAL 启动失败 | `false`，片选恢复 | 不调用 |
| 传输完成 | `true` | `ok = true` |
| 传输错误 | `true` | `ok = false` |
| 被 `abort` 中止 | 已返回 `true` | 不调用 |

`abort` 只能在任务上下文调用，中止后不回调；调用方需要自己记录“这次事务没有结果”。

## 5. 实现细节

- 片选用 RAII 守卫，任何返回路径都会恢复高电平。
- `HAL_SPI_TransmitReceive` / `HAL_SPI_Transmit` 的 `Size` 是 `uint16_t`，超过时分批，片选期间不断开。
- 只接收时用 32 字节 `0xFF` 填充缓冲分块发送，不分配内存。
- `Stm32Spi` 持有 `SPI_HandleTypeDef&`，`MX_SPIx_Init()` 和片选引脚的输出配置必须在调用前完成。
- `NO_CS` 为 `0xFFFF`，合法引脚是 `0x0000` 到 `0x0A0F`，不会冲突。

## 6. 并发

- 同一条总线同一时刻只允许一个调用者，多个设备共用总线时由 Module 层串行化。
- 阻塞调用耗时与字节数和分频有关，不要在中断里做。

## 7. 验证清单

- [ ] MOSI 接 MISO 回环，`transfer` 收到的数据与发送一致。
- [ ] 只发送和只接收两种形态都正确。
- [ ] 片选在整次事务期间保持低电平，结束后回到高电平。
- [ ] 失败路径（空指针、非法片选、HAL 错误）片选也能恢复。
- [ ] `size == 0` 不产生任何总线动作。
