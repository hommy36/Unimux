# SPI 总线

一次调用完成一次 SPI 事务：按需拉低片选，按段收发字节，再拉高片选。

- 每个段 `tx_size` 与 `rx_size` 可以不同，时钟数取较大值；短的一侧补 `0xFF` 或丢弃多余接收。
- `cs` 为 `nullptr`：不控制片选，由调用方自己用 `GPIO` 拉低和拉高。
- 多个段在同一个片选窗口内连续执行。

不负责：多设备仲裁、寄存器语义、DMA 生命周期。

## 1. 契约

```cpp
struct SPISegment
{
    const std::uint8_t *tx{nullptr};
    std::size_t tx_size{0};
    std::uint8_t *rx{nullptr};
    std::size_t rx_size{0};
};

struct SPIRequest
{
    const CSPin *cs{nullptr};
    std::span<const SPISegment> segments;
};

class SPIPort
{
public:
    [[nodiscard]] virtual bool is_busy() const noexcept;

    [[nodiscard]] core::Status write(const CSPin *cs, std::span<const std::uint8_t> data,
                                     core::Duration timeout) noexcept;
    [[nodiscard]] core::Status read(const CSPin *cs, std::span<std::uint8_t> out,
                                    core::Duration timeout) noexcept;
    [[nodiscard]] core::Status write_read(const CSPin *cs, std::span<const std::uint8_t> tx,
                                          std::span<std::uint8_t> rx,
                                          core::Duration timeout) noexcept;

protected:
    virtual core::Status transfer(const SPIRequest &request,
                                   core::Duration timeout) noexcept = 0;
};
```

`transfer` 是 **protected**：它是实现类的覆写点，不是调用方的入口。上面的 `write` / `read` / `write_read` 是调用方该用的接口，**实现类不要把 `transfer` 重新暴露成 public**。

同步接口里拿不到多段请求：`write` / `read` / `write_read` 各只做一段。需要一次发多段，由实现类自己在 `transfer` 里拼 `SPIRequest`（`submit` 目前只支持 1 段，见 §3）。

下面的失败语义表描述的是 `transfer` 这一层的失败。

| 情况 | 结果 |
|---|---|
| `segments` 为空，或某段两个方向都为 0 | `InvalidArgument` |
| 长度非零但缓冲为空 | `InvalidArgument` |
| `cs` 编码非法 | `InvalidArgument`，不拉片选 |
| 帧宽不是 8 bit / 外设未初始化 | `NotInitialized` |
| 在中断或关中断状态调用 | `InvalidContext` |
| 总线已被异步事务占用 | `Busy` |
| HAL 返回错误或超时 | `PlatformError`，`detail` 为 HAL 返回码，片选已经恢复高电平 |

`timeout` 是每次 HAL 调用的超时，`0` 表示不等待。

## 2. 用法

调用方用公开的 `write` / `read` / `write_read`，不直接调 `transfer`。

```cpp
#include "unimux/pal/platform/platform.hpp"

platform::SPI spi1{hspi1, gpio};

void read_imu(std::uint8_t *out, std::size_t size)
{
    std::uint8_t command[2] = {0x80U | 0x3FU, 0x00U};
    const std::span<const std::uint8_t> tx{command};
    const std::span<std::uint8_t> rx{out, size};
    // 片选自动拉低、收发、拉高
    (void)spi1.write_read(pins::imu_cs, tx, rx, core::ms{10});
}
```

只发送：

```cpp
(void)spi1.write(pins::imu_cs, std::span<const std::uint8_t>{tx, tx_size}, core::ms{10});
```

只接收：

```cpp
(void)spi1.read(&imu_cs, std::span<std::uint8_t>{rx, rx_size}, core::ms{10});
```

不控制片选（多设备共用总线时由上层统一处理）：

```cpp
(void)spi1.write_read(nullptr, tx, rx, core::ms{10});
```

`write_read` 的 `rx` 长度不能小于 `tx`，否则返回 `InvalidArgument`。

## 3. 异步传输（DMA）

`submit` 与同步方法在**同一个 `SPIPort` 上**：提交后立即返回，完成时回调。没有 DMA 的后端沿用默认实现，直接返回 `Unsupported`，设备不需要探测能力。

同步与异步共用一台状态机，所以同一条总线上二者互斥；`is_busy()` 报的是**整条总线**的占用情况（阻塞事务在跑也算忙），不是「异步在跑」。

```cpp
core::Status submit(const SPIRequest &request, SPICompletion callback) noexcept;
core::Status abort() noexcept;
bool is_busy() const noexcept;
```

`SPICompletion = core::Callback<void(bool in_isr, core::Status) noexcept>`。

- `in_isr` 由后端现场判定，不硬编码：完成回调通常在 DMA 中断里触发，但由后端自己判断当前上下文。
- 签名带 `noexcept`：异常穿过中断边界在裸机是 HardFault，没有兜底。目标必须自身声明 `noexcept`，由 `core::Callback` 构造函数的 `static_assert` 保证，详见 [callback.md](../core/callback.md)。

| 项 | 同步接口 | 异步 `submit` |
|---|---|---|
| 段数 | 任意 | 只支持 1 段 |
| 单次长度 | 不限（内部按 32 字节/`0xFFFF` 分块） | ≤ `DMA_STAGE_SIZE`（HAL1 256，HAL2 352 字节） |
| 依赖 | 无 | TX/RX DMA 已配置 |
| 等待方式 | HAL 轮询 | 完成回调或 `__WFI()` |

规则：

| 项 | 约定 |
|---|---|
| `tx` 寿命 | 提交时复制到暂存，返回后可释放 |
| `rx` 寿命 | 必须活到回调触发 |
| 回调上下文 | 通常是 DMA 完成中断；只能置标志/发信号量/写队列 |
| **中断里 `submit`** | **允许**。「数据就绪中断直接发起 DMA」是支持的用法，后端不得以「上下文不允许」为由拒绝 |
| **回调里再次 `submit`** | **允许**（链式提交）。后端保证调用回调前已释放总线状态，所以下一次 `claim()` 会成功 |
| 超时 | 接口不提供，任务侧用 `is_busy()` + 时间戳判断后调 `abort()` |
| 多段请求 | 返回 `Unsupported` |

> 前两行的理由：`submit` 的整条路径里没有 `HAL_GetTick()` 等待，只有寄存器写入和 `HAL_SPI_TransmitReceive_DMA`（HAL 内部判忙即返回，不自旋）。真正不能在中断里调的是**阻塞**路径（`transfer`），因为它的超时靠 tick 递增，而中断里 SysTick 可能被优先级挡住、tick 冻结后超时永不退出。

错误语义：

| 情况 | `submit` | 回调 |
|---|---|---|
| 参数非法、长度超限、多段 | `InvalidArgument` / `Unsupported` | 不调用 |
| 总线上已有事务 | `Busy`，调用方退避重试 | 不调用 |
| HAL 外设被其它路径占着（`HAL_BUSY`） | `Busy`，片选恢复 | 不调用 |
| HAL 启动失败（其余） | `PlatformError`，片选恢复 | 不调用 |
| 传输完成 | `Ok` | `core::Ok` |
| 传输错误 | `Ok` | `PlatformError` |
| 被 `abort` 中止 | 已返回 `Ok` | 不调用 |

`abort` 只能在任务上下文调用，中止后不回调；调用方需要自己记录“这次事务没有结果”。

抢占总线到启动 DMA 这一段（含暂存拷贝与缓存维护）后端持有中断掩码，`abort()` 插不进来。否则 `abort()` 会把状态改成中止并清掉回调，而 `submit()` 随后仍会拉低片选并启动 DMA，留下没人收尾的在途传输——片选停在低电平，总线永久占用。

## 4. 实现细节

- 片选用 RAII 守卫，任何返回路径都会恢复高电平。
- 同步传输按段的实际收发长度分块：整段可直接交给 HAL 时用大块，跨缓冲边界时限制在 32 字节，避免越界。
- 只接收时用 32 字节 `0xFF` 填充缓冲分块发送，不分配内存。
- HAL1 的 `HAL_SPI_TransmitReceive` 长度参数是 `uint16_t`，超过时分块；HAL2 是 `uint32_t`，仍沿用同样的分块边界。
- HAL2 的异步回调通过 `USE_HAL_SPI_REGISTER_CALLBACKS` 注册；未开启时由驱动定义 `HAL_SPI_TxRxCpltCallback` / `HAL_SPI_ErrorCallback` 弱回调。
- 片选是 `CSPin` 对象（GPIO + Pin + 极性），`nullptr` 表示本次事务不控制片选；不再借 `Pin` 的数值空间表达「无片选」，所以不存在哨兵值与合法引脚冲突的问题。

## 5. 总线原子性与并发

- **原子性**：一次 transfer 在总线层面是原子的，不会与同总线的其它传输交错。同一片选窗口内的多个段连续执行，中间不会被别的传输插进来。
- **并发由调用方串行化**：同一总线的并发调用由调用方负责串行化，多个设备共用总线时由 Module 层排队。
- **框架不隐式加锁**：隐式加锁会让中断里的调用卡死，而异步完成回调就运行在中断里——回调里再发起同总线的调用就会自锁。所以加锁的责任在调用方，不在框架。
- **冲突时返回 `Busy`**：后端发现总线已被占用时返回 `Busy`，调用方可退避后重试。
- **同一个 HAL 句柄只能包装一次**：第二个实例不注册（拿不到槽位），它的同步接口与 `submit` 一律返回 `NotInitialized`，既不会去抢先注册实例的外设，也不会重复注册 HAL 回调。注册表满时同样如此。
- 阻塞调用耗时与字节数和分频有关，不要在中断里做。

## 6. 验证清单

- [ ] MOSI 接 MISO 回环，`transfer` 收到的数据与发送一致。
- [ ] 只发送、只接收和长短不等的段都正确。
- [ ] 片选在整次事务期间保持低电平，结束后回到高电平。
- [ ] 失败路径（空指针、非法片选、HAL 错误）片选也能恢复。
- [ ] `segments` 为空不产生任何总线动作。
- [ ] 异步 `submit` 完成后 `rx` 数据正确，`abort` 后 `is_busy()` 最终为 `false`。
