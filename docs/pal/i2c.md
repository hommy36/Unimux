# I2C 主机

7 位地址 I2C 主机：阻塞接口 + DMA 异步接口，读寄存器用一次组合事务完成。

## 1. 接口

```cpp
class I2CPort
{
public:
    [[nodiscard]] virtual bool is_busy() const noexcept;

    virtual core::Status write(std::uint8_t address, const std::uint8_t *data,
                               std::size_t size, core::Duration timeout) noexcept = 0;
    virtual core::Status read(std::uint8_t address, std::uint8_t *data,
                              std::size_t size, core::Duration timeout) noexcept = 0;
    virtual core::Status write_read(std::uint8_t address, const std::uint8_t *tx,
                                    std::size_t tx_size, std::uint8_t *rx,
                                    std::size_t rx_size, core::Duration timeout) noexcept = 0;
    virtual core::Status recover() noexcept = 0;
};
```

- `write` / `read`：单方向事务，带 STOP。
- `write_read`：START + 写 `tx` + repeated START + 读 `rx` + STOP，用于读寄存器。拆成两次独立事务会在中间插入 STOP，部分从机会因此丢失地址指针。
- `recover`：复位控制器状态，清除 HAL 的 BUSY 卡死。
- 地址一律是 7 位，不带读写位；`0x68` 而不是 `0xD0`。

### 1.1 总线原子性与并发

- **原子性**：一次传输（`write` / `read` / `write_read` 中的任意一次）在总线层面是原子的，不会与同总线的其它传输交错。
- **并发由调用方串行化**：同一总线的并发调用由调用方负责串行化，多个设备共用总线时由 Module 层排队。
- **框架不隐式加锁**：隐式加锁会让中断里的调用卡死，而异步完成回调就运行在中断里——回调里再发起同总线的调用就会自锁。所以加锁的责任在调用方，不在框架。
- **冲突时返回 `Busy`**：后端发现总线已被占用时返回 `Busy`，调用方可退避后重试。

## 2. STM32 实现

```cpp
class STM32I2C final : public I2CPort
{
public:
    explicit STM32I2C(I2C_HandleTypeDef &handle) noexcept;                 // HAL1
    STM32I2C(hal_i2c_handle_t &bus, Reinitialize reinitialize) noexcept;    // HAL2
};
```

- 构造函数只保存句柄，不初始化外设；时钟、上拉和引脚由 CubeMX 配置。
- 每个调用先检查：外设非空、地址 `<= 0x7F`、不在中断上下文、没有关中断、总线空闲。
- HAL1 的单次长度是 `uint16_t`，超过 65535 字节时自动分批；HAL2 使用 32 位长度，不再分批。
- `write_read` 的 `tx_size` 只支持 0、1、2：
  - `0`：直接读，相当于 `read`；
  - `1`：8 位寄存器地址；
  - `2`：16 位寄存器地址，按大端组合。
  - 其他长度返回 `InvalidArgument`，不发事务。
- HAL1 的 `recover` 走 `HAL_I2C_DeInit` + `HAL_I2C_Init`；HAL2 使用板级传入的 `Reinitialize` 回调，未提供时返回 `Unsupported`。
- HAL2 用 `last_error_codes` 的 `AF` 位把从机 NACK 映射为 `NotReady`，其余 HAL 失败映射为 `PlatformError`。

### 2.1 异步提交（DMA）

`submit` 就在 `I2CPort` 上，和 `SPIPort` 同一套语义：提交后在回调里通知，不阻塞调用任务；没有 DMA 的后端返回 `Unsupported`。`is_busy()` 报整条总线的占用情况，阻塞事务在跑也算忙。

```cpp
struct I2CRequest
{
    std::uint8_t address{0U};
    const std::uint8_t *tx{nullptr};
    std::size_t tx_size{0U};
    std::uint8_t *rx{nullptr};
    std::size_t rx_size{0U};
};

using I2CCompletion = core::Callback<void(bool in_isr, core::Status status) noexcept>;

core::Status submit(const I2CRequest &request, I2CCompletion done) noexcept;
core::Status abort() noexcept;
bool is_busy() const noexcept;
```

- `in_isr` 由后端现场判定，不硬编码：完成回调通常在中断里触发。
- 签名带 `noexcept`：异常穿过中断边界在裸机是 HardFault，没有兜底。目标必须自身声明 `noexcept`，由 `core::Callback` 构造函数的 `static_assert` 保证，详见 [callback.md](../core/callback.md)。

```cpp
void on_done(void *context, bool in_isr, core::Status status) noexcept
{
    auto *task = static_cast<Task *>(context);
    task->status = status;
    osSemaphoreRelease(task->semaphore);    // 只做通知
}

const std::uint8_t reg = 0x3BU;
std::uint8_t burst[6]{};
i2c1.submit({0x68U, &reg, 1U, burst, sizeof(burst)}, {&on_done, &task});
```

规则：

| 项 | 约定 |
|---|---|
| `tx` 寿命 | 提交时复制到暂存，返回后可释放 |
| `rx` 寿命 | 必须活到回调触发；回调里由暂存拷回 |
| 长度上限 | `tx_size` / `rx_size` 均不超过 `DMA_STAGE_SIZE`（HAL1 128，HAL2 256 字节），超出返回 `InvalidArgument` |
| 子地址 | `tx_size` 为 0、1、2；大于 2 返回 `InvalidArgument` |
| 回调上下文 | 中断；只能置标志、发信号量或写队列 |
| `in_isr` | 由后端现场判定，不硬编码；应用不需要自己判断「我在不在中断里」 |
| 是否可能立即回调 | 不会，`submit` 返回前不回调 |
| **中断里 `submit`** | **允许**；总线上已有事务时返回 `Busy`，由调用方退避 |
| **回调里再次 `submit`** | **允许**（链式提交）；后端保证调用回调前已释放总线状态 |
| 中止 | `abort()` 只发起中止；完成前 `is_busy()` 仍为 true，且不会回调 |

> 前两行的理由和 SPI 一致：`submit` 路径里没有 `HAL_GetTick()` 等待，只有寄存器写入与 `HAL_I2C_Master_*_DMA`（HAL 内部判忙即返回，不自旋）。真正不能在中断里调的是**阻塞**路径——它的超时靠 tick 递增，中断里 SysTick 可能被优先级挡住，tick 冻结后超时永不退出。

- 阻塞接口与异步接口共用同一实例状态，异步事务在途时阻塞接口返回 `Busy`。
- 抢占总线到启动 DMA 这一段（含暂存拷贝与缓存维护）后端持有中断掩码，`abort()` 插不进来。否则 `abort()` 会把状态改成中止并清掉回调，而 `submit()` 随后仍会启动 DMA，留下没人收尾的在途传输。
- 实例上限 4 个；HAL1 的 `HAL_I2C_MasterTxCpltCallback` 等弱回调、HAL2 的 `HAL_I2C_MASTER_*Callback` 由本模块定义，应用侧不能再写同名函数。
- **同一个 HAL 句柄只能包装一次**：第二个实例不注册（拿不到槽位），它的阻塞接口与 `submit` 一律返回 `NotInitialized`，既不会去抢先注册实例的外设，也不会重复注册 HAL 回调。注册表满时同样如此。

## 3. CubeMX 前提

1. I2C 模式选 I2C，速度不超过从机上限（常见传感器 400 kHz）。
2. SCL/SDA 需要上拉，外部或内部均可。
3. 从机地址按 7 位填写，不要预先把读写位算进去。
4. 只用阻塞接口时不需要开 I2C 中断或 DMA；使用 `submit` 时必须为 I2C 配置 TX/RX DMA，并使能 I2C 事件中断，否则 `submit` 返回 `Unsupported`。

## 4. 典型用法

```cpp
platform::I2C i2c1{hi2c1};

// 读 WHO_AM_I（8 位寄存器地址）
std::uint8_t who = 0U;
const std::uint8_t reg = 0x75U;
if (!i2c1.write_read(0x68U, &reg, 1U, &who, 1U, core::ms{10}).is_ok())
{
    // 地址无应答、总线忙或超时
}

// 连续写两个字节:寄存器 0x6B 写 0x00
const std::uint8_t command[] = {0x6BU, 0x00U};
i2c1.write(0x68U, command, sizeof(command), core::ms{10});

// 读 6 字节连续数据
std::uint8_t burst[6]{};
const std::uint8_t start_reg = 0x3BU;
i2c1.write_read(0x68U, &start_reg, 1U, burst, sizeof(burst), core::ms{10});
```

- 多寄存器读取必须用 `write_read`，不要先 `write` 再 `read`。
- 从机要求“写命令后延时再读”的，延时由调用方负责。

## 5. 失败语义

| 情况 | 结果 |
|---|---|
| `size == 0`、数据指针为空 | `InvalidArgument` |
| 地址大于 `0x7F` | `InvalidArgument` |
| 中断上下文或关中断状态调用 | `InvalidContext` |
| 总线忙 | `Busy` |
| 从机 NACK | `NotReady` |
| 超过 `timeout` | `Timeout` |
| `write_read` 子地址超过 2 字节 | `InvalidArgument`，不发事务 |
| 传输中途失败 | `PlatformError`，`detail` 为 HAL 错误码 |
| `submit` 长度超过暂存区或未配置 DMA | `InvalidArgument` / `Unsupported` |
| `submit` 时已有事务在途 | `Busy` |
| `abort` 被 HAL 拒绝 | `PlatformError`，事务仍在途，可重试或等超时 |

`timeout` 直接透传给 HAL，`0` 表示只尝试一次。

## 6. 总线卡死与恢复

BUSY 不清零有两类原因：

- 控制器状态机残留：上一次事务被中断或超时打断。`recover()` 的 DeInit/Init 可以清掉。
- 从机持续拉低 SDA：需要把 SCL 切成 GPIO 手动打 9 个时钟再发 STOP。这依赖具体引脚，属于板级代码，库不提供。物理恢复完成后，再调用一次 `recover()` 让外设重新就绪。

`recover()` 只能在任务上下文、确认没有在途事务时调用。

## 7. 验证清单

- 读 `WHO_AM_I` 与器件手册一致。
- 连续读 1000 次寄存器，不出现假 BUSY 或偶发 NACK。
- 拔掉从机后 `write` / `read` 在超时内返回 `NotReady` 或 `PlatformError`，`recover()` 后接回设备能继续通信。
- `submit` 读到的数据与阻塞读取一致，回调里的 `Status` 正确。
- 连续 100 次 `submit` 不丢回调，`is_busy()` 在完成前为真。
- 在途 `abort()` 后 `is_busy()` 最终变 `false`，且不触发完成回调。
- 逻辑分析仪确认异步读寄存器同样是 repeated START。
- 中断里调用返回 `InvalidContext`，不卡死。
