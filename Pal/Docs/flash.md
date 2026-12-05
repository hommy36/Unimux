# flash.hpp

内部 Flash 的擦除、编程和读回。面向参数区、校准数据这类小块持久化。

## 1. 接口

```cpp
struct EraseUnit
{
    std::uint32_t start{0};
    std::size_t size{0};
    [[nodiscard]] constexpr bool is_valid() const noexcept { return size != 0U; }
};

class FlashPort
{
public:
    virtual core::Status erase(std::uint32_t address, std::size_t size) noexcept = 0;
    virtual core::Status write(std::uint32_t address, const std::uint8_t *data,
                               std::size_t size) noexcept = 0;
    virtual core::Status read(std::uint32_t address, std::uint8_t *data,
                              std::size_t size) const noexcept = 0;

    [[nodiscard]] virtual core::Result<EraseUnit> erase_unit_at(std::uint32_t address) const noexcept = 0;
    [[nodiscard]] virtual std::size_t write_unit() const noexcept = 0;
};
```

- `address` 是绝对地址,和指针访问一致,不做“分区编号”抽象。
- `erase_unit_at`:查询覆盖某个地址的擦除单元,成功时带回区间而不是大小。F4 的 16/64/128 KB 混排扇区、外置 NOR 的 boot block 布局都只有区间能表达;外置 Flash 的几何甚至是运行时从 SFDP 读出来的,常量接口无从描述。地址不用对齐,落在线内任意位置都返回同一个单元;地址越界返回 `OutOfRange`。
- `erase`:擦除覆盖区间 `[address, address + size)` 的所有单元,`address` 必须是单元起点。
- `write`:只做编程,不会自动擦除;写入前必须保证目标已是 `0xFF`。
- `read`:直接内存读取,不做校验。
- `write_unit`:最小编程单位。这个值是一颗芯片一个常数,不随地址变化,所以不加地址参数。

## 2. STM32 实现

```cpp
class STM32Flash final : public FlashPort
{
public:
    STM32Flash(std::uint32_t region_start, std::size_t region_size) noexcept;
};
```

- 构造时传入数据区区间,实现只在这段区间内擦写。这样扇区 0(向量表)天然写不进去,也省掉了“地址是不是落在本芯片容量内”的判断。
- 写时先把数据复制到按编程单位对齐的栈缓冲,HAL 要求源地址对齐,调用方无需关心。
- 每次擦写都 `HAL_FLASH_Unlock` / `HAL_FLASH_Lock`,失败也保证重新上锁。
- 双 Bank 器件一次只擦一个 Bank,跨 Bank 区间返回 `OutOfRange`,请拆成两次调用。

### 各系列布局

| 系列 | 擦除方式 | 单元大小 | 编程单位 |
|---|---|---|---|
| H7 | 扇区 | 128 KB 均匀 | 32 字节(flash word) |
| F2/F4 | 扇区 | 16 KB ×4 + 64 KB + 128 KB ×7,混排 | 4 字节(word) |
| F1 | 页 | `FLASH_PAGE_SIZE`(1/2 KB)均匀 | 2 字节(half word) |
| G4/L4 | 页 | `FLASH_PAGE_SIZE`(2 KB)均匀 | 8 字节(double word) |

F2/F4 的扇区索引不能靠除法算,`stm32_flash.cpp` 里用一张 12 项的表描述偏移、大小和 HAL 扇区号,查找是线性扫表,12 项的开销可以忽略。

### 扩展一个系列

`stm32_flash.cpp` 顶部的几何块里加一段分支,给出四个常量即可,`locate()` 和 `erase()` 不用改:

```cpp
#elif defined(UNIMUX_STM32_XX)
constexpr std::uint32_t PROGRAM_TYPE = FLASH_TYPEPROGRAM_...;   // HAL 编程原语
constexpr std::size_t PROGRAM_SIZE = ...;                       // 编程单位字节数
constexpr std::size_t UNIT_SIZE = FLASH_PAGE_SIZE;              // 均匀布局的单元大小
```

- 单元大小不均匀的系列参照 F4 分支,把表填进去。
- 擦除结构体字段不同的系列(F1 用 `PageAddress`,G4/L4 用 `Page`)在 `erase()` 里对应分支改。
- 未适配的系列会命中 `#error`,不会被静默当成某个已知系列跑错。

## 3. 约束

1. **绝不能擦写正在执行的固件区域**,链接脚本里给数据区留出独立扇区。
2. 擦除以扇区为单位,擦一个字节也会清掉整个扇区,应用应先读出来再合并写回。
3. H7 擦写期间从 Flash 取指会停,实时任务需要评估这段阻塞时间(扇区擦除几十毫秒)。
4. 不要在中断或关中断状态调用;HAL 依靠 SysTick 判断超时。
5. 掉电边界:编程到一半掉电,该 flash word 内容不可信,需要应用层校验(CRC/双备份)。

## 4. 典型用法

```cpp
constexpr std::uint32_t PARAM_ADDRESS = 0x08060000U;    // 链接脚本预留(示例取 H7 1 MB 的最后一个扇区)
platform::Flash flash{PARAM_ADDRESS, 128U * 1024U};

const auto unit_result = flash.erase_unit_at(PARAM_ADDRESS);
if (!unit_result.is_ok())
{
    // 地址不在数据区内,状态是 OutOfRange
}
const pal::EraseUnit unit = unit_result.value();

std::uint8_t buffer[32]{};                             // 按 write_unit() 取整
std::memcpy(buffer, &params, sizeof(params));

if (flash.erase(unit.start, unit.size).is_ok())
{
    flash.write(unit.start, buffer, sizeof(buffer));
}

// 读回
ParamBlock loaded{};
flash.read(PARAM_ADDRESS, reinterpret_cast<std::uint8_t *>(&loaded), sizeof(loaded));
```

- 结构体大小按 `write_unit()` 向上取整,不足部分用 `0xFF` 填充。
- 建议在数据后追加 CRC,读回时校验后再使用。
- 要遍历整个数据区时,用 `erase_unit_at` 的返回值跳下一个单元,不要自己按对齐方式推算:

```cpp
std::uint32_t address = PARAM_ADDRESS;
while (true)
{
    const auto result = flash.erase_unit_at(address);
    if (!result.is_ok())
    {
        break;    // 走出数据区,状态是 OutOfRange
    }
    const pal::EraseUnit unit = result.value();
    // 处理 unit
    address = unit.start + static_cast<std::uint32_t>(unit.size);
}
```

## 5. 失败语义

| 情况 | 结果 |
|---|---|
| 地址不在构造时给的数据区内、`size == 0` | `OutOfRange` |
| `erase` 起点不是擦除单元起点 | `OutOfRange` |
| `write` 地址或长度未按 `write_unit()` 对齐 | `InvalidArgument` |
| `write` 目标区未擦除(存在非 `0xFF` 字节) | `NotReady`,一个字节都不写 |
| 跨 Bank 擦除 | `OutOfRange` |
| 中断上下文或关中断状态 | `InvalidContext` |
| HAL 解锁、擦除或编程失败 | `PlatformError`,已写入的部分不回收 |
| `read` 地址越界 | `OutOfRange`,不读取 |
| `erase_unit_at` 地址越界 | `OutOfRange`,调用方拿不到单元 |

## 6. 验证清单

- 擦除后整段读回全为 `0xFF`。
- 写入 32 字节后读回内容一致;开启 D-Cache 时同样成立(擦写后已失效对应缓存行)。
- 未擦除就写,返回 `NotReady` 且目标区内容不变。
- 掉电测试:写入过程中断电,重启后 CRC 校验能识别损坏。
- 在任务里擦除 128 KB 扇区,记录实际阻塞时间,确认不破坏控制周期。

## 7. 上板前必须确认

- 链接脚本确实为数据区预留了独立扇区,且不被 `.text` / `.data` 占用。
- 如果使用双 Bank 或外部 Flash,先补对应实现,不要直接复用本类。
