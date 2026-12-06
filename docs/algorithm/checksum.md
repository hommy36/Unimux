# checksum.hpp

校验算法：8 位和校验、奇偶校验位与 CRC-8 / CRC-16。

## 和校验

8 位和校验：累加和 `sum8` 与异或校验 `xor8`。两者都比 CRC 弱，实现简单，适合短帧。

| 函数 | 方式 | 校验值（"123456789"） | 使用方 |
|---|---|---|---|
| `sum8` | 各字节相加取低 8 位 | 0xDD | Nooploop ToF |
| `xor8` | 各字节逐次异或 | 0x31 | 简单帧尾校验 |

### `sum8` 累加和

`0x31 + ... + 0x39` 得 `0x1DD`，取低 8 位是 `0xDD`。

- 能发现单字节错误（无论错几位）。
- 对字节顺序不敏感：`0x01 0x02` 与 `0x02 0x01` 结果相同，无法发现字节交换。
- 两处错误互相抵消时（例如 `+1` 和 `-1`）发现不了。
- 带 `initial` 参数，可分段累加，空输入返回初值。

```cpp
const std::uint8_t part = sum8(header);
const std::uint8_t full = sum8(payload, part);   // 分段与整体等价
```

### `xor8` 异或校验

各字节逐次异或，初值通常为 0。

- 同样能发现单字节错误，同样对字节顺序不敏感。
- 对成对出现的相同字节不敏感：`0xAA 0xAA` 的结果是 0。
- 带 `initial` 参数，分段结果与整体一致。

### 选型

帧内多个字节优先用 CRC（见下文）。协议已经定了累加和或异或就照协议来。需要判断"1 的个数"时用奇偶校验（见下文）。

### 验证

```cpp
static_assert(sum8("123456789") == 0xDD);
static_assert(xor8("123456789") == 0x31);
```

另外覆盖：空输入返回初值、分段与整体一致、单字节改动结果改变。

## 奇偶校验

奇偶校验位：只统计数据中 1 的个数，给出 1 个校验位。

| 函数 | 含义 | 校验值（"123456789"） |
|---|---|---|
| `count_ones` | 数据中 1 的个数 | 33 |
| `even_parity_bit` | 偶校验位，追加后整段 1 的个数为偶数 | 1 |
| `odd_parity_bit` | 奇校验位，追加后整段 1 的个数为奇数 | 0 |

```cpp
const std::uint8_t bit = even_parity_bit(frame);   // 追加后 1 的个数为偶数
const std::uint8_t bit = odd_parity_bit(frame);    // 追加后 1 的个数为奇数
```

`count_ones` 是底层统计函数，用 `std::popcount` 逐字节求和，返回 `std::size_t`。

### 能发现什么

- 只能发现**奇数个**位错。错 2 位、4 位时 1 的总数不变，检不出来。
- 不提供任何定位能力，只回答"有没有变"。
- 空数据时偶校验位是 0、奇校验位是 1，两者互补。
- 逐字节奇偶校验（每个字节各带一位）通常由 UART 硬件完成，不需要软件再算。

奇偶校验适合单个字节或对开销极敏感的场景。整帧数据请用 CRC 或和校验（见上文）。

### 验证

```cpp
static_assert(count_ones("123456789") == 33);
static_assert(even_parity_bit("123456789") == 1);
static_assert(odd_parity_bit("123456789") == 0);
```

另外覆盖：空输入、两种校验位互补、追加校验位后整段 1 的个数符合奇偶要求。

## CRC

CRC-8 与 CRC-16。参数化模板 + 当前设备实际用到的具名函数。

### 现有具名函数

| 函数 | 方式 | 参数 | 校验值（"123456789"） | 使用方 |
|---|---|---|---|---|
| `crc8_dji` | CRC-8 反射 | poly 0x31，初值 0xFF | 0x0B | DJI 电机、裁判系统、EXAMEN AHRS |
| `crc16_modbus` | CRC-16 反射 | poly 0x8005，初值 0xFFFF | 0x4B37 | 需要帧级校验的协议 |

只保留有使用者的模型。新设备需要别的参数时，用下面的模板直接调用，不需要先加具名函数。

### 模板

```cpp
crc8_reflected <Polynomial, Initial, XorOut = 0x00>(data, initial);
crc8_forward   <Polynomial, Initial, XorOut = 0x00>(data, initial);
crc16_reflected<Polynomial, Initial, XorOut = 0x0000>(data, initial);
crc16_forward  <Polynomial, Initial, XorOut = 0x0000>(data, initial);
```

`Polynomial` 按**未反射**形式填写，反射版本内部用 `reflect8` / `reflect16` 转换。这样参数和手册、在线计算器一致。

例：某设备用 CRC-16/XMODEM（poly 0x1021，初值 0）：

```cpp
const std::uint16_t sum = crc16_forward<0x1021, 0x0000>(data);   // 校验值 0x31C3
```

### 初值与分段

具名函数不接受 `initial`，直接调模板即可：

```cpp
const std::uint8_t part = crc8_dji(header);
const std::uint8_t full = crc8_reflected<0x31, 0xFF>(payload, part);
```

**注意 `XorOut`**：它在最后一步应用。`XorOut` 非零的模型不能把上一段结果直接当下一段初值，否则会多异或一次。当前两个具名函数的 `XorOut` 都是 0。

空输入返回初值。

### 为什么不用查表

256 项表在 CRC-16 下占 512 字节 Flash，CRC-8 占 256 字节。CAN 帧只有 8 到 24 字节，逐位的 8 次循环与一次查表的差距在这个数据量上看不出来。

需要整包固件校验那种吞吐时再加表版本，接口不变。

### 验证

校验值来自独立实现（标准模型文档给出的检验值）：

```cpp
static_assert(crc16_modbus("123456789") == 0x4B37);
static_assert(crc8_dji("123456789") == 0x0B);
```

另外覆盖：空输入返回初值、分段与整体一致、不同校验方式结果不同、改一个字节结果改变。

### 常见错误

- 把反射多项式直接填进 `Polynomial`。反射模型要填未反射值（例如 0x31，不是 0x8C）。
- 用 CRC 校验时把校验字段本身算进去。计算范围由调用方给出的视图决定，函数不会替你截掉尾部。
- 把 CRC 结果当唯一的帧同步手段。CRC 只回答"数据有没有变"，不负责找帧头。
