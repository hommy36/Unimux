# parity.hpp

奇偶校验位：只统计数据中 1 的个数，给出 1 个校验位。

## 现有函数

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

## 能发现什么

- 只能发现**奇数个**位错。错 2 位、4 位时 1 的总数不变，检不出来。
- 不提供任何定位能力，只回答"有没有变"。
- 空数据时偶校验位是 0、奇校验位是 1，两者互补。
- 逐字节奇偶校验（每个字节各带一位）通常由 UART 硬件完成，不需要软件再算。

奇偶校验适合单个字节或对开销极敏感的场景。整帧数据请用 CRC（见 [crc.md](crc.md)）或和校验（见 [sum.md](sum.md)）。

## 验证

```cpp
static_assert(count_ones("123456789") == 33);
static_assert(even_parity_bit("123456789") == 1);
static_assert(odd_parity_bit("123456789") == 0);
```

另外覆盖：空输入、两种校验位互补、追加校验位后整段 1 的个数符合奇偶要求。
