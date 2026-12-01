# crc.hpp

CRC-8 与 CRC-16。参数化模板 + 当前设备实际用到的具名函数。

## 现有具名函数

| 函数 | 方式 | 参数 | 校验值（"123456789"） | 使用方 |
|---|---|---|---|---|
| `crc8_dji` | CRC-8 反射 | poly 0x31，初值 0xFF | 0x0B | DJI 电机、裁判系统、EXAMEN AHRS |
| `crc16_modbus` | CRC-16 反射 | poly 0x8005，初值 0xFFFF | 0x4B37 | 需要帧级校验的协议 |

只保留有使用者的模型。新设备需要别的参数时，用下面的模板直接调用，不需要先加具名函数。

## 模板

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

## 初值与分段

具名函数不接受 `initial`，直接调模板即可：

```cpp
const std::uint8_t part = crc8_dji(header);
const std::uint8_t full = crc8_reflected<0x31, 0xFF>(payload, part);
```

**注意 `XorOut`**：它在最后一步应用。`XorOut` 非零的模型不能把上一段结果直接当下一段初值，否则会多异或一次。当前两个具名函数的 `XorOut` 都是 0。

空输入返回初值。

## 为什么不用查表

256 项表在 CRC-16 下占 512 字节 Flash，CRC-8 占 256 字节。CAN 帧只有 8 到 24 字节，逐位的 8 次循环与一次查表的差距在这个数据量上看不出来。

需要整包固件校验那种吞吐时再加表版本，接口不变。

## 验证

校验值来自独立实现（标准模型文档给出的检验值）：

```cpp
static_assert(crc16_modbus("123456789") == 0x4B37);
static_assert(crc8_dji("123456789") == 0x0B);
```

另外覆盖：空输入返回初值、分段与整体一致、不同校验方式结果不同、改一个字节结果改变。

## 常见错误

- 把反射多项式直接填进 `Polynomial`。反射模型要填未反射值（例如 0x31，不是 0x8C）。
- 用 CRC 校验时把校验字段本身算进去。计算范围由调用方给出的视图决定，函数不会替你截掉尾部。
- 把 CRC 结果当唯一的帧同步手段。CRC 只回答"数据有没有变"，不负责找帧头。
