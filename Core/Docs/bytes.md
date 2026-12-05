# bytes.hpp

一段只读原始字节的表示。

```cpp
using ByteView = std::span<const std::byte>;
```

`std::span` 是"指针 + 长度"的视图，不拥有内存。用它替代 C 里的两个参数：

```c
void spi_write(const uint8_t *data, size_t len);   // 长度可能传错
```

```cpp
Status spi_write(ByteView data);                   // 长度跟着指针走
```

`std::byte` 表示原始数据，不能参与算术，取数值必须 `std::to_integer<std::uint8_t>(b)`。这个限制能拦下"把载荷当数字算"的错误。

视图不保证 DMA 可访问，也不做越界检查。数据来自哪里、能活多久，由传参的一方负责。

## 边界

- 只提供只读视图。需要写入时由调用方给出 `std::uint8_t*` + 长度，例如 `UARTPort::read`、`RingBuffer::peek`，不额外包装可写视图。
- 组帧不需要"追加型缓冲"：现有设备都是按协议长度一次 `memcpy` 到定长栈数组。真有可变长度拼接需求时，再按当时的调用点设计，不预先提供。
