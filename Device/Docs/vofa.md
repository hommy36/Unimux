# vofa.hpp

VOFA+ 上位机通信,提供 JustFloat 二进制帧和原始文本发送。

## 接口

```cpp
class Vofa
{
public:
    explicit Vofa(pal::UartPort &uart) noexcept;

    bool send(const float *values, std::size_t count, std::uint32_t timeout_ms) noexcept;
    bool send_text(const char *text, std::size_t size, std::uint32_t timeout_ms) noexcept;
};
```

- `send`:最多 16 个 float,按小端拼接,帧尾固定 `00 00 80 7F`。
- `send_text`:原样发送,换行由调用方负责。

## 用法

```cpp
Vofa vofa{uart_debug};

const float channels[4] = {yaw_deg, pitch_deg, speed_rpm, current_a};
vofa.send(channels, 4U, 5U);

vofa.send_text("ready\r\n", 7U, 5U);
```

VOFA+ 上位机选择 JustFloat 协议,通道数设为 4,即可看到四条曲线。

## 注意

- 只做编码,不做速率控制;1 kHz 发送 4 通道约 20 字节,串口带宽足够时无影响。
- 帧内浮点按目标机字节序写入,Cortex-M 为小端,与 VOFA+ 一致。
- `timeout_ms` 透传给 `UartPort::write`,阻塞发送。

## 失败语义

| 情况 | 结果 |
|---|---|
| `values` 为空或 `count` 为 0 / 超过 16 | 返回 `false` |
| 文本指针为空或长度为 0 | 返回 `false` |
| 串口发送超时 | 返回 `false` |
