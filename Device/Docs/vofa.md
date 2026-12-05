# vofa.hpp

VOFA+ 上位机通信,提供 JustFloat 二进制帧和原始文本发送。

## 接口

```cpp
class Vofa
{
public:
    explicit Vofa(pal::UartPort &uart) noexcept;

    [[nodiscard]] core::Status send(const float *values, std::size_t count) noexcept;
    [[nodiscard]] core::Status send_text(const char *text, std::size_t size) noexcept;
};
```

- `send`:最多 16 个 float,按小端拼接,帧尾固定 `00 00 80 7F`。
- `send_text`:原样发送,换行由调用方负责。

## 用法

```cpp
Vofa vofa{uart_debug};

const float channels[4] = {yaw_deg, pitch_deg, speed_rpm, current_a};
// 参数非法返回 InvalidArgument,发送失败原样返回端口状态
if (!vofa.send(channels, 4U).is_ok())
{
    // 本帧没被受理
}

if (!vofa.send_text("ready\r\n", 7U).is_ok())
{
    // 本帧没被受理
}
```

VOFA+ 上位机选择 JustFloat 协议,通道数设为 4,即可看到四条曲线。

## 注意

- 只做编码,不做速率控制;1 kHz 发送 4 通道约 20 字节,串口带宽足够时无影响。
- 帧内浮点按目标机字节序写入,Cortex-M 为小端,与 VOFA+ 一致。
- `send` 走 `UartPort::write`,非阻塞:入队即返回,不占用控制周期。返回非 `Ok` 只表示本帧没被受理(队列满或参数非法),不代表发送失败。

## 失败语义

| 情况 | 结果 |
|---|---|
| `values` 为空或 `count` 为 0 / 超过 16 | 返回 `InvalidArgument` |
| 文本指针为空或长度为 0 | 返回 `InvalidArgument` |
| 串口发送队列已满 | 返回 `Busy`,本帧丢弃 |
