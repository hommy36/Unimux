# xd_power_meter.hpp

溪地创新功率计,标准 CAN 帧解析。

## 接口

```cpp
struct XDPowerMeterConfig
{
    std::uint32_t rx_id{0x212U};
    core::Duration online_timeout{std::chrono::milliseconds{100}};
};

class XDPowerMeter
{
public:
    explicit XDPowerMeter(const XDPowerMeterConfig &config) noexcept;

    bool feed(const pal::CANFrame &frame, core::TimePoint now) noexcept;
    PowerMeterState state() const noexcept;
    bool is_online(core::TimePoint now) const noexcept;
    std::uint32_t frame_count() const noexcept;
};
```

`PowerMeterState` 包含 `voltage_v`、`current_a`、`power_w`、时间戳和有效标志。

## 解析

| 字节 | 内容 |
|---|---|
| 0~1 | 电压,uint16 小端,放大 100 倍 |
| 2~3 | 电流,uint16 小端,放大 100 倍 |

功率由电压乘电流得到,不由报文直接给出。

## 用法

```cpp
XDPowerMeter power{XDPowerMeterConfig{0x212U, std::chrono::milliseconds{100}}};
router.add(pal::CANId{0x212U, false}, {&on_power_frame, &power});

const PowerMeterState state = power.state();
if (!power.is_online(now))
{
    // 功率数据失效,限制输出
}
```

旧版功率计报文 ID 是 `0x211`,换型号时改 `rx_id` 即可。

## 失败语义

| 情况 | 结果 |
|---|---|
| 扩展帧、ID 不匹配、长度小于 8 | `feed()` 返回 `false`,状态不变 |
| 超过 `online_timeout` 无帧 | `is_online()` 返回 `false` |
| 从未收到过帧 | `state().is_valid` 为 `false` |
