# tof_sense.hpp

北醒 TOFSense 系列激光测距,支持 UART 主动输出和 CAN 两种接口。

## 1. 接口

```cpp
struct TOFSenseConfig
{
    std::uint8_t device_id{0xFFU};          // UART 可通配,CAN 必须具体
    std::uint32_t can_base_id{0x200U};
    float min_distance_m{0.02f};
    float max_distance_m{8.0f};
    core::Duration online_timeout{core::ms{150}};
};

struct TOFSenseSample
{
    float distance_m;
    std::uint16_t signal_strength;
    std::uint8_t status;        // 0 表示测距有效
    core::TimePoint timestamp;
    bool is_valid;               // status 为 0 且落在量程内
};

class TOFSense
{
public:
    explicit TOFSense(pal::UARTPort &uart, const TOFSenseConfig &config) noexcept;
    explicit TOFSense(pal::CANPort &can, const TOFSenseConfig &config) noexcept;

    bool poll(core::TimePoint now) noexcept;                        // UART
    bool feed(const pal::CANFrame &frame, core::TimePoint now) noexcept;  // CAN
    TOFSenseSample sample() const noexcept;
    std::uint32_t sample_version() const noexcept;
    bool is_online(core::TimePoint now) const noexcept;
    std::uint32_t bad_frame_count() const noexcept;
};
```

| 成员 | 说明 |
|---|---|
| `poll` | 从串口环形缓冲找一帧,解析到返回 true。CAN 接口上恒 false |
| `feed` | 由 `CANRouter` 分发的帧。ID 不匹配或帧长不足返回 false |
| `sample_version` | 每解析一帧加一,不管数据是否有效 |
| `is_online` | 在 `online_timeout` 内收到过帧 |
| `bad_frame_count` | 校验失败或帧长不足的帧数 |

## 2. 帧格式

UART 主动输出,16 字节:

| 字节 | 内容 |
|---|---|
| 0 | 帧头 `0x57` |
| 1 | 功能字 `0x00`(距离) |
| 2 | 保留(`0xFF`) |
| 3 | 模块 ID |
| 4~7 | 时间戳 ms |
| 8~10 | 距离 mm,int24 小端 |
| 11 | 状态,0 有效 |
| 12~13 | 信号强度,uint16 小端 |
| 14 | 测距精度 |
| 15 | 前 15 字节和的低 8 位 |

CAN,8 字节标准帧,ID = `can_base_id + device_id`:

| 字节 | 内容 |
|---|---|
| 0~2 | 距离 mm,int24 小端 |
| 3 | 状态 |
| 4~5 | 信号强度 |

## 3. 使用

```cpp
unimux::device::TOFSense tof{can, {0x01U}};    // CAN,ID 0x201

// CAN:由 CANRouter 把 0x201 的帧转进来,now 由持有者提供
tof.feed(frame, now);

// UART:周期 poll
tof.poll(now);

if (tof.sample().is_valid)
{
    const float distance_m = tof.sample().distance_m;
}
```

注意:查询模式需要周期发帧,属于调度,设备层只做接收。
掉的帧数和时效由 `is_online` 与 `sample_version` 判断。
