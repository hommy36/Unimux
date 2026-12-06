# damiao_motor.hpp

达妙(Damiao)电机的 MIT 协议驱动。每台电机独占一个命令 ID,反馈帧用独立的主机 ID。

## 1. 接口

```cpp
inline constexpr DaMiaoMotorType DM4310{12.5f, 30.0f, 10.0f};
inline constexpr DaMiaoMotorType DM4340{12.5f, 10.0f, 28.0f};

struct DaMiaoMotorConfig
{
    DaMiaoMotorType type;
    std::uint8_t device_id;       // 命令帧 ID
    std::uint8_t master_id;       // 反馈帧 ID
    bool is_inverted;
    core::Duration online_timeout;   // 默认 100 ms
};

class DaMiaoMotor
{
public:
    DaMiaoMotor(pal::CANPort &can, const DaMiaoMotorConfig &config) noexcept;

    [[nodiscard]] core::Status enable() noexcept;
    [[nodiscard]] core::Status disable() noexcept;
    [[nodiscard]] core::Status clear_fault() noexcept;

    void set_mit(core::Rad position, core::Radps velocity, core::Nm torque,
                 float kp, float kd) noexcept;
    bool set_torque(core::Nm torque) noexcept;
    [[nodiscard]] core::Status send(core::TimePoint now) noexcept;

    bool feed(const pal::CANFrame &frame, core::TimePoint now) noexcept;
    DaMiaoMotorFeedback feedback() const noexcept;
    bool is_online(core::TimePoint now) const noexcept;
};
```

## 2. 命令帧布局

MIT 帧固定 8 字节:

| 字节 | 内容 |
|---|---|
| 0~1 | 目标位置,16 位,范围 `±position_max_rad` |
| 2~3 高半 | 目标速度,12 位,范围 `±velocity_max_radps` |
| 3 低半~4 | Kp,12 位,范围 `0~500` |
| 5~6 高半 | Kd,12 位,范围 `0~5` |
| 6 低半~7 | 前馈力矩,12 位,范围 `±torque_max_nm` |

`FF FF FF FF FF FF FF FC` 使能,`FD` 失能,`FB` 清错。

## 3. 反馈解析

| 字节 | 内容 |
|---|---|
| 0 高 4 位 | 错误码 |
| 1~2 | 位置 |
| 3~4 高半 | 速度 |
| 4 低半~5 | 力矩 |
| 6 | MOS 温度 |
| 7 | 转子温度 |

位置、速度、力矩都用与命令相同的满量程反算,所以 `DaMiaoMotorConfig::type` 必须和电机上位机参数一致,尤其是速度上限。

装配层把它转成 `MotorFeedback` 喂给 `module::Actuator` 时,`version` 要填
`feedback_version()`;不填则 Actuator 不做重复帧检查。

## 4. 典型用法

```cpp
DaMiaoMotor motor{can1, DaMiaoMotorConfig{DM4310, 1U, 0x11U, false, 100U}};

// 三者都只是发一帧特殊命令,状态原样来自 CAN 发送
core::Status status = motor.clear_fault();
if (!status.is_ok())
{
    // CAN 发送失败
}
status = motor.enable();
if (!status.is_ok())
{
    // CAN 发送失败
}

// 位置 + 速度 + 力矩 + 增益
motor.set_mit(core::Rad{target_rad}, core::Radps{0.0f}, core::Nm{0.0f}, 30.0f, 1.0f);
status = motor.send(clock.now());
if (!status.is_ok())
{
    // NotReady 表示离线且未到补发使能的时机,InvalidArgument 表示型号量程非法
}

// 只出力矩
motor.set_torque(core::Nm{2.0f});
status = motor.send(clock.now());
```

收帧与 DJI 相同,应用侧统一分发:

```cpp
for (;;)
{
    const auto result = can1.receive();
    if (!result.is_ok())
    {
        break;    // NotReady 表示暂时没有数据
    }
    if (motor.feed(result.value(), now)) { /* 已更新 */ }
}
```

## 5. 离线行为

- `send` 发现离线时不发 MIT,按 100 ms 间隔补发使能;恢复收到反馈后自动回到 MIT。此时 `send` 返回 `NotReady`。
- 离线期间 `set_mit` 的目标值保留,不会清零;`disable()` 才清零。
- 达妙掉电重上后处于失能状态,补发使能是必要的。

## 6. 失败语义

| 情况 | 结果 |
|---|---|
| `master_id == 0` | `feed()` 永远返回 `false` |
| 反馈 ID 不匹配或扩展帧 | `feed()` 返回 `false`,状态不变 |
| 满量程参数为 0 | `send()` 返回 `InvalidArgument`,不发送 |
| CAN 发送失败 | `enable` / `disable` / `send` 返回 CAN 发送的状态码 |
| 离线且未到重试间隔 | `send()` 返回 `NotReady` |

## 7. 验证清单

- `enable()` 后电机上力,`is_online()` 为真。
- 手动转动,`position_rad` 与上位机读数一致,正负方向相同。
- `set_torque(core::Nm{1.0f})` 后 `feedback().torque_nm` 跟随。
- `disable()` 后电机卸力。
- 拔掉 CAN 线 100 ms 后 `is_online()` 变 `false`;插回后自动恢复。
