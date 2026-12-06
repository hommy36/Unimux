# dji_motor.hpp

大疆电机(C620 / C610 电调)的反馈解析与命令打包。设备层只做协议,不做 PID。

## 1. 型号与接口

```cpp
inline constexpr DJIMotorType M3508{...};
inline constexpr DJIMotorType M3508P19{...};
inline constexpr DJIMotorType M2006{...};
inline constexpr DJIMotorType GM6020{...};

struct DJIMotorConfig
{
    DJIMotorType type;
    std::uint8_t id;                    // 1~8
    bool is_inverted;
    core::Duration online_timeout;    // 默认 100 ms
};
```

```cpp
class DJIMotor
{
public:
    bool feed(const pal::CANFrame &frame, core::TimePoint now) noexcept;
    bool enable() noexcept;
    bool disable() noexcept;
    void set_current_a(float current_a) noexcept;
    bool set_torque(core::Nm torque) noexcept;
    void set_mit(core::Rad position, core::Radps velocity, core::Nm torque,
                 float kp, float kd) noexcept;
    core::Rad position_multi_turn() const noexcept;

    MotorFeedback feedback() const noexcept;
    bool is_online(core::TimePoint now) const noexcept;
};

class DJIMotorBus
{
public:
    explicit DJIMotorBus(pal::CANPort &can) noexcept;

    [[nodiscard]] core::Status add(DJIMotor &motor) noexcept;
    [[nodiscard]] core::Status send() noexcept;

    std::size_t count() const noexcept;
};
```

与其他电机统一的写接口:

- `set_torque` 按型号力矩常数折算电流,型号表没配常数时返回 `false`。
- `set_mit` 用反馈做软件 PD:`力矩 = Kp·位置误差 + Kd·速度误差 + 力矩前馈`,
  三个量都是输出轴量,位置由转子多圈角除以减速比得到。
- `position_multi_turn_rad()` 是转子侧多圈角,`feed()` 里逐帧累加。

`MotorFeedback` 的字段语义:

| 字段 | 类型 | 说明 |
|---|---|---|
| `position` | `core::Rad` | 电机轴单圈角,0~2π |
| `velocity` | `core::Radps` | 已除以减速比,输出轴 |
| `current` | `core::Ampere` | 电机电流 |
| `temperature` | `core::Cel` | 电调温度 |
| `version` | `std::uint32_t` | 反馈帧序号,每解出一帧加一,与 `feedback_version()` 相同 |

## 2. 反馈与命令

- 反馈帧 ID = `feedback_base + id`;ID 1~4 走 `command_id_low`,5~8 走 `command_id_high`。
- 一帧命令承载 4 台电机,每台 2 字节大端有符号电流原始值。
- 原始值 = `目标电流 / 型号上限 × 原始上限`,使能后才非零。
- `disable()` 立即把目标电流清零并停止输出。

## 3. 典型用法

```cpp
DJIMotor motor{{M3508, 1U, false, 100U}};
DJIMotorBus bus{can1};

// ID 越界返回 InvalidArgument,组内槽位冲突返回 Busy,超过 8 台返回 Overflow
if (!bus.add(motor).is_ok())
{
    // 注册失败
}

motor.enable();
motor.set_current_a(3.0f);

// 任一帧发送失败时返回第一个失败状态,其余帧仍会尝试发出
const core::Status status = bus.send();
if (!status.is_ok())
{
    // 某一帧没发出去
}
```

反馈需要应用侧统一收帧后分发:

```cpp
for (;;)
{
    const auto result = can1.receive();
    if (!result.is_ok())
    {
        break;    // NotReady 表示暂时没有数据
    }
    const pal::CANFrame &frame = result.value();
    for (auto *motor : motors)
    {
        motor->feed(frame, clock.now());
    }
}
```

`feed` 只在自己 ID 匹配时返回 `true`,所以循环分发不会互相干扰。真实工程建议按 `frame.id.value` 建索引,避免每次遍历全部电机。

## 4. 失败语义

| 情况 | 结果 |
|---|---|
| ID 不在 1~8 | 反馈 ID 和命令槽位均为 0,`add()` 返回 `InvalidArgument` |
| 组内槽位重复 | `add()` 返回 `Busy` |
| 超过 8 台 | `add()` 返回 `Overflow` |
| 反馈帧 ID 不匹配 | `feed()` 返回 `false`,状态不变 |
| 扩展帧或长度小于 7 | `feed()` 返回 `false` |
| 未使能时设置电流 | 目标电流保持 0 |
| 电流超过型号上限 | 钳位到上限 |

## 5. 验证清单

- 上电后 `feed()` 持续返回 `true`,`is_online()` 为真。
- 用手转动电机,`position_rad` 单调变化并在 2π 处回绕。
- 正电流时电机转向与右手系一致;`is_inverted` 取反后反馈与输出同时反向。
- `disable()` 后电机立即卸力。
- 拔掉 CAN 后 100 ms 内 `is_online()` 变为 `false`。
