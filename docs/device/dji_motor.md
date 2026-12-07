# dji_motor.hpp

大疆电机(C620 / C610 电调)的反馈解析与命令打包。设备层只做协议,不做 PID。

## 1. 型号与接口

```cpp
struct DJIMotorType
{
    std::uint16_t feedback_base;          // 反馈帧 ID 基址
    std::uint16_t command_id_low;         // 器件号 1~4 的命令帧 ID
    std::uint16_t command_id_high;        // 器件号 5~8 的命令帧 ID
    float reduction_ratio;                // 减速比
    float current_max_a;                  // 允许的最大电流,单位安
    float current_raw_max;                // 电流对应原始值的满量程
    float torque_constant_nm_per_a;       // 输出轴力矩常数,按电流折算
    std::uint8_t device_id_max{8U};       // 合法器件号上限,超过即视为未配置
    bool has_temperature{true};           // 反馈帧 DATA[6] 是否为温度
};

inline constexpr DJIMotorType M3508{...};
inline constexpr DJIMotorType M3508P19{...};
inline constexpr DJIMotorType M2006{...};
inline constexpr DJIMotorType GM6020{...};

struct DJIMotorConfig
{
    DJIMotorType type;
    std::uint8_t device_id;               // 1~型号的 device_id_max
    bool is_inverted;
    core::Duration online_timeout;        // 默认 100 ms
};
```

四个型号的常量取值(力矩常数是输出轴量,按电流折算):

| 型号 | 减速比 | 电流上限 | 电流原始满量程 | 力矩常数 | 器件号上限 | 反馈帧 DATA[6] |
|---|---|---|---|---|---|---|
| `M3508` | 1.0 | 20 A | 16384 | 0.02 N·m/A | 8 | 温度 |
| `M3508P19` | 19.2032 | 20 A | 16384 | 0.3 N·m/A | 8 | 温度 |
| `M2006` | 36.0 | 10 A | 10000 | 0.18 N·m/A | 8 | 空字节,不是温度 |
| `GM6020` | 1.0 | 3 A | 16384 | 0.741 N·m/A | 7 | 温度 |

- `M3508` 是直连(不带减速箱),力矩常数按手册 A p.11 取 `0.02` N·m/A;`M3508P19` 是 19.2:1 减速箱版本,减速后是 `0.3` N·m/A。两者不能混用。
- `M2006` 的 C610 反馈帧 DATA[6] 是空字节,不是温度,所以 `feedback().temperature` 恒为 0。
- `GM6020` 的合法器件号只有 1~7。器件号超限时电机视为未配置:`feedback_id()` / `command_id()` / `slot()` 都是 0,`feed()` 不解析,`add()` 返回 `InvalidArgument`。
- 器件号上限按型号取,不是固定 1~8。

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

- 反馈帧 ID = `feedback_base + device_id`;器件号 1~4 走 `command_id_low`,5~8 走 `command_id_high`。
- 一帧命令承载 4 台电机,每台 2 字节大端有符号电流原始值。
- 原始值 = `目标电流 / 型号上限 × 原始上限`,使能后才非零。
- 未使能时该电机在命令帧里的槽位填 0(零电流帧),`DJIMotorBus::send()` 照发,但不会把电机拉起来。
- `disable()` 立即把目标电流清零;之后 `send()` 不会把电机重新拉起来。

## 3. 典型用法

```cpp
DJIMotor motor{{M3508, 1U, false, core::ms{100}}};    // 器件号 1,超时 100 ms
DJIMotorBus bus{can1};

// 器件号越界返回 InvalidArgument,组内槽位冲突返回 Busy,超过 8 台返回 Overflow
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
| 器件号不在 1~型号上限(GM6020 是 1~7) | 反馈 ID 和命令槽位均为 0,`add()` 返回 `InvalidArgument` |
| 组内槽位重复 | `add()` 返回 `Busy` |
| 超过 8 台 | `add()` 返回 `Overflow` |
| 反馈帧 ID 不匹配 | `feed()` 返回 `false`,状态不变 |
| 扩展帧或长度小于 7 | `feed()` 返回 `false` |
| 未使能时设置电流 | 目标电流保持 0 |
| 未使能时打包命令帧 | 该电机槽位填 0 电流,不会把电机拉起来 |
| 电流超过型号上限 | 钳位到上限 |

## 5. 验证清单

- 上电后 `feed()` 持续返回 `true`,`is_online()` 为真。
- 用手转动电机,`position_rad` 单调变化并在 2π 处回绕。
- 正电流时电机转向与右手系一致;`is_inverted` 取反后反馈与输出同时反向。
- `disable()` 后电机立即卸力。
- 拔掉 CAN 后 100 ms 内 `is_online()` 变为 `false`。
