# robostride_motor.hpp

灵足时代关节电机的私有 CAN 协议。扩展帧,1 Mbps。

EL05(EduLite 05)和 RS00 系列用同一套运控帧:力矩前馈放在 29 位 ID 的
bit23~8,数据区只有位置/速度/Kp/Kd。区别只在量程,必须按型号配置。

| 型号 | 力矩 | 速度 | Kp | Kd |
|---|---|---|---|---|
| EL05 | ±6 Nm | ±50 rad/s | 0~500 | 0~5 |
| RS00 | ±14 Nm | ±33 rad/s | 0~500 | 0~5 |
| RS00CANFD | ±14 Nm | ±33 rad/s | 0~500 | 0~5 |

位置全系一致:`±4π`。

灵足四本手册只覆盖 EL05、RS00、RS00CANFD 三个型号,其它型号在手册里查不到,所以本驱动不提供它们的常量。`RS00CANFD` 的量程与 `RS00` 相同,但走 CANFD 5 Mbps;本驱动只发 CAN 2.0 帧,用它之前要先加 CANFD 支持。

## 1. 接口

```cpp
struct RoboStrideMotorType
{
    float torque_max_nm;         // 力矩量程,单位牛米
    float velocity_max_radps;    // 速度量程,单位弧度每秒
    float kp_max;                // 位置增益量程
    float kd_max;                // 速度增益量程
};

inline constexpr RoboStrideMotorType EL05{6.0f, 50.0f, 500.0f, 5.0f};
inline constexpr RoboStrideMotorType RS00{14.0f, 33.0f, 500.0f, 5.0f};
inline constexpr RoboStrideMotorType RS00CANFD{14.0f, 33.0f, 500.0f, 5.0f};

struct RoboStrideMotorConfig
{
    RoboStrideMotorType type{EL05};       // 型号量程,决定编解码比例
    std::uint8_t device_id{0x7F};
    std::uint8_t master_id{0xFD};
    core::Duration online_timeout{100 ms};
    bool is_inverted{false};
};

class RoboStrideMotor
{
public:
    [[nodiscard]] core::Status enable() noexcept;
    [[nodiscard]] core::Status disable() noexcept;
    [[nodiscard]] core::Status clear_fault() noexcept;
    [[nodiscard]] core::Status set_zero() noexcept;

    void set_mit(core::Rad position, core::Radps velocity, core::Nm torque,
                 float kp, float kd) noexcept;
    bool set_torque(core::Nm torque) noexcept;    // 恒为 true
    [[nodiscard]] core::Status send() noexcept;

    bool feed(const pal::CANFrame &frame, core::TimePoint now) noexcept;
    RoboStrideMotorFeedback feedback() const noexcept;
    bool is_online(core::TimePoint now) const noexcept;
};
```

## 2. 29 位 ID 布局

运控帧(类型 1):

```text
bit28~24 类型 1 | bit23~8 目标力矩 | bit7~0 目标电机 ID
```

8 字节数据区:

| 字节 | 内容 | 范围 |
|---|---|---|
| 0~1 | 目标位置 | `-12.57 ~ 12.57 rad`(±4π)映射到 `0~65535` |
| 2~3 | 目标速度 | `±velocity_max_radps` |
| 4~5 | Kp | `0 ~ kp_max` |
| 6~7 | Kd | `0 ~ kd_max` |

反馈帧(类型 2):

```text
bit28~24 类型 2 | bit23~22 模式 | bit21~16 故障 | bit15~8 电机 ID | bit7~0 主机 ID
```

使能(3)、停止(4)、设零(6)用 `bit15~8 主机 ID | bit7~0 目标电机 ID`。
所以力矩只出现在类型 1 的 bit23~8。

| 类型 | 作用 |
|---|---|
| 1 | 运控帧 |
| 2 | 反馈帧 |
| 3 | 使能 |
| 4 | 停止;`data[0] = 1` 清故障 |
| 6 | 设置机械零位;`data[0] = 1` |

## 3. 控制律

```text
τ = Kp·(p_des − p) + Kd·(v_des − v) + τ_ff
```

`τ_ff` 就是 ID 里的力矩。`Kp = Kd = 0` 时是纯力矩控制,`set_torque()` 走的就是这条路径。
位置模式、速度模式由电机内部的曲线循环执行,不在私有协议帧里。

`disable()` 会把位置、速度、力矩前馈、Kp、Kd 五个目标全部清零,之后 `send()` 返回 `NotReady`,不会把电机重新拉起来。

## 4. 反馈解析

| 字节 | 内容 |
|---|---|
| 0~1 | 位置,±4π |
| 2~3 | 速度,按型号量程 |
| 4~5 | 力矩,按型号量程 |
| 6~7 | 温度 × 10 |

ID 的 bit21~16 是故障位,bit23~22 是模式(0 复位 / 1 标定 / 2 运行)。字节序拼接与浮点量化走 `unimux/device/detail/codec.hpp`(`unimux::device::detail`)里的 `decode_u16_be` / `float_to_uint` / `uint_to_float`。

装配层把它转成 `MotorFeedback` 喂给 `module::Actuator` 时,`version` 要填
`feedback_version()`;不填则 Actuator 不做重复帧检查。

## 5. 典型用法

```cpp
RoboStrideMotorConfig config;          // 默认 EL05
RoboStrideMotor joint{can1, config};

// 四者都只是发一帧特殊命令,状态原样来自 CAN 发送
core::Status status = joint.clear_fault();
if (!status.is_ok())
{
    // CAN 发送失败
}
status = joint.enable();
if (!status.is_ok())
{
    // CAN 发送失败
}

// 纯力矩:未使能时 send() 返回 NotReady
joint.set_torque(core::Nm{1.5f});
status = joint.send();
if (!status.is_ok())
{
    // CAN 发送失败
}

// 或 MIT
joint.set_mit(core::Rad{0.5f}, core::Radps{0.0f}, core::Nm{0.0f}, 30.0f, 1.0f);
joint.send();

// 换型号就换 type,量程跟着型号走
RoboStrideMotorConfig rs00{};
rs00.type = RS00;
```

## 6. 协议切换

电机的私有协议只是默认。ID `0x7FF`、`data[6]` 可以切到 CANopen(1)或 MIT 协议(2),
切换后要重新上电,帧格式也随之改变。本驱动只实现私有协议。

## 7. 失败语义

| 情况 | 结果 |
|---|---|
| 标准帧、帧长不足 8 | `feed()` 返回 `false` |
| 类型不是 2、电机 ID 或主机 ID 不匹配 | `feed()` 返回 `false` |
| CAN 发送失败 | 使能/停止/运控返回 CAN 发送的状态码 |
| 未使能 | `send()` 返回 `NotReady`,不发运控帧 |
| 超过 `online_timeout` 无反馈 | `is_online()` 返回 `false` |
| 故障未清除 | 使能可能被电机拒绝,`feedback().fault` 可读 |

## 8. 验证清单

- `enable()` 后 `feedback().mode` 变为 2。
- 手转输出轴,`position_rad` 与上位机一致。
- `set_torque(core::Nm{1.0f})` 后电机输出约 1 Nm,正负与 `is_inverted` 一致。
- `set_mit` 给位置和刚度后,电机跟随。
- 拔 CAN 100 ms 后 `is_online()` 为 `false`。
- 触发堵转后 `fault` 对应位置位,`clear_fault()` 能清除。
