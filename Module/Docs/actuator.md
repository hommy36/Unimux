# actuator.hpp

执行器模块。目标 + 反馈 + dt → 电机命令。控制律在这里,协议和发送在装配层。

## 1. 接口

```cpp
enum class ActuatorMode : std::uint8_t
{
    Coast,      // 不输出
    Torque,     // 直出力矩
    Velocity,   // 速度环 → 力矩
    Position,   // 位置环 → 速度目标 → 速度环 → 力矩
    MIT,        // 位置/速度/Kp/Kd 透传
};

struct ActuatorParams
{
    ActuatorMode mode{ActuatorMode::Coast};
    ActuatorGains velocity_gains{};
    ActuatorGains position_gains{};
    float torque_limit_nm{10.0f};         // 速度环输出限幅
    float velocity_limit_radps{30.0f};    // 位置环输出限幅
    core::Duration online_timeout{100 ms};
};

class Actuator
{
public:
    explicit Actuator(const ActuatorParams &params);

    [[nodiscard]] core::Status update(const ActuatorTarget &target,
                                      const device::MotorFeedback &feedback,
                                      core::TimePoint now, float dt) noexcept;

    void set_mode(ActuatorMode mode) noexcept;
    ActuatorMode mode() const noexcept;
    const ActuatorCommand &command() const noexcept;
    float position_multi_turn_rad() const noexcept;
    void reset() noexcept;
};
```

| 成员 | 说明 |
|---|---|
| `update` | 推进一拍。反馈无效返回 `NotReady`，超过 `online_timeout` 返回 `Timeout`，`dt` 非法返回 `InvalidArgument`，计算结果非有限返回 `OutOfRange`；这些情况下命令为不输出 |
| `set_mode` | 切换模式,同时清积分,避免上一模式的积分带进新环路 |
| `command` | 最近一次输出。`is_active == false` 时其余字段无意义 |
| `position_multi_turn_rad` | 从单圈反馈展开的多圈位置,0 为上电位置 |
| `reset` | 积分与多圈位置一起清零 |

## 2. 单位约定

全部是电机侧(反馈侧)的量:

| 字段 | 单位 |
|---|---|
| `torque_nm` | N·m |
| `position_rad` | rad,多圈 |
| `velocity_radps` | rad/s |
| `kp` / `kd` | 设备 MIT 协议的原始增益,不换算 |

减速比、力矩常数不在这里。装配层按设备换算:大疆只有电流,
用 `torque_nm / kt` 得到电流;需要输出端量时先在装配层除减速比。

## 3. 命令怎么落到设备

四个电机驱动提供同一组写接口 `set_torque` / `set_mit`,装配层直接按模式调用:

| 设备 | `set_torque` | `set_mit` |
|---|---|---|
| 大疆 M3508 / M2006 / GM6020 | 按型号力矩常数折算电流 | 用反馈做软件 PD,再折算电流 |
| 达妙 DM4310 / DM4340 | 力矩直通 | 原生 MIT |
| 灵足 EL05 / RS00~RS04 | 力矩走 ID 的 bit23~8 | 原生 MIT,含力矩前馈 |
| J288 / S288 | 力矩直通 | 原生 MIT |

灵足的力矩和 Kp/Kd 是并列的:MIT 模式下 `torque_nm` 也会下发,
`Kp = Kd = 0` 就是纯力矩。力矩、速度、Kp/Kd 的编码量程按型号配置,见
`RoboStrideMotorConfig`。

```cpp
const core::Status status = actuator.update(target, motor.feedback(), now, dt);
if (status.is_ok())
{
    const auto &cmd = actuator.command();
    if (!cmd.is_active)
    {
        motor.disable();
    }
    else if (motors_support_mit)
    {
        motor.set_mit(cmd.position_rad, cmd.velocity_radps, cmd.torque_nm, cmd.kp, cmd.kd);
    }
    else
    {
        motor.set_torque(cmd.torque_nm);
    }
}
else
{
    // NotReady 反馈无效,Timeout 反馈超时,InvalidArgument dt 非法,OutOfRange 计算结果非有限
}
```

## 4. 单圈展开

Device 层只报单圈角(DJI 是 0~2π,其余多为 -π~π)。多圈是控制语义,
放在这里统一做:相邻两帧取最短角差累加,跨零点不会跳一圈。
`MotorFeedback.position_rad` 因此不需要每个驱动各自维护多圈计数。

## 5. 示例

```cpp
unimux::module::ActuatorParams params;
params.mode = unimux::module::ActuatorMode::Velocity;
params.velocity_gains = {4.0f, 10.0f, 0.0f};
params.torque_limit_nm = 20.0f;

unimux::module::Actuator actuator{params};

// 控制任务里
unimux::module::ActuatorTarget target;
target.velocity_radps = 100.0f;

const core::Status status = actuator.update(target, motor.feedback(), now, dt);
if (status.is_ok())
{
    const auto cmd = actuator.command();
    motor.set_torque(cmd.torque_nm);    // 电流折算在 DJIMotor 内部完成
}
```

位置模式同理,把 `set_torque` 换成 `set_mit(...)` 即可让有板载 PD 的电机自己跟踪。

## 6. 测试

`Tests/Module/module_tests.cpp` 用 J = 1 的简化对象验证:

- 速度环 10 rad/s 阶跃,5 s 内收敛到 ±0.1 rad/s,力矩不超限
- 位置环 8 rad(跨多圈),7.999 rad 收敛
- 单圈 6.0 → 6.28 → 0.2 展开成 6.48
- 反馈超时、无效反馈、`dt = 0` 均不输出
