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
    core::Nm torque_limit{10.0f};         // 速度环输出限幅
    core::Radps velocity_limit{30.0f};    // 位置环输出限幅
    core::Duration online_timeout{100 ms};
};

class Actuator
{
public:
    explicit Actuator(const ActuatorParams &params);

    [[nodiscard]] core::Status update(const ActuatorTarget &target,
                                      const device::MotorFeedback &feedback,
                                      core::TimePoint now, core::Duration dt) noexcept;

    void set_mode(ActuatorMode mode) noexcept;
    ActuatorMode mode() const noexcept;
    const ActuatorCommand &command() const noexcept;
    core::Rad position_multi_turn() const noexcept;
    void reset() noexcept;
};
```

| 成员 | 说明 |
|---|---|
| `update` | 推进一拍。反馈无效返回 `NotReady`，重复帧返回 `NotReady` 且命令保持上一拍的值，超过 `online_timeout` 返回 `Timeout`，`dt` 非法返回 `InvalidArgument`，计算结果非有限返回 `OutOfRange`；除重复帧外命令为不输出 |
| `set_mode` | 切换模式,同时清积分,避免上一模式的积分带进新环路 |
| `command` | 最近一次输出。`is_active == false` 时其余字段无意义 |
| `position_multi_turn` | 从单圈反馈展开的多圈位置,0 为上电位置 |
| `reset` | 积分与多圈位置一起清零 |

`dt` 是 `core::Duration` 而不是 `float`：它和 `target` 里的量并排出现，裸 `float` 会让「1 ms 当 1 s 传」这类错误编译器一声不响。控制律内部按秒工作，换算只发生一次。

## 2. 单位约定

`ActuatorTarget` / `ActuatorCommand` 的字段用强类型，单位由类型携带：

| 字段 | 类型 | 单位 |
|---|---|---|
| `torque` | `core::Nm` | N·m |
| `position` | `core::Rad` | rad,多圈 |
| `velocity` | `core::Radps` | rad/s |
| `kp` / `kd` | `float` | 设备 MIT 协议的原始增益,不换算 |

`kp` / `kd` 不加类型：MIT 增益没有干净的单位（取决于电机内部 PD 的标度）。

减速比、力矩常数不在这里。装配层按设备换算:大疆只有电流,
用 `torque.nm / kt` 得到电流;需要输出端量时先在装配层除减速比。

## 3. 命令怎么落到设备

四个电机驱动提供同一组写接口 `set_torque` / `set_mit`,装配层直接按模式调用:

| 设备 | `set_torque` | `set_mit` |
|---|---|---|
| 大疆 M3508 / M2006 / GM6020 | 按型号力矩常数折算电流 | 用反馈做软件 PD,再折算电流 |
| 达妙 DM4310 / DM4340 | 力矩直通 | 原生 MIT |
| 灵足 EL05 / RS00 / RS00CANFD | 力矩走 ID 的 bit23~8 | 原生 MIT,含力矩前馈 |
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
        motor.set_mit(cmd.position, cmd.velocity, cmd.torque, cmd.kp, cmd.kd);
    }
    else
    {
        motor.set_torque(cmd.torque);
    }
}
else
{
    // NotReady 反馈无效或这一拍没有新帧,Timeout 反馈超时,
    // InvalidArgument dt 非法,OutOfRange 计算结果非有限
}
```

## 4. 单圈展开

Device 层只报单圈角(DJI 是 0~2π,其余多为 -π~π)。多圈是控制语义,
放在这里统一做:相邻两帧取最短角差累加,跨零点不会跳一圈。
`MotorFeedback.position` 因此不需要每个驱动各自维护多圈计数。

## 5. 重复帧

控制周期短于反馈周期时，同一帧反馈会连续喂进 `update()` 两次。反馈本身没变，
再算一遍等于让积分项按同一段 `dt` 累加两次，多圈展开也多走一次零位移。

`MotorFeedback::version` 是反馈帧序号，每解出一帧新反馈加一。`update()` 记下上一拍
用过的版本号，遇到相同版本直接返回 `NotReady`，不再进入控制律：

- 命令保持上一拍的值不清空。重复帧不是故障，清零会让力矩在两帧之间掉一拍。
- 版本号在这一拍真正进入控制律时才记下。超时或 `dt` 非法的这一拍不消耗这一帧，
  下一拍拿到同一帧仍然按超时或 `dt` 非法上报，不会变成重复帧。
- `version == 0` 表示装配层没有填版本，此时不做这项检查。
- 只判相等不判大小，32 位回绕不影响判重。
- `reset()` 一并清空版本记录。

大疆的反馈结构就是 `MotorFeedback`，`DJIMotor::feed()` 自己填版本号。达妙、灵足、
宇树的反馈是型号专属结构，装配层转换时要填 `version`：

```cpp
const device::DaMiaoMotorFeedback dm = motor.feedback();

device::MotorFeedback sample{};
sample.position = core::Rad{dm.position_rad};
sample.velocity = core::Radps{dm.velocity_radps};
sample.current = core::Ampere{dm.torque_nm};
sample.temperature = core::Cel{dm.mos_temperature_c};
sample.timestamp = dm.timestamp;
sample.version = motor.feedback_version();    // 不填则不做重复帧检查
sample.is_valid = dm.is_valid;

const core::Status status = actuator.update(target, sample, now, dt);
```

## 6. 示例

```cpp
unimux::module::ActuatorParams params;
params.mode = unimux::module::ActuatorMode::Velocity;
params.velocity_gains = {4.0f, 10.0f, 0.0f};
params.torque_limit = core::Nm{20.0f};

unimux::module::Actuator actuator{params};

// 控制任务里
unimux::module::ActuatorTarget target;
target.velocity = core::Radps{100.0f};

const core::Status status = actuator.update(target, motor.feedback(), now, core::ms{1});
if (status.is_ok())
{
    const auto cmd = actuator.command();
    motor.set_torque(cmd.torque);    // 电流折算在 DJIMotor 内部完成
}
```

位置模式同理,把 `set_torque` 换成 `set_mit(...)` 即可让有板载 PD 的电机自己跟踪。

## 7. 测试

`Tests/Module/module_tests.cpp` 用 J = 1 的简化对象验证:

- 速度环 10 rad/s 阶跃,5 s 内收敛到 ±0.1 rad/s,力矩不超限
- 位置环 8 rad(跨多圈),7.999 rad 收敛
- 单圈 6.0 → 6.28 → 0.2 展开成 6.48
- 反馈超时、无效反馈、`dt = 0` 均不输出
- 重复帧返回 `NotReady`、命令保持上一拍的值，积分项不多累加
