# damiao_motor.hpp

达妙(Damiao)电机的 MIT 协议驱动。每台电机独占一个命令 ID,反馈帧用独立的主机 ID。

## 1. 接口

```cpp
struct DaMiaoMotorType
{
    float position_max_rad;       // 位置量程,单位弧度
    float velocity_max_radps;     // 速度量程,单位弧度每秒
    float torque_max_nm;          // 力矩量程,单位牛米
};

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

**量程没有手册依据,必须与上位机一致**

达妙 11 份手册都只写「p_des、v_des、t_ff 的范围可由调试助手进行设定」,没有给任何默认值。所以 `DaMiaoMotorType` 的 `position_max_rad` / `velocity_max_radps` / `torque_max_nm` 这三个量程**没有手册依据**,必须与上位机(调试助手)里写的 PMAX / VMAX / TMAX 一致,否则反馈解析和控制都会算错;换电机或改上位机配置后必须自己改。手册能确证的只有 Kp [0,500] 与 Kd [0,5],全系通用。

- `DM4310` 的 10 N·m 既不是手册的额定 3.5 N·m,也不是峰值 12.5 N·m。
- `DM4340` 的 28 N·m 既不是手册的额定 12 N·m,也不是峰值 40 N·m。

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
| 0 高 4 位 | 状态字 ERR:0 失能,1 使能;故障码是 3/4/5 与 8~E |
| 1~2 | 位置 |
| 3~4 高半 | 速度 |
| 4 低半~5 | 力矩 |
| 6 | MOS 温度 |
| 7 | 转子温度 |

位置、速度、力矩都用与命令相同的满量程反算,所以 `DaMiaoMotorConfig::type` 必须和电机上位机参数一致,尤其是速度上限。量化与反算走 `unimux/device/detail/codec.hpp`(`unimux::device::detail`)里的 `float_to_uint` / `uint_to_float`。

`DaMiaoMotorFeedback` 把 DATA[0] 高 4 位拆成两个字段:

| 字段 | 取值 |
|---|---|
| `state` | 0 失能,1 使能;带故障码时为 0 |
| `fault` | 0 表示无故障;3/4/5 是校准与传感器类(手册「指示灯状态」一节),8~E 是电压电流温度类(手册「反馈帧」一节:8 超压,9 欠压,A 过电流,B MOS 过温,C 线圈过温,D 通讯丢失,E 过载);手册没有定义 2、6、7 |

高 4 位是状态字而不是故障字:按「非 0 就是故障」判断,会把正常使能运行的电机误判成故障,所以 `fault` 只在状态字 ≥ 2 时才非零。阈值取 2 而不是 8,是因为 3/4/5 这类校准与传感器故障手册也列在故障类型里,取 8 会漏报。

装配层把它转成 `MotorFeedback` 喂给 `module::Actuator` 时,`version` 要填
`feedback_version()`;不填则 Actuator 不做重复帧检查。

## 4. 典型用法

```cpp
DaMiaoMotor motor{can1, DaMiaoMotorConfig{DM4310, 1U, 0x11U, false, core::ms{100}}};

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

// 必须先 enable():未使能时 send() 直接返回 NotReady,不发帧也不补发使能

// 位置 + 速度 + 力矩 + 增益
motor.set_mit(core::Rad{target_rad}, core::Radps{0.0f}, core::Nm{0.0f}, 30.0f, 1.0f);
status = motor.send(clock.now());
if (!status.is_ok())
{
    // NotReady 表示未使能,或已使能但离线且未到补发使能的时机;InvalidArgument 表示型号量程非法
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

- 未使能时 `send()` 不发任何帧,也不补发使能,直接返回 `NotReady`。**行为变更**:以前第一次 `send()` 会自动补发一帧使能,现在不会了,必须先调 `enable()`。
- 已使能但离线时 `send()` 不发 MIT,按 100 ms 间隔(`ENABLE_RETRY_INTERVAL`)补发使能;补发那一帧的返回值就是 CAN 发送状态,间隔内的调用返回 `NotReady`。收到反馈后自动回到 MIT。
- 离线期间 `set_mit` 的目标值保留,不会清零;`disable()` 会把位置、速度、力矩前馈、Kp、Kd 五个目标全部清零。
- 达妙掉电重上后处于失能状态,补发使能是必要的。

## 6. 失败语义

| 情况 | 结果 |
|---|---|
| `master_id == 0` | `feed()` 永远返回 `false` |
| 反馈 ID 不匹配或扩展帧 | `feed()` 返回 `false`,状态不变 |
| 满量程参数为 0 | `send()` 返回 `InvalidArgument`,不发送 |
| CAN 发送失败 | `enable` / `disable` / `send` 返回 CAN 发送的状态码 |
| 未使能 | `send()` 返回 `NotReady`,不发任何帧,也不补发使能 |
| 离线且未到重试间隔 | `send()` 返回 `NotReady` |

## 7. 验证清单

- `enable()` 后电机上力,`is_online()` 为真。
- 正常使能运行时 `feedback().state` 是 1 且 `feedback().fault` 是 0,不会被误判成故障。
- 手动转动,`position_rad` 与上位机读数一致,正负方向相同。
- `set_torque(core::Nm{1.0f})` 后 `feedback().torque_nm` 跟随。
- `disable()` 后电机卸力。
- 拔掉 CAN 线 100 ms 后 `is_online()` 变 `false`;插回后自动恢复。
