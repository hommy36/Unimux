# unitree_servo.hpp

宇树 J288/S288 数字舵机。单总线半双工,6 Mbps、8N1,20 字节命令,26 字节应答。

## 1. 接口

```cpp
struct UnitreeServoConfig
{
    std::uint8_t id{0U};               // 0~14,15 广播
    core::Duration online_timeout{std::chrono::milliseconds{100}};
    bool is_inverted{false};
};

class UnitreeServo
{
public:
    UnitreeServo(pal::UARTPort &uart, const UnitreeServoConfig &config) noexcept;

    void set_mit(core::Rad position, core::Radps velocity, core::Nm torque,
                 float kp, float kd) noexcept;
    bool set_torque(core::Nm torque) noexcept;
    bool enable() noexcept;
    bool disable() noexcept;
    [[nodiscard]] core::Status send() noexcept;
    bool poll(core::TimePoint now) noexcept;

    UnitreeServoFeedback feedback() const noexcept;
    bool is_online(core::TimePoint now) const noexcept;
};
```

所有位置、速度、力矩、刚度都是**转子端**量。输出端换算除以 `REDUCTION_RATIO = 288.35`。

## 2. 命令帧(20 字节)

| 字节 | 内容 |
|---|---|
| 0~1 | 帧头 `FE EE`,参与 CRC |
| 2 | id[3:0] + status[6:4] + timeout[7] |
| 3 | 保留 |
| 4~5 | 前馈力矩,uint16 小端 |
| 6~7 | 目标速度,uint16 小端 |
| 8~11 | 目标位置,uint32 小端 |
| 12~13 | Kp,uint16 小端 |
| 14~15 | Kd,uint16 小端 |
| 16~19 | CRC32,小端,覆盖前 16 字节 |

`status = 0` 锁定,`status = 1` FOC 闭环;`timeout = 1` 开启 1 s 超时保护。`disable()` 会把三个目标清零并置 `status = 0`。

**超时保护与自动恢复**:开启保护后,1 s 内收不到命令舵机会自己锁死输出,并在应答的字节 2 bit7 标记 `is_protect_triggered`。驱动在 `send()` 里检测到这个标志且当前处于使能态时,先补发一帧 `status = 0` 复位,再发当前目标帧,两帧在同一控制周期内完成,上层不需要额外调用。若上层已经 `disable()`,驱动不会擅自重新使能。

缩放(转子端):

| 量 | 原始值 |
|---|---|
| 力矩 | `Nm × 256000` |
| 速度 | `rad/s × 2.56 / 2π` |
| 位置 | `rad × 32768 / 2π` |
| Kp | `× 1280000` |
| Kd | `× 128000000` |

力矩原始值是 int16,所以前馈力矩上限约 0.128 Nm(转子端)。

## 3. 应答帧(26 字节)

| 字节 | 内容 |
|---|---|
| 0~1 | 帧头 `FC EE`,不参与 CRC |
| 2 | 模式 + 超时标志 |
| 3 | 壳体温度,int8,°C |
| 4 | 绕组温度,uint8,°C |
| 5 | 母线电压,0.5 V/LSB |
| 6~7 | 转子力矩,int16 |
| 8~9 | 转子速度,int16 |
| 10~13 | 转子位置,int32 |
| 14~17 | 故障码,uint32 |
| 18~19 | 输出编码器 13 位 + 警告码 3 位 |
| 20~21 | 保留 |
| 22~25 | CRC32,覆盖字节 2~21 |

驱动扫描 `FC EE` 帧头并校验 CRC,失败丢 1 字节重同步。故障码和警告码的位定义见说明书第十、十一节。

装配层把它转成 `MotorFeedback` 喂给 `module::Actuator` 时,`version` 要填
`feedback_version()`;不填则 Actuator 不做重复帧检查。

## 4. 典型用法

```cpp
UnitreeServo servo{uart_servo, {}};    // device_id 默认 0

servo.set_mit(core::Rad{1.0f}, core::Radps{0.0f}, core::Nm{0.02f}, 0.01f,
              0.0001f);    // 位置, 速度, 力矩, Kp, Kd

// 两帧都尝试发出,返回第一个失败状态
const core::Status status = servo.send();
if (!status.is_ok())
{
    // 串口发送失败
}

// 必须发送命令才会收到应答
servo.poll(clock.now());
const UnitreeServoFeedback fb = servo.feedback();
```

`send()` 之后要立刻 `poll()` 或由同一任务轮询,因为协议是半双工:发完命令舵机才回一帧。

## 5. CubeMX 前提

1. UART 波特率 6 Mbps,8 数据位、无校验、1 停止位。
2. 单总线需要半双工方向控制或外部收发器;`UARTPort` 只负责字节收发,方向切换归板级。
3. 同一总线最多 15 个舵机,ID 不能重复。
4. 6 Mbps 对 MCU 时钟和 UART 分频有要求,确认 `UART_BRR` 误差在 3% 以内。

## 6. 失败语义

| 情况 | 结果 |
|---|---|
| 应答不足 26 字节 | `poll()` 返回 `false` |
| 帧头或 CRC 不匹配 | 丢弃并继续扫描 |
| 舵机 ID 不匹配 | 由总线地址过滤,驱动不额外判断 |
| 未调用 `send()` | 舵机不会主动返回,`poll()` 永远失败 |
| 超时保护触发 | 应答 bit7 置位,`feedback().is_protect_triggered` 为真,下次 `send()` 自动复位 |

## 7. 验证清单

- 上电后 `send()` + `poll()` 能持续拿到应答,`is_online()` 为真。
- `disable()` 后舵机卸力,但仍有应答。
- 手转转子,`position_rad` 变化方向与 `is_inverted` 一致。
- 修改 ID 后旧 ID 不再应答。
- 断开信号线 100 ms 后 `is_online()` 为 `false`。
- 故意改坏一字节 CRC,`poll()` 不应把坏帧当成有效数据。
