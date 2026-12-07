# 20261209：Device 层驱动统一（不递增 API 版本）

本轮不递增 `UNIMUX_API_VERSION`,仍为 `20261209`:库当前没有外部调用方,
签名变化只影响库内与测试。语义约定变化逐条记在这里,外部工程接入前请先读一遍。

本轮只动 Device 层:四个电机驱动、两个 IMU、TOF、CAN 桥与对应文档、测试。

## 电机使能契约统一

四个驱动原来对「未使能」的含义不一致,现在统一成一条契约:
**未使能时 `send()` 不发控制帧、不补发使能;`disable()` 清零全部目标。**

达妙与灵足原来不满足这条,本轮改成未使能时 `send()` 直接返回 `NotReady`。
大疆与宇树现状就满足「不发控制帧」——大疆未使能时目标电流恒为 0,宇树 `disable()` 把 `status_` 置 0、`send()` 发的是锁定帧——所以未改,返回值也不变(宇树仍返回 `Ok`)。

| 设备 | 旧行为 | 新行为 |
|---|---|---|
| 达妙 | `send()` 不看 `is_enabled_`:在线直接发 MIT,离线按 `ENABLE_RETRY_INTERVAL` 补发 `enable()`,所以首次 `send()` 会自动使能 | 未使能时 `send()` 一律返回 `NotReady`,不发帧也不补发使能,**必须先调 `enable()`** |
| 达妙 `disable()` | 只清 5 个目标,`has_requested_enable_` 留着 | 额外清 `has_requested_enable_`,`disable()` 之后的 `send()` 不会把电机重新拉起来 |
| 灵足 | `send()` 不看 `is_enabled_`,任何时候都发 MIT 帧 | 未使能时 `send()` 返回 `NotReady`,不发帧 |
| 灵足 `disable()` | 只清 `kp` / `kd` / `velocity`,**保留位置与力矩** | 清零全部 5 个目标(位置、速度、力矩、Kp、Kd) |
| 大疆 / 宇树 | 现状即符合(大疆未使能时目标电流恒为 0,宇树发锁定帧) | 未改,`send()` 返回值也不变 |

- 最容易被忽略的是达妙:以前不调 `enable()` 也能靠 `send()` 把电机拉起来,现在不会。
  装配层如果依赖这个隐式使能,必须改成显式调 `enable()`。
- `disable()` 现在把 5 个目标全部清零,重新 `enable()` 之后不会带着上一次的目标值。
- 灵足 `send()` 顺带补上量程护栏:四个量程任一非正时返回 `InvalidArgument` 且不发帧,与达妙 `pack_mit()` 的护栏一致。量程为 0 会让量化结果变成 NaN,`std::lround(NaN)` 是未定义行为。
- 回归用例见 `Tests/Device/device_tests.cpp` 的 `test_motor_enable_contract()`。

## 达妙反馈帧 DATA[0] 高 4 位:状态字与故障码拆开

| 旧写法 | 新写法 |
|---|---|
| `fault = data[0] >> 4`,把状态字当故障字,已使能(raw == 1)会被读成「故障码 1」 | 拆成 `state` 与 `fault` 两个字段 |

- `state`:`raw == 1` 为 1(使能),其余为 0(失能)。
- `fault`:`raw >= 2` 才算故障码,0 表示无故障。
- 手册的码表:0 失能、1 使能;3/4/5 是校准与传感器类(「指示灯状态」一节),8~E 是电压、电流、温度、通讯丢失与过载(「反馈帧」一节);手册没有定义 2、6、7。
- 阈值取 2 而不是 8:3/4/5 也是真故障,取 8 会把它们漏报成「失能且无故障」。
- 判「有没有故障」用 `fault != 0`,判「电机在不在使能」用 `state == 1`;带故障码时 `state` 是 0。

## 型号参数:四家统一成 `*MotorType` 常量

### 灵足

| 旧写法 | 新写法 |
|---|---|
| `config.torque_max_nm = 120.0f;` | `config.type = RS00;` 或 `config.type.torque_max_nm = 120.0f;` |
| `RoboStrideMotorConfig{0x7F, 0xFD, timeout, false, 6, 50, 500, 5}` | `RoboStrideMotorConfig{EL05, 0x7F, 0xFD, timeout, false}` 或逐字段赋值 |

- 四个量程字段(`torque_max_nm` / `velocity_max_radps` / `kp_max` / `kd_max`)从 `RoboStrideMotorConfig` 移到新的 `RoboStrideMotorType`,`RoboStrideMotorConfig` 的首成员变成 `type{EL05}`。
- 提供 `EL05`、`RS00`、`RS00CANFD` 三个常量。`RS00CANFD` 量程与 `RS00` 相同,但走 CANFD 5 Mbps,本驱动只发 CAN 2.0 帧,用它之前要先加 CANFD 支持。
- 旧文档里的 RS03 / RS04 量程(±60 / ±120 Nm、±15 rad/s、Kp 0~5000、Kd 0~100)已删除:灵足四本手册只覆盖 EL05、RS00、RS00CANFD,没有这两个型号的参数表。代码里本来也没有 RS04 常量,以前是靠手改那四个字段实现的;现在没有对应常量,需要自己按手册填 `RoboStrideMotorType`。

### 宇树

- `UnitreeServoConfig` 新增首成员 `type{J288}`,位置聚合初始化要跟着改。
- 删除类常量 `UnitreeServo::REDUCTION_RATIO`(288.35),改用 `config.type.reduction_ratio`。
- 五个缩放系数(力矩、速度、位置、刚度、阻尼)从 .cpp 匿名 namespace 移到 `UnitreeServoType`;`J288` 与 `S288` 取值相同,手册不区分这两个型号。
- 位置缩放系数由旧字面量 `5215.378f` 改成 `32768 / (2π)`(手册 p.8「32768/2π 表示 1rad」,约 5215.189)。旧值与手册差 0.0036%,本轮顺带修正;速度系数 `2.56 / 6.283185307179586f` 与 `2.56 / (2 * core::PI)` 按位相同,没有变化。

### 大疆

`DJIMotorType` 末尾新增 `device_id_max{8U}` 与 `has_temperature{true}`,都带默认成员初始化器,既有 7 值位置聚合初始化仍可编译,但语义按型号变了:

- `M3508`(直连)力矩常数 0.3 → **0.02 N·m/A**(手册 A p.11)。带 19.2:1 减速箱的 `M3508P19` 仍是 0.3。
- `M2006`(C610)反馈帧 DATA[6] 是空字节,`has_temperature = false`,温度不再从 DATA[6] 取。
- `GM6020` 合法器件号只有 1~7(原来所有型号都按 1~8 校验),配 8 会被判为未配置。

### 达妙

- 量程数值没动,也**没有手册依据**:11 份手册只写「范围可由调试助手设定」,没有给任何默认值。
- `DM4310` / `DM4340` 里的 PMAX / VMAX / TMAX 必须与上位机(调试助手)一致,换电机或改上位机配置后必须自己改。
- 手册能确证的只有 Kp [0,500] 与 Kd [0,5],全系通用。

## 其它签名与实现变化

- 8 个构造函数补 `explicit`:`WS2812SPI`、`WS2812PWM`、`RoboStrideMotor`、`UnitreeServo`、`MCP25625`、`RC`、`BMI088`、`ICM45686`。原来靠隐式转换的写法不再编译。
- 3 个 CAN 电机类(`DaMiaoMotor` / `DJIMotor` / `RoboStrideMotor`)不再显式 `= delete` 移动构造与移动赋值,只保留拷贝构造与拷贝赋值。声明了拷贝构造后移动操作本就不会隐式生成,实际仍然不可拷贝也不可移动,只是少两行噪声。
- 字节序解码与量化 helper 抽到 `unimux/device/detail/codec.hpp`(`unimux::device::detail`):`decode_u16_le` / `decode_i16_le` / `decode_u16_be` / `decode_u32_le` / `decode_i32_le` / `decode_u24_le` / `float_to_uint` / `uint_to_float`。这是 Device 内部头,外部工程不要直接依赖。量化取整统一用 `std::lround`。
- `tof_sense` 的校验和改用 `unimux::algorithm::sum8`(Device 允许使用 Algorithm 的纯计算工具),`unimux_device` 现在链接 `unimux_algorithm`。
- `bmi088` / `icm45686` / `mcp25625` 的寄存器地址常量统一加 `REG_` 前缀,魔数改具名常量;`9.80665f` 与本地 `PI_F` / `TWO_PI` 统一到 `core::GRAVITY` / `core::PI`。这些都在 .cpp 内部,不影响外部。

## 尚未实机验证

- 宇树超时保护复位:手册 p8 写「需要控制位发 0 清除」,本驱动发 `status = 0`,`is_protect_triggered` 可能仍为 1。接入前先实机确认。
- 达妙 PMAX / VMAX / TMAX 的实际值要实机读寄存器才能确定(帧 ID `0x7FF`、`0x33` 读 0x15 / 0x16 / 0x17)。

## 文档

- 设备文档与代码的 6 处矛盾已修:`xd_power_meter.md`、`tof_sense.md`、`can_router.md`、`mcp25625.md`、`bmi088.md`、`docs/device/README.md`。
- 4 份电机 md 已按本轮改动同步,`docs/device/README.md` 新增「代码约定」小节,`docs/README.md` 的依赖方向补上 Algorithm。
- `docs/api/` 是 doxygen 生成物,本轮没有重新生成,里面仍是旧签名。
