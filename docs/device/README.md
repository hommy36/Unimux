@page device Device 层结构

Device = 芯片驱动与协议。依赖 `Core` 与 `Pal/Ports`，不出现平台宏、不 include HAL 头。

## 一条判据：按装配图里的角色分

不按「跑在什么介质上」分，也不按「测什么物理量」分，按**它在板级装配图里扮演什么角色**：

| 角色 | 目录 | 可检查的特征 |
|---|---|---|
| 用一条 Port **造出另一条 Port** | `Bridge/` | `public 继承 pal::XxxPort` |
| 消费 Port，对上给**注册表 / 出口** | `Link/` | 不继承 Port，也不产出物理量 |
| 消费 Port，对上给**物理测量** | `Sensor/<能力>/` | 产出一个 Sample / State |
| 消费 Port，对上给**物理动作** | `Actuator/<类型>/` | 产出一条命令 |

## 目录

```
Device/
  Sensor/                    测量：数据从设备流向框架
    Motion/                  motion.hpp + bmi088 icm45686 motion_collector
    Distance/                tof_sense
    Power/                   xd_power_meter
    Input/                   rc
  Actuator/                  执行：框架流向设备
    Motor/                   motor.hpp + dji damiao robostride unitree
    Led/                     ws2812
  Bridge/                    用一条 Port 造另一条 Port
    mcp25625                 SPI -> pal::CANPort
  Link/                      消费 Port 的组件
    can_router               帧 -> handler 注册表
    vofa                     数据 -> 遥测出口
```

## 三条规则

**1. 目录回答「放哪」，契约回答「怎么换」。**

目录先建，哪怕只有一个文件——它回答的是「下一个同类设备放哪」。

契约头（`motion.hpp` / `motor.hpp`）只在**能力被第二个实现复用时**才抽。一个实现就抽接口是投机：接口形状应该是被两个真实用例逼出来的，不是猜的。

当前对照：

| 目录 | 实现数 | 契约头 |
|---|---|---|
| `Sensor/Motion/` | bmi088、icm45686（+ 待加 mag） | ✅ `motion.hpp` |
| `Actuator/Motor/` | dji、damiao、robostride、unitree | ✅ `motor.hpp` |
| `Sensor/Distance/` | tof_sense | ❌ 等第二个测距驱动 |
| `Sensor/Power/` | xd_power_meter | ❌ 等第二个电源计 |
| `Sensor/Input/` | rc | ❌ 等第二个输入设备 |
| `Actuator/Led/` | ws2812 | ❌ |
| `Bridge/` `Link/` | — | 不需要契约 |

**2. 协议不是目录。**

DBUS / SBUS、CAN / EtherCAT、蓝牙 / 2.4G 都是**实现细节或对端的事**，不是分类依据：

- 同一类设备的协议变体 → 一个文件里的枚举或子类（如 `RCProtocol`）。
- 用一条 Port 造另一条 → `Bridge/`（EtherCAT ESC 和 `mcp25625` 对称）。
- 协议栈跑在 MCU 里 → `Pal/Platform/`，和 `stm32_usb_cdc` 同级。

**3. 每层只依赖下一层。**

`Sensor/` 与 `Actuator/` 之间不互相 include；`Bridge/` 不认识 `Sensor/`；`Link/` 只认 `Ports`。
`Module/` 消费 `Sensor/` 与 `Actuator/` 的**契约类型**（`MotionSample`、`MotorFeedback`），不 include 具体型号。

## 新加一个设备时

1. 它给什么？测量 → `Sensor/<能力>/`；动作 → `Actuator/<类型>/`；造 Port → `Bridge/`；组件 → `Link/`。
2. 目录已存在就直接放；不存在就新建，并按第 1 条决定要不要抽契约。
3. 更新 `CMakeLists.txt` 的源文件列表（显式列出，不用 GLOB）。
4. 在 `docs/device/` 下写一篇同名 md。

## 已知遗留

`Module/Actuator/` 与 `Device/Actuator/` 同名但含义不同（前者是执行器控制律，后者是执行设备）。这是两个层各自的分类轴，不冲突；找文件时看路径前缀即可。

## 文档索引

@subpage md_docs_2device_2bmi088

@subpage md_docs_2device_2can__router

@subpage md_docs_2device_2damiao__motor

@subpage md_docs_2device_2dji__motor

@subpage md_docs_2device_2icm45686

@subpage md_docs_2device_2mcp25625

@subpage md_docs_2device_2motion__collector

@subpage md_docs_2device_2rc

@subpage md_docs_2device_2robostride__motor

@subpage md_docs_2device_2tof__sense

@subpage md_docs_2device_2unitree__servo

@subpage md_docs_2device_2vofa

@subpage md_docs_2device_2ws2812

@subpage md_docs_2device_2xd__power__meter
