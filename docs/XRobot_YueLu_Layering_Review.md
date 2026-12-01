# XRobot、跃鹿框架与 Unimux 全量重写的分层建议

研究日期：2026-11-15；架构建议修订：2026-11-16。本文面向 C++20 全量重写，不要求兼容旧接口；只提出架构建议，不修改固件实现。

## 1. 结论与版本范围

值得学习，但需要分别学习它们解决得较好的问题：

- **XRobot 1.0：设备、功能子系统、整车装配的职责区分，以及独立的操作系统适配。**
- **XRobot 2.0 / LibXR：硬件接口与平台实现分离，模块描述、配置和装配工具独立。**
- **跃鹿 basic_framework：应用间通过命令/反馈通信，应用内部通过实例组合和回调使用驱动。**
- **Unimux 应进一步明确：对象所有权、线程执行权、数据有效期、故障策略和构建依赖。**

不能只复制目录结构。`extern` 减少、模板增多、类增多，都不能单独证明架构已经解耦。

本次查看的版本如下，避免将不同代际混在一起：

| 对象 | 查看范围 | 说明 |
|---|---|---|
| XRobot 1.0 | 官方 `archive/XRobot1.0`，`2493f47262d6c21dc5a4d734e6477d31934adace` | 读取目录、Hero 装配、底盘、电机、CMD、FreeRTOS Thread 等源码 |
| 本地 XRobot 2.0 | `15bff04`，2026-04-29，`XRobot2.0` | 当前本地副本主要是 Python 模块管理及入口生成工具；不是旧版 C++ 目录架构 |
| LibXR | 官方 master 快照 `5161373dbe6d9d9fb1904d90e0ebd4344a44047a` | 读取抽象 CAN、STM32 实现、消息接口和 CMake；未审计整个库的并发正确性 |
| 跃鹿 basic_framework | 本地 master，`1a136eb`，2026-09-07 | 读取架构文档、robot、chassis、CAN、电机、daemon、message_center |
| 跃鹿 powerful_framework | Gitee master，`350b1f24f848a025e701750241093b8524095f3e` | 读取公开目录、TaskManager 和 SAL CAN；该快照的 app、部分算法及文档为空，不能据此确认 README 所述完整新版能力 |

本地路径：`D:/RoboMaster/Framework/opensource/XRobot` 与 `D:/RoboMaster/Framework/opensource/basic_framework`。以下分析区分实际源码、文档描述和针对 Unimux 的建议。

## 2. XRobot 1.0：最值得借鉴的是对象组合层次

其 README 和实际目录区分：

```text
hw/bsp          开发板、底层外设封装和入口
src/system      FreeRTOS / Linux / None 等系统适配
src/component   控制、滤波、混合器等可复用组件
src/device      电机、传感器、遥控器等设备
src/module      底盘、云台、发射机构等功能子系统
src/robot       将模块和设备组成具体机器人
```

这里的 `module` 主要是底盘、云台这样的功能子系统。跃鹿的 `modules` 则包括驱动、算法和消息中心。两者同名目录的抽象级别不同，不能直接对照。

### 2.1 Robot 是明确的装配位置

Hero 类直接拥有 CMD、BMI088、CAN、裁判系统和底盘、云台、发射等成员，参数集中组织后传给各模块。它展示了一个很实用的思想：**完整机器人本来就需要了解具体设备，把这些知识集中到装配处即可。**

针对 Unimux，可由固件中的 `Robot` / `Composition` 持有实际对象，通过构造参数传引用或窄接口。不必把总线、传感器、电机、底盘全部导出成全局变量，也不必为消灭全局变量而引入全局对象查找器。

### 2.2 电机设备和控制器可以分开

所读底盘实现分别创建 `SpeedActuator` 与 `Motor`：底盘读取电机反馈，执行控制器，再设置电机输出。它比“每种电机类都包含一套通用三环 PID 和各种业务控制模式”更容易复用。

Unimux 建议拆成：

```text
DjiCodec          编解码协议
DjiMotor          设备反馈、命令及设备状态
DjiTxGroup        共享 CAN 帧的组包与提交
VelocityLoop      控制算法，显式输入 feedback/reference/dt
具体子系统         决定控制目标、输出限制与停机策略
```

驱动可以实现硬件固有保护和命令范围检查；整车失联后的模式选择、解除停机权限和联动策略应由上层明确决定。

### 2.3 System 与 BSP 是两个方向的适配

XRobot 为 FreeRTOS、Linux 等分别提供 Thread、Queue、Semaphore 等实现。这与 CAN、SPI、GPIO 的硬件适配不是同一个维度。

Unimux 当前不必实现所有平台，但应把 STM32 外设适配和 FreeRTOS 执行机制分开。纯算法和可单步运行的功能逻辑不应因包含一个公共头文件就获得 HAL、FreeRTOS 和整车头文件依赖。

### 2.4 旧版也有不建议照搬的部分

所读源码存在以下情况：

- 底盘构造函数分配对象、注册事件，并创建线程和 UI 定时器。功能对象与执行方式绑在一起，初始化阶段也会出现运行副作用。
- 底盘类同时处理控制、裁判系统、电容和 UI。基础控制功能与展示策略的修改相互影响。
- `component` README 描述为硬件无关数学运算，但实际 `comp_cmd.hpp` 含控制源选择、整车命令、事件路由和静态 `self_`。目录语义并未完全一致。
- 使用消息框架并不意味着没有隐藏依赖：字符串话题名称、CMD 单例和静态电机发送缓存，都需要额外追踪所有权与并发访问。
- FreeRTOS Thread 封装中可见直接把参数交给 tick API 的实现。统一 API 名称后，时间单位、超时、ISR 语义仍需逐项核实。

因此，Unimux 借鉴其组合关系，同时将功能逻辑的 `step()` 与启动线程的适配器分离。对象先构造，再初始化硬件，最后启动调度。

## 3. XRobot 2.0 / LibXR：学习接口边界和装配工具，分清职责

### 3.1 抽象硬件接口不等于 STM32 包装类

所读 LibXR 中，通用 `CAN` 提供虚接口，`STM32CAN : public CAN` 实现它；STM32 专用头中的 HAL 句柄留在具体实现侧。

对你当前 CAN/MCP25625 的结构，这个思路很直接：

```text
Motor ──依赖──> CanPort
Stm32Can ──实现──> CanPort
Mcp25625Can ──实现──> CanPort，同时依赖 SpiPort
```

公共 CAN 接口不再包含 MCP25625 头文件，也不再让每一个原生 CAN 对象携带外置控制器的状态与队列。

这里画的是源码依赖关系。运行时从 HAL 回调进入接口，再通知设备，不意味着底层头文件必须包含上层具体设备。

### 3.2 模块代码、模块描述、装配配置分离

本地 XRobot 2.0 模板有硬件需求、构造参数和依赖描述；生成器根据 YAML 创建静态模块实例，并生成监控入口。

这对“同一套设备库支持不同机器人/不同板卡”的价值，是把选择和连接集中到装配配置，而不是在所有驱动中散布项目宏。

不过，Unimux 第一版宜先手写清楚的 C++ 装配。等接口与对象生命周期稳定，再考虑配置生成。代码生成会固定既有设计，也会放大尚未解决的设计问题。

本地生成器按配置中的实例顺序输出构造语句；不要据此推断已经获得完整的对象依赖拓扑校验。模块包依赖、对象初始化依赖和实时数据流依赖是三个不同问题。

### 3.3 HardwareContainer 的适用边界

模板展示了从 `HardwareContainer` 按名称寻找硬件的方式。这便于通用模块适配板卡，但也可能隐藏对象实际需要哪些能力。

Unimux 推荐在装配阶段完成查找或映射，然后向核心对象注入明确依赖：

```cpp
ImuDriver(SpiPort& spi, OutputPin& chip_select, Clock& clock);
```

避免所有类都保存完整容器，并在运行中任意索取其他模块。构造函数签名应能帮助阅读者看见依赖。

### 3.4 C++20 基线与并发能力需要独立判断

所读 LibXR 的 CMake 明确要求 C++20。当前 Unimux 已接受 C++20，因此标准版本本身不再是采用障碍；仍需检查 ARM 工具链的标准库支持、代码体积、资源寿命和具体依赖，不能由标准版本一致推断可直接集成。

所读 LibXR 消息接口区分同步、队列等订阅形式，并有时间戳、发布路径同步、初始化分配和外部缓冲区生命周期约束。这种**把通信语义写清楚**的做法值得学习。但本次没有完整核实全部底层实现和目标平台行为，不把它表述为已经验证的全面线程安全保证。

## 4. 跃鹿：学习纵向组合与横向通信的区分

basic_framework 的主结构可以概括为：

```text
application     CMD、底盘、云台、发射等应用
modules         电机、IMU、算法、通信及健康监视等能力
bsp             外设服务、实例注册及回调分发
HAL             厂商实现
```

### 4.1 同级应用交换命令与反馈

CMD 解释遥控器或上位机输入，产出底盘命令；底盘订阅命令，管理自己使用的电机。这样 CMD 不需要取得底盘内部 PID 或电机数组。

Unimux 可以学习通用消息机制，但 `ChassisCommand` 等具体机器人业务消息应由固件或对应可复用子系统包定义，不能为了消息共享又让通用通信库包含整车头文件。

### 4.2 下层通过实例与回调提供服务

CAN 配置中传入回调及所属实例信息，电机注册自己的解析函数。CAN 不需要知道 DJI 电机结构体的全部定义。

C++20 可以用有明确生命周期的回调对象表达这一点。简单情形下使用函数指针加上下文即可；需要捕获或通用包装时，评估 `std::function` 的分配、对象大小及调用上下文。

回调要额外规定：发生在 ISR 还是任务、是否允许阻塞、数据指针可使用多久，以及对象销毁前是否能安全注销。换成 lambda 并不会自动解决这些问题。

### 4.3 模块不等于线程

`robot.c` 的 `RobotTask()` 直接顺序调用 CMD 与底盘等步骤；线程入口和创建集中在 `robot_task.h`。这表明多个功能模块可以由一个周期任务驱动。

这个思想适合你，但具体实现应调整：任务句柄定义和任务函数实现放 `.cpp`，头文件只声明接口；通过调度代码决定周期和优先级。

还要注意，这份源码中 CMD 和底盘主要由同一个 RobotTask 顺序调用。不能因为这种用法可运行，就断定它的消息中心支持任意跨任务或 ISR 并发。

### 4.4 基础版消息中心不能直接解决跨任务通信

实际 `message_center.h/.c`：

- 通过字符串话题名和 `uint8_t data_len` 匹配消息，使用 `void*` 与 `memcpy` 搬运。相同大小的不同类型仍可能被误配。
- `QUEUE_SIZE` 为 1，满时移除旧消息再写入新消息。它适合某些最新状态，不适合必须逐条保留的事件。
- 发布和读取共同访问缓存、索引及 `temp_size`，相关函数中没有锁、原子或临界区保护。
- 注册时使用动态分配；所读路径未检查分配失败。
- 底盘读取命令时没有用返回值处理“没有新消息”，该段代码本身也没有消息时间戳和超时判定。

所以可借鉴“应用通过消息解耦”，但消息实现需要按你的线程模型重写。初始化期动态分配本身不是架构错误；重点是容量、失败路径、后续是否继续分配及生命周期是否清楚。

### 4.5 不照搬它的 modules 大分类和电机职责

跃鹿把算法、设备驱动、消息机制等都放在 modules 中，作为较小工程的组织方式容易理解，但对准备长期复用的 Unimux，仍需要内部职责划分。

所读 DJI 电机实现同时包含 PID、外部反馈指针、CAN 分组、健康监视，并硬编码 `hcan1/hcan2` 发送实例。它同样存在驱动和控制混合的问题，不能作为你当前电机类继续扩大职责的依据。

### 4.6 关于跃鹿新版 C++ 框架

basic_framework README 指向 powerful_framework，并描述了新的消息通信及跨任务保护等能力。但本次读到的公开 master 快照里，`Core/app/robot_task.hpp`、`robot_config.hpp` 和部分算法文件为空，TaskManager 仍有未完成内容。

SAL CAN 已使用类、`std::function`、`shared_ptr` 等表达，但公共配置仍直接暴露 STM32 HAL 句柄。它展示了一部分 C++ 封装尝试，不能仅凭语言特性推断已形成平台无关架构；也不能据基础版 README 宣称其完整消息系统已经核验。

## 5. Unimux 建议结构：采用 RM 常见的功能层次

2026-11-16 修订：源码研究结论保留；Unimux 的目录建议改为 BSP、Device、Module、Application 主结构。Core、Algorithm、System 为支撑分类，不再将八种职责全部建设为顶级架构层。详细顺序见[框架分层结构](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/框架分层结构.md)。

```text
Application / Robot      具体机器人业务、装配与任务安排
        ↓
Module                   可复用功能组合
        ↓
Device                   设备与对应协议
        ↓
BSP                      接口和硬件实现
        ↓
HAL / LL / CMSIS

支撑：Core、Algorithm、System
```

推荐库目录：

```text
Unimux/
├── Core/                错误、结果、时间值、单位、字节、回调
├── Algorithm/           数学、滤波、控制、估计、通用校验
├── BSP/
│   ├── Interface/       平台无关硬件能力
│   └── STM32/           HAL、IRQ、DMA、cache 的具体实现
├── Device/              Motor、Sensor、Input、Power、Lighting 等
├── Module/              通用采集、姿态估计、控制与健康协作，按需
├── System/              数据通道、FreeRTOS 适配和系统诊断
├── Tests/
└── third_party/

固件 User_File/
├── Application/         CMD、底盘行为、业务消息与控制协调
├── Robot/               对象创建、连接、初始化与启动
├── Board/               句柄、引脚和资源绑定
└── Task/                任务入口、周期、优先级及执行顺序
```

Device 与 Module 的区分借鉴 XRobot；应用横向交换命令/反馈、纵向通过实例调用下层能力借鉴跃鹿。不同参考框架没有统一命名标准，这是本项目的具体选型。

之前的 ports/platform 合入 BSP 内部，runtime/FreeRTOS 适配合入 System；设备 codec 放回对应设备目录，公共 CRC 放 Algorithm/Checksum。原 services 按复用程度放 Module 或固件 Application。

纯算法仍可直接调用，简单应用可直接使用设备，不添加空的模块转发层。BSP 接口不依赖具体设备，接口与 STM32 实现的源码边界仍然保留。

具体底盘机械状态机、比赛模式和上下板业务消息留在应用；确认跨工程复用后再提炼 Module，不提前把本车应用包装成通用框架。

## 6. 依赖规则与构建边界

| 部分 | 可以依赖 | 不应直接依赖 |
|---|---|---|
| Core | 标准基础设施 | HAL、FreeRTOS、设备、机器人 |
| Algorithm | Core、数学后端 | HAL、任务、实际设备、全局时钟 |
| BSP/Interface | Core | STM32 句柄、具体电机、MCP25625 实现 |
| BSP/STM32 | BSP 接口、HAL/LL/CMSIS | 整车模式、上层设备类型 |
| Device | BSP 接口、Core、按需算法 | 全局 Chassis、固定板卡句柄 |
| System | Core、必要时钟接口、OS 后端 | 具体机器人和业务消息实现头 |
| Module | Device、Algorithm、按需 System | 固定引脚、比赛专属策略 |
| Application/Robot | 所需模块、设备、系统及实际后端 | 不要求装配伪装为通用组件 |

构建可以先设 core、algorithm、bsp_interface、bsp_stm32、system、device、module 等少量 target。实际依赖决定拆包，不要求目录与库一一对应。

按层重写顺序为：构建约定 → Core → Algorithm → BSP → System → Device → Module，应用集成单独安排。BSP 阶段内完成接口与实现，设备阶段内完成对应 codec。

验证边界时看：纯算法能否脱离 HAL/FreeRTOS 编译，设备能否接假端口，公共头是否泄露平台类型，替换板卡时修改是否集中。库不修改父工程 FreeRTOS 编译选项，内核配置由固件显式完成。

## 7. 减少 extern：先确定访问方式，再选择通信工具

| 关系 | 优先方案 | 需要写清楚的约束 |
|---|---|---|
| 同任务内调用 PID、运动学 | 引用、参数、返回值 | 单位、dt、输入有效性 |
| 设备使用总线 | 注入端口引用或明确的总线会话 | 总线仲裁、异步缓冲区生命周期 |
| 其他任务读取姿态/遥控状态 | 最新快照或容量 1 的覆盖邮箱 | 复制同步、时间戳、序号、有效期 |
| 模式请求、一次性动作 | 有界事件/命令队列 | 满队列策略、顺序、确认与超时 |
| 高频连续采样 | 有界队列/环形缓冲 | 生产者数量、消费者数量、丢样统计 |
| DRDY/DMA 完成 | ISR 安全通知与数据交接 | 通知只是唤醒，数据仍需正确同步 |
| 一个反馈供多个独立子系统使用 | 按需使用类型化发布订阅 | 每个订阅者的缓冲、执行上下文及失效处理 |

示意数据流：

```text
RemoteDriver → InputSnapshot → CommandMapper → ChassisCommand
                                                ↓
                                            ChassisStep
                                                ↓
                                      VelocityLoop → Motor

ImuDriver → SampleQueue → Estimator → AttitudeSnapshot
```

`CommandMapper` 不直接修改全局底盘内部状态，Estimator 不公开自己的内部滤波状态给多个任务修改。

通道可以由固件 Robot 装配对象拥有，向两端分别传入只发布或只读取的句柄。`LatestSnapshot<T>`、`EventQueue<T, N>` 等名字只是建议契约，不是 C++20 标准设施。

实现时注意：

1. 先规定每份可变状态由哪个任务写。对象持有者和执行其成员函数的任务需要分别说明。
2. 最新状态也必须保证完整复制；容量为 1 和加 `volatile` 都不会自动防止读到一半新一半旧的数据。
3. 有界 SPSC 队列必须满足真正的单生产者、单消费者条件；多个发布线程不能未经设计共享一条 SPSC 入队路径。
4. 超时处理看消息采集时间或明确规定的发布时间，不能把“任务读过一次”当成数据仍然新鲜。
5. 普通多字段结构不要直接套非原子 seqlock；应使用在目标 C++ 内存模型和平台下正确的同步方案。
6. 发布订阅只移除了直接对象依赖，消息类型、单位、话题身份、时序和容量仍是依赖，必须公开。

HAL 的 `extern "C"` 桥接和厂商生成的外设句柄不是本次架构问题的核心。应消除的是跨模块任意读写的业务全局对象。把这些对象改为 namespace 静态变量或 singleton，不会改变访问关系。

## 8. 建议优先确定的六项设计

1. **平台接口**：CanPort、SpiPort、Clock 先定最小能力、错误和异步生命周期。
2. **算法输入输出**：PID/AHRS 等只接收值、参数和 dt，算法核心不读取真实外设。
3. **设备职责**：协议、设备状态、控制环、共享发送组分别建立边界。
4. **所有权与执行权**：谁持有对象，谁修改对象，谁负责恢复，逐项明确。
5. **消息契约**：状态与事件分开，明确时间戳、容量、超时和溢出行为。
6. **装配与启动**：构造 → 配置校验/硬件初始化 → 建立连接 → 启动任务，失败时不启动不完整系统。

在这些规则成立后，再决定模板还是虚接口、是否需要代码生成、是否拆成更多 package。现代 C++ 可以把规则表达得更清楚，但规则本身必须先存在。

## 9. 源码索引

### XRobot 1.0 官方归档

- [架构说明与目录职责](https://github.com/xrobot-org/XRobot/blob/2493f47262d6c21dc5a4d734e6477d31934adace/README.md#L84)
- [Hero 的对象组合](https://github.com/xrobot-org/XRobot/blob/2493f47262d6c21dc5a4d734e6477d31934adace/src/robot/hero/robot.hpp#L16)
- [底盘的控制器、电机、订阅、线程与 UI 初始化](https://github.com/xrobot-org/XRobot/blob/2493f47262d6c21dc5a4d734e6477d31934adace/src/module/chassis/mod_chassis.cpp#L44)
- [CMD 的控制源、命令类型及静态入口](https://github.com/xrobot-org/XRobot/blob/2493f47262d6c21dc5a4d734e6477d31934adace/src/component/comp_cmd.hpp#L7)
- [FreeRTOS Thread 适配](https://github.com/xrobot-org/XRobot/blob/2493f47262d6c21dc5a4d734e6477d31934adace/src/system/FreeRTOS/thread.hpp)

### XRobot 2.0 与 LibXR

- [本地模块模板](D:/RoboMaster/Framework/opensource/XRobot/src/xrobot/ModuleCreator.py:16)
- [本地入口生成器](D:/RoboMaster/Framework/opensource/XRobot/src/xrobot/GenerateMain.py:395)
- [LibXR CAN 接口](https://github.com/Jiu-xiao/libxr/blob/5161373dbe6d9d9fb1904d90e0ebd4344a44047a/src/driver/can.hpp)
- [LibXR STM32 CAN 实现声明](https://github.com/Jiu-xiao/libxr/blob/5161373dbe6d9d9fb1904d90e0ebd4344a44047a/driver/st/stm32_can.hpp)
- [LibXR 消息主题](https://github.com/Jiu-xiao/libxr/blob/5161373dbe6d9d9fb1904d90e0ebd4344a44047a/src/middleware/message/topic.hpp)
- [LibXR C++ 标准要求](https://github.com/Jiu-xiao/libxr/blob/5161373dbe6d9d9fb1904d90e0ebd4344a44047a/CMakeLists.txt#L5)

### 跃鹿

- [basic_framework 官方仓库](https://github.com/HNUYueLuRM/basic_framework)
- [本地底盘的发布订阅注册](D:/RoboMaster/Framework/opensource/basic_framework/application/chassis/chassis.c:138)
- [本地 RobotTask 的执行顺序](D:/RoboMaster/Framework/opensource/basic_framework/application/robot.c:48)
- [本地消息定义与队列容量](D:/RoboMaster/Framework/opensource/basic_framework/modules/message_center/message_center.h:19)
- [本地消息读写实现](D:/RoboMaster/Framework/opensource/basic_framework/modules/message_center/message_center.c:84)
- [本地 CAN 实例与回调](D:/RoboMaster/Framework/opensource/basic_framework/bsp/can/bsp_can.h)
- [powerful_framework 的已检查快照](https://gitee.com/hnuyuelurm/powerful_framework/tree/350b1f24f848a025e701750241093b8524095f3e)

### 当前 Unimux 的对应问题

- [公共 CAN 头包含 MCP25625 实现](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/Inc/CAN_BSP.h:15)
- [PID 头依赖 main.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/Inc/PID.h:9)
- [平台依赖传播和修改 FreeRTOS 编译选项](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/CMakeLists.txt:71)

本文是架构研究，没有对参考工程进行完整编译、运行或实时性测试。
