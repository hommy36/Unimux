# Unimux 逐文件审查与 C++17 全量重写方案

> 2026-11-16 更新说明：本文保留原审查时的缺陷证据和 C++17 接口草案，属于历史审查记录。当前重写采用 C++20、RM 常见的 Core / Algorithm / BSP / System / Device / Module 组织方式；目录、模块归属及逐层实施顺序以[框架分层结构](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/框架分层结构.md)为准。本文第 7、8、10 节中的旧目录与标准限制不再作为当前实施要求。

审查日期：2026-11-15。外层工作区 HEAD：`1f59ca5`（用于定位审查环境，不表示库文件全部由该提交跟踪）。审查对象：当前 `Unimux` 原有的 128 个文件，包含两个隐藏配置文件，完整索引见附录。

## 1. 本文的前提与结论

**建议重写 Unimux，但重写的中心应该是资源所有权、错误契约、采样时间和模块边界，然后才是现代 C++ 语法。** 目前的问题不只是命名和 `extern`：部分对象可以破坏自身不变量，部分发送过程丢失错误，部分协议和运行策略混在一起，还有可直接定位的功能缺陷。

本方案按照你的最新要求：**全部重写，不兼容旧 API、旧目录、旧初始化方式或旧继承体系。** 不设计兼容包装器，不要求新代码维持旧调用行为。以下提到保留的算法依据、协议向量和测试场景，是验证材料，不是兼容性要求。

本次交付是审查与设计文档，没有实施源码重写。范围限于 Unimux，不展开 User 层，也不把两份学长工程作为当前缺陷的证据。截图、现有 README 和源码注释是待审查资料，其中关于未来实现的文字不自动视作本次修改指令。

审查同时区分“这个文件需要换接口”和“这个算法本身已经错误”。例如 Statistics、PWM、ADC/I2C 的不少边界检查，以及传感器恢复测试，已经有实际价值，不应为了全量重写而否定这些设计依据。

### 1.1 如何阅读问题等级

| 标记 | 含义 |
|---|---|
| P0 | 直接影响执行器安全语义、破坏内存等，重写验收前必须有明确测试 |
| P1 | 确定的功能错误或重要可靠性问题 |
| P2 | 接口、依赖、可维护性和平台适配问题 |
| P3 | 文档、一致性或可选优化 |
| 确认 | 代码路径可以直接证明，部分另有主机复现 |
| 条件 | 在明确的并发方式、配置或硬件条件下发生，不表示当前固件已经触发 |
| 设计 | 现有契约可以工作，但不适合新架构 |
| 待验证 | 需要协议手册、独立数学参考或实机数据，不能当作已确认 bug |

“确认”不等于已经上板复现；本文没有进行硬件擦写、电机运行或示波器验证。

### 1.2 优先处理的问题

| 问题 | 证据入口 | 影响与新设计要求 |
|---|---|---|
| H7 Flash 写入未复制输入数据，P1／确认 | [BSP/Src/Flash_BSP.cpp:203](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/Src/Flash_BSP.cpp:203) | 缓冲区从目标 Flash 地址复制，而不是从 `data` 复制；新存储驱动必须逐编程单元核对实际数据 |
| RS485 忙时重入拉低 DE，P1／确认 | [BSP/Src/RS485_BSP.cpp:36](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/Src/RS485_BSP.cpp:36) | 第二次发送失败会破坏正在发送的第一帧；取得发送所有权后才能切换 DE |
| WS2812 非法灯数可越界，P0／确认 | [Device/Actuator/WS2812/Src/WS2812.cpp:62](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Actuator/WS2812/Src/WS2812.cpp:62) | `init()` 失败后 `set_pixel/set_all/clear/show` 仍依赖非法计数；对象必须始终保持容量不变量 |
| 达妙失能意图不能保持，P0／确认 | [Device/Actuator/Motor/Src/Motor_DM.cpp:154](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Actuator/Motor/Src/Motor_DM.cpp:154) | 后续离线重试、恢复反馈可自动使能；期望状态必须独立于在线状态 |
| Kalman 自引用对象允许默认复制，P1／确认且复现 | [Algorithm/Inc/KalmanFilter.h:93](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/Inc/KalmanFilter.h:93) | 副本矩阵描述符仍指向原对象数组；使用无内部悬挂指针的值类型，或禁止移动复制 |
| EXAMEN UART 订阅连发丢指令，P1／确认路径 | [Device/Modules/Src/EXAMEN_AHRS.cpp:256](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Modules/Src/EXAMEN_AHRS.cpp:256) | 异步 UART 无发送队列，连续订阅与启动命令可能返回 busy，被调用方忽略 |
| PID 非法周期可输出 NaN，P1／确认且复现 | [Algorithm/Src/PID.cpp:57](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/Src/PID.cpp:57) | 配置与单步输入均须检查，失败不得提交污染状态 |
| RC 可配置帧长与固定索引不一致，P1／确认 | [Device/Comm/Src/RC.cpp:20](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Comm/Src/RC.cpp:20) | 缺少长度约束会导致非法索引、读取非当前帧数据；SBUS 长度应为协议常量 |

## 2. 全库共同问题：先解决这些，再讨论语法

### 2.1 依赖方向混乱

1. 算法 PID 依赖 `main.h`；多个设备头直接依赖 STM32 GPIO、HAL、CMSIS-RTOS。纯算法和协议因此很难脱离板级工程编译。
2. `CAN_BSP.h` 包含设备层 MCP25625，BSP 反向依赖 Device；原生 CAN 对象还携带一个 MCP25625 成员及其队列。
3. AHRS 实现 `.cpp` 为获得状态枚举包含上层总包装头，结果间接引入其他全部后端与 CMSIS 数学头。
4. `CMakeLists.txt` 直接修改调用方 `FreeRTOS` target，把 TaskMonitor 强行塞进内核编译；库的依赖已经越过自己的边界。
5. `BoardComm` 的摩擦轮标志、上下板目标角属于具体机器人协议，不适合作为通用底层库固定能力。

新架构要求：算法只依赖基础数值类型；协议只依赖字节、帧和协议类型；设备只依赖传输端口与时间接口；STM32/FreeRTOS 只能在适配层出现。

### 2.2 对象存在不代表资源有效

SPI、UART、EXTI 等注册式接口的空句柄、重复注册、容量、生命周期约束不统一。某些对象构造后处于“看起来存在、调用就失败”的状态；硬件对象默认复制还会复制句柄、状态和注册关系。

新规则：

- 纯数据与纯算法状态优先采用可复制值类型。
- 外设、DMA 通道、IRQ 路由、异步传输拥有者默认不可复制、不可移动。
- 构造仅保存依赖；显式 `bind()/start()` 返回错误。配置失败后也必须保持所有方法内存安全。
- 静态生命周期是可以接受的嵌入式约束，但应写在接口中，并通过冻结注册表、删除移动复制等方式落实。
- 允许动态注销时，必须先停止硬件、屏蔽或解绑回调、等待在途操作结束；不能只删一个指针。

### 2.3 状态、数据与运行策略混用

`is_online()`、帧计数、数据有效性、初始化成功、恢复成功没有统一定义。某个温度包到达，不能证明陀螺数据仍然新鲜；收到一份旧队列数据，也不能按解析时刻宣布“刚采样”。

新接口要区分：传输连通、设备已配置、某测量量有效、采样时间、接收时间、发布序号、恢复世代。在线超时属于健康策略，不能替代每份数据自己的时间与有效位。

### 2.4 错误信息丢失

`void init()`、`void set_params()`、`bool transmit()` 的含义很杂，设备又经常忽略返回值。队列接收成功不等于总线发送成功，总线发送成功不等于设备执行成功。

新 API 明确三个阶段：`try_submit()` 是否接收请求；完成事件表明传输结果；协议应答表明设备结果。实时路径不用日志字符串代替错误码，也不使用一个长期“last_error”替代本次操作返回值。

### 2.5 并发契约不统一

不能简单地把 `volatile` 全改成 `atomic` 就宣布完成。必须先回答：谁写状态、谁读状态、回调在 ISR 还是任务、哪个 IRQ 能打断哪个临界区、是否支持重入。

现有 ADC/I2C README 已规定单任务所有权、调用方互斥与 ISR 回调，这是有效约束。新库应把同样清楚的契约扩展到全部驱动，而不是假定所有对象都天然线程安全。

### 2.6 全局名称、宏和编译配置

- `PID/ADC/SPI/CAN/IMU/Motor` 等全局名字容易冲突；使用 `thm::control::Pid`、`thm::stm32::SpiBus` 等命名空间。
- `__PID_H__` 等双下划线标识符属于保留命名空间，换普通 include guard 或 `#pragma once`。
- 公共 `#undef ADC`、`#undef PI` 会影响包含者；通过改名、依赖隔离解决，不在公共头修改第三方宏。
- 库内存在 `.member = value` 指定成员初始化，包括电机型号、RC 和 VOFA 等。**这是 C++20 语法，不属于标准 C++17**；GCC 扩展接受不等于标准合规。
- 配置宏影响类布局时必须对整个依赖链一致，不能只在某个 `.cpp` 私有地切换。

## 3. Algorithm：逐模块、逐文件问题清单

以下每个小节同时覆盖头文件声明和对应实现。附录提供所有文件的绝对路径链接；“证据”链接指向具体实现位置。

### 3.1 CRC.h / CRC.cpp

文件：[Algorithm/Inc/CRC.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/Inc/CRC.h)、[Algorithm/Src/CRC.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/Src/CRC.cpp)。

- P1／条件：CRC8 计算函数在长度非零时不检查空指针；CRC16 的空指针处理则返回一个也可能是正常结果的值，失败契约不一致。证据：[Algorithm/Src/CRC.cpp:75](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/Src/CRC.cpp:75)。
- P2／设计：只读缓冲没有统一 `const`，长度和字节类型不统一；“计算”“附加”“校验帧”三种职责混用原始指针。
- P2／设计：CRC 名称没有完整表达多项式、反射、初始值、最终异或与帧尾顺序，跨协议复用容易选错。
- P3／契约：CRC8 append/verify 对短帧的限制是当前协议约束，不是所有 CRC8 的数学限制，不能宣传为通用实现的必要条件。

重写：`thm::protocol::crc8(ByteView, Crc8Model)`、`crc16` 为纯函数；帧尾附加另用 `MutableByteView` 返回已写长度或 `BufferTooSmall`。固定协议用 `inline constexpr` 模型；查表可 `constexpr std::array`。空视图长度为零有定义，非零长度空指针由视图契约禁止。验收用独立已知向量、空负载、短帧、位翻转和尾部顺序测试。

### 3.2 Unit.h

文件：[Algorithm/Inc/Unit.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/Inc/Unit.h)。

- P2／设计：目前是裸 `float` 的转换函数，调用点仍能把度、弧度、转速和角速度混用。
- P2／设计：没有区分转子坐标与输出轴坐标；单靠单位转换不能避免减速比重复应用。
- P3／设计：常量和函数没有统一库命名空间；现有 `constexpr` 换算本身可以作为公式核对依据。

重写：先采用小范围强类型 `Radians`、`RadiansPerSecond`、`Amperes`、`NewtonMeters`、`Seconds`，构造显式，转换命名清楚。转子与关节坐标在不同结构体体现。不必从第一天实现完整量纲代数库；`float` 内部运算仍然正常使用。

### 3.3 PID.h / PID.cpp

文件：[Algorithm/Inc/PID.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/Inc/PID.h)、[Algorithm/Src/PID.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/Src/PID.cpp)。

- P1／确认：`dt` 未校验，差分和前馈存在除零路径；本次主机探针验证 `dt=0`、有限目标输入可输出非有限值。
- P1／条件：增益、滤波系数、限幅顺序、输入值缺少有限性与范围验证，NaN 可以进入并长期污染历史状态。
- P2／设计：`init()` 只赋参数，不重置历史。初始化、运行中重配和状态复位的区别没有接口表达。证据：[Algorithm/Src/PID.cpp:20](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/Src/PID.cpp:20)。
- P2／设计：死区返回零但保留积分与微分历史，离开死区时行为需要明确，而不是隐式继承。
- P2／设计：最终限幅之后还有输出滤波；合法凸组合系数可保持边界，但不合法系数会破坏边界保证。不能简单归纳为“所有配置下限幅失效”。
- P2／设计：固定 `dt` 在配置中，真实调用抖动无法表达；目标 setter 同时进行计算也容易造成不同调用频率改变控制行为。
- P2／设计：只有积分限幅，没有实际执行输出反馈的抗饱和；电机限流、功率限幅后的输出未能回传控制器。
- P2／设计：前馈、偏移补偿、死区、目标滤波全部堆在 PID 中；函数指针前馈没有上下文。
- P2／依赖：算法头依赖 `main.h`，没有必要。

重写为 `PidConfig`、私有 `PidState`、`step(setpoint, measurement, dt)`、`reset(measurement, applied_output)`。配置验证成功后整体提交；非法单步输入返回明确状态并保持原状态。微分滤波参数使用可解释的截止频率或时间常数。前馈与摩擦补偿成为可组合的纯计算器；执行器饱和结果通过 tracking/back-calculation 输入。验收覆盖阶跃、饱和退出、死区重入、改变周期、反向控制、重配和 NaN 注入。

### 3.4 Filter.h / Filter.cpp

文件：[Algorithm/Inc/Filter.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/Inc/Filter.h)、[Algorithm/Src/Filter.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/Src/Filter.cpp)。

- 已有优点：频率/Nyquist/有限值校验、无效初始化旁路、Biquad 非有限结果处理，不应在重写时丢掉。
- P1／条件：一阶滤波对极大有限输入的中间溢出缺少与 Biquad 一致的提交检查；“输入有限”不保证“运算结果有限”。
- P2／确认：`RuntimeFilter::set_params()` 丢弃初始化结果，调用者无法确认新配置是否生效。证据：[Algorithm/Src/Filter.cpp:373](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/Src/Filter.cpp:373)。
- P2／设计：RuntimeFilter 同时存储五套滤波器状态，使用裸整数类型码和重复 switch。多种二阶设计本质上可以共用一个 Biquad 执行器。
- P2／设计：重配默认清零状态，会制造瞬态；需要显式 `ResetToSample` / `PreserveState` 等策略，后者仅在数学上可成立时允许。
- P3／文档：高通初始值的注释与通用 `reset(value)` 的实际内部状态设置需统一。
- 待验证：Chebyshev 的 Q、自然频率与 DC 归一化方式，应与独立参考比较完整幅相曲线；仅凭函数名或公式形式不能宣布实现错误。证据：[Algorithm/Src/Filter.cpp:211](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/Src/Filter.cpp:211)。

重写：系数设计函数输出 `Result<BiquadCoefficients>`；执行器只有 `Bypass/FirstOrder/Biquad`，按需使用 `std::variant`。固定配置也可以直接用 Biquad，不强制运行时分派。验收检查脉冲、DC、截止频率、Nyquist 附近、极点稳定性和重配瞬态。

### 3.5 Statistics.h / Statistics.cpp

文件：[Algorithm/Inc/Statistics.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/Inc/Statistics.h)、[Algorithm/Src/Statistics.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/Src/Statistics.cpp)。

- 已有优点：在线统计、有限性检查、失败不提交和计数溢出处理比库内很多模块更完整；没有足够证据要求替换统计公式。
- P2／契约：样本不足返回 0，无法区分“真实方差为零”和“尚无统计意义”；新返回值应带 `count/valid` 或 `optional`。
- P2／条件：`float` 长时间累计到非常大样本数时，计数转换和小增量精度下降；根据精度预算选择 `double` 累加器，不要一律强制双精度。
- P3／可选：遗忘系数的 `1-exp(-dt/tau)` 在极小比值下可能有消减，必要时用 `-expm1(-dt/tau)`。
- P3／契约：非法重配保留旧配置与状态是合理选择，但必须明说。

重写：`OnlineMoments<Accumulator>` 与 `ExponentialMoments` 分开；摘要按值返回 `{count, mean, variance, validity}`；异常输入策略明确。用高精度离线结果验证，特别测试常量、小方差大均值和长序列。

### 3.6 KalmanFilter.h / KalmanFilter.cpp

文件：[Algorithm/Inc/KalmanFilter.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/Inc/KalmanFilter.h)、[Algorithm/Src/KalmanFilter.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/Src/KalmanFilter.cpp)。

- P1／确认且复现：矩阵描述符存储指向自身数组的 `pData`，默认复制/移动只复制地址。`auto copy = original` 后，`copy.mat.p.pData` 指向 `original.data.p`。包含该对象的 QuaternionEKF 与 AHRS 包装也继承这一风险。
- P1／条件：矩阵维度、数据区、描述符、状态和跳过步骤全部公开；外部能绕过初始容量检查，制造维度越界或无效地址。
- P1／条件：CMSIS 的成功状态不代表所有矩阵元素有限；需要独立检查状态与协方差。
- P2／设计：七个回调槽、五个 skip 槽把 EKF 实现建立在“知道内部步骤编号”的基础上；调试必须跨多个回调还原逻辑。
- P2／设计：失败回滚覆盖主要状态与协方差，但扩展回调修改的诊断、门控等状态并非完整事务，需要定义提交范围。
- P2／数值风险：直接协方差更新对舍入误差更敏感；不是已经证明所有输入都会失去正定性。新实现优先评估 Joseph 形式、对称性检查和分解求解，避免显式求逆。
- P3／可移植性：用 `memset` 把函数指针数组清零不如值初始化或 `fill(nullptr)` 明确。证据：[Algorithm/Src/KalmanFilter.cpp:32](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/Src/KalmanFilter.cpp:32)。

重写：固定维数确有必要时采用 `Matrix<R,C>` 与 `Kalman<N,M,U>`，数据存储无自引用描述符；调用 CMSIS 时临时建立 view。预测模型、量测模型和 correction 显式组合，不暴露 scratch 区。算法允许复制时必须具有真正的值语义。验收包含复制独立性、奇异量测、病态矩阵、NaN、协方差对称/半正定、失败事务性及与双精度参考对照。

### 3.7 QuaternionMath.h / QuaternionMath.cpp

文件：[Algorithm/Inc/QuaternionMath.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/Inc/QuaternionMath.h)、[Algorithm/Src/QuaternionMath.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/Src/QuaternionMath.cpp)。

- 已有优点：明确 Hamilton 乘法、ZYX 欧拉角、主动旋转、左右积分和 SO(3) 雅可比，很多接口有有限性检查及失败返回；不是只有几个未经定义的四元数公式。
- P1／标准层面确认：`backend_dot(&q.w, ..., 4)` 把四个独立成员当数组做指针运算。标准布局、大小和 offset 断言只能保证布局，不能把结构体成员变成 C++ 数组。证据：[Algorithm/Src/QuaternionMath.cpp:350](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/Src/QuaternionMath.cpp:350)、[Algorithm/Src/QuaternionMath.cpp:97](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/Src/QuaternionMath.cpp:97)。新实现使用真实 `std::array<float,4>` 或逐成员运算。
- P2／设计：`float axis[3]` / `matrix[9]` 在函数形参退化成指针，接口不能约束长度；用 `Vec3/Mat3` 或数组引用。
- P2／契约：有些失败返回 bool 并重置为 identity，有些直接返回 identity/0，可能把非法状态伪装成有效姿态；统一显式结果，状态型运算失败默认不提交。
- P2／契约：旋转矩阵输入要求正交且行列式为 +1，当前数值转换不应被误解为完整的 SO(3) 合法性验证器。需要区分 checked 构造与受信内部转换。
- P2／设计：一般四元数与单位旋转四元数混用；共轭等于逆的前提靠调用者记忆。
- P3／可选：极大/极小值下模长计算可评估缩放范数，避免平方溢出；按真实测量范围确定必要程度。

重写：`Vec3`、`Quaternion`、`Rotation`、`EulerZyx` 分离，Rotation 保持单位范数与坐标约定；提供 `try_normalize` 和受信内部操作。验收包括 q 与 -q 等价、180°附近、零旋转、小角雅可比、矩阵往返、原地重叠和异常值。

### 3.8 AHRS.h：算法选择包装

文件：[Algorithm/AHRS/Inc/AHRS.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/AHRS/Inc/AHRS.h)。

- P2／设计：`std::variant` 本身是合理的 C++17 工具，问题在于公共头强制引入所有实现，单用 Mahony 也暴露大规模 VQF、EKF/CMSIS 依赖。
- P2／设计：状态枚举位于最上层包装，后端反向依赖；移到独立 `ahrs/types.hpp`。
- P2／确认契约差异：同一个 `update(..., dt)`，VQF 固定步长而其他后端使用传入周期；不能把它们视为完全相同时间模型。
- P2／设计：`ready` 混合启动计时、重力对准、估计可信度；`Ok` 也不足以表示“仅预测”“拒绝加速度”“数值修复”。
- P2／设计：大量分量 getter 不适合跨任务读取一份一致姿态，`as<T>()` 又让外部随时绕过统一契约。
- P1／条件：默认复制传播 Kalman 自引用问题。

重写：算法直接使用；确实需要运行时选型时另建可选 `AnyAttitudeEstimator`，只纳入实际启用后端。输入统一 `ImuSample`，输出按值 `AttitudeEstimate`，包含时间、姿态、偏置、质量与更新模式。实时跨任务发布由运行层完成。

### 3.9 AccelGate.h

文件：[Algorithm/AHRS/Inc/AccelGate.h:40](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/AHRS/Inc/AccelGate.h:40)。

- P1／确认且复现：配置只做大小比较，没有有限性校验；NaN 重力配置不会置参数错误。角度还应限制在有意义的范围内，不能让 `cos` 奇点及负阈值进入规则。
- P2／契约：`update()` 自身不检查正有限 dt；目前依赖上层检查，独立暴露时契约不完整。
- P2／确认：`set_params()` 不复位迟滞和计数，重复初始化的语义不清；需要独立 `configure/reset`。
- P2／确认：拒收计数只增加“模长不合格”帧，不包含迟滞关闭期间的全部未放行帧；名为 reject ratio 时需明确统计口径。
- P3／条件：32 位诊断计数会回绕，长时间比例可能失真；饱和或窗口统计即可。
- 待验证／算法边界：模长接近 g 不证明加速度方向就是重力；某些合成运动仍会被放行。源码注释中的特定仿真结论不应泛化为所有运动下可靠。

重写为返回 `{allowed, reason, confidence}` 的 `AccelValidityGate`。配置验证、迟滞状态、诊断计数分别处理；不要强制四种算法共用完全相同的噪声模型。验收覆盖超时、NaN、角度边界、恢复迟滞、同模不同方向、重配复位。

### 3.10 AHRS_Mahony.h / AHRS_Mahony.cpp

文件：[Algorithm/AHRS/Mahony/Inc/AHRS_Mahony.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/AHRS/Mahony/Inc/AHRS_Mahony.h)、[Algorithm/AHRS/Mahony/Src/AHRS_Mahony.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/AHRS/Mahony/Src/AHRS_Mahony.cpp)。

- P1／确认行为：积分修正量只在加速度允许分支内加到陀螺，关门时之前估计的偏置修正也停止使用；已学到的偏置是否应持续补偿必须重新定义。证据：[Algorithm/AHRS/Mahony/Src/AHRS_Mahony.cpp:83](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/AHRS/Mahony/Src/AHRS_Mahony.cpp:83)。这与“暂停学习偏置”是两回事。
- P1／条件：有限但极大的增益、角速度等仍能造成积分或四元数中间值溢出；内核末尾返回 true，没有完整候选状态有限性验证。证据：[Algorithm/AHRS/Mahony/Src/AHRS_Mahony.cpp:104](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/AHRS/Mahony/Src/AHRS_Mahony.cpp:104)。
- P2／契约：负增益被静默改成零，配置错误会变为退化模式，调用者不易发现。
- P2／设计：包装层重复坐标映射、加速度偏置、重力对准、欧拉角与暖机逻辑；这些应拆成独立基础处理和公共结果格式。
- P2／设计：外部 bias setter 与积分反馈修正的符号、坐标定义需要从名称和类型上明确，不要只依赖注释。

重写：用明确状态 `rotation/bias_correction`；允许关门时保留并应用偏置，学习速率由观测有效性控制。采用可靠积分与候选状态提交；增益无效直接报错。验收用带非零陀螺偏置的“学习—加速度拒绝—重新允许”序列，观察航姿连续性。

### 3.11 AHRS_QuaternionEKF.h / AHRS_QuaternionEKF.cpp

文件：[Algorithm/AHRS/QuaternionEKF/Inc/AHRS_QuaternionEKF.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/AHRS/QuaternionEKF/Inc/AHRS_QuaternionEKF.h)、[Algorithm/AHRS/QuaternionEKF/Src/AHRS_QuaternionEKF.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/AHRS/QuaternionEKF/Src/AHRS_QuaternionEKF.cpp)。

- P1／确认：包含自引用 Kalman，复制问题不止停留在通用 Kalman 类。
- P2／设计：状态更新、Jacobian、卡方门控、跳步和回退分散在静态回调，依赖公开内部字段与上下文；不利于逐步核对数学方程。
- P2／设计：噪声参数、离散时间缩放、归一化约束、可观测偏置轴需要独立数学说明，不能靠默认大数字调到“看起来稳定”。
- P2／设计：上电对准、坐标校准与 warmup 重复于其他包装。
- 数值待验证：归一化与协方差约束的一致性、长时间拒绝观测、卡方边界和快速旋转时的行为，需要独立参考，不能仅与同源实现互比。

重写为独立具名 `predict/correct_gravity/normalize_and_project` 步骤，封装完整状态，输出更新模式和创新诊断。默认配置仅作为经过实验验证的配置样本，不作为硬件无关真值。

### 3.12 AHRS_6D_ESKF.h / AHRS_6D_ESKF.cpp

文件：[Algorithm/AHRS/6D_ESKF/Inc/AHRS_6D_ESKF.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/AHRS/6D_ESKF/Inc/AHRS_6D_ESKF.h)、[Algorithm/AHRS/6D_ESKF/Src/AHRS_6D_ESKF.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/AHRS/6D_ESKF/Src/AHRS_6D_ESKF.cpp)。

- P2／确认：名称为 6D，但实际误差状态为 5 维 `[δθx,δθy,δθz,δbx,δby]`，在线只估计两个偏置轴；可以是合理设计，却应准确命名。证据：[Algorithm/AHRS/6D_ESKF/Inc/AHRS_6D_ESKF.h:95](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/AHRS/6D_ESKF/Inc/AHRS_6D_ESKF.h:95)。
- P2／设计：内核 `predict/update` 多为 void；内部拒绝数值或量测时，包装层仍设置 Ok，无法区分真实校正与降级预测。证据：[Algorithm/AHRS/6D_ESKF/Src/AHRS_6D_ESKF.cpp:799](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/AHRS/6D_ESKF/Src/AHRS_6D_ESKF.cpp:799)。
- P2／确认：ready 按配置周期换算帧数，而 update 接收变化 dt，准备时间可能与真实累计时间不同。
- P2／设计：大量手工矩阵缓存和循环，维度、乘法方向、别名关系主要靠注释，适合固定矩阵类型表达。
- 已有优点：存在有限性、创新与求逆失败检查，以及误差注入后的协方差重置，不能把它当成毫无防护的矩阵堆砌。
- 待验证：所有拒绝路径中名义状态/协方差提交的一致性、雅可比符号、重置 Jacobian、偏置可观测性与长期 PSD 性质。

重写：按实际状态维数命名；`PredictionResult/CorrectionResult` 明确状态；固定维数矩阵和量测模型独立。把对准完成、暖机时间和可信度拆开。验收用独立轨迹与数值导数核对解析 Jacobian。

### 3.13 AHRS_VQF.h / AHRS_VQF.cpp / VQF_LICENSE_MIT.txt

文件：[Algorithm/AHRS/VQF/Inc/AHRS_VQF.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/AHRS/VQF/Inc/AHRS_VQF.h)、[Algorithm/AHRS/VQF/Src/AHRS_VQF.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/AHRS/VQF/Src/AHRS_VQF.cpp)、[Algorithm/VQF_LICENSE_MIT.txt](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/VQF_LICENSE_MIT.txt)。

- P2／设计：上游算法正文与 THM 包装在同一个巨型头/实现中，第三方代码修改边界模糊。现有头记录了来源和 commit，这是优点。
- P1／契约：传入 dt 只做边界校验，实际积分与滤波使用配置固定周期。存在丢样、变周期时不能直接把 dt 传进去当作已补偿。证据：[Algorithm/AHRS/VQF/Src/AHRS_VQF.cpp:1122](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/AHRS/VQF/Src/AHRS_VQF.cpp:1122)。
- P2／设计：浮点精度宏改变公开类型与布局，整个目标必须使用同一配置；建议独立 vendor target，防止头文件宏组合产生不一致。
- P2／设计：通用库中写死“本板无磁力计”和部分偏置参数，将板级能力混进算法包装。
- P2／可靠性：输入检查之后还需要输出状态有限性/范数检查及可诊断的失败语义；不能把所有内部运行都归为 Ok。
- P3／文档：门控默认迟滞注释存在 0.2/0.3s 差异；暖机 ready 是人为时间门槛，源码已经说明不具有充分物理意义。
- P2／许可证资料：MIT 文本的 copyright 行仍是 `<year> <copyright holders>` 模板；头文件已有上游署名，重整 vendor 时应带入来源对应的真实许可文本和修改记录，不删除已有版权信息。

重写不要求重新发明 VQF 方程：把经核对的上游版本独立放在 `third_party/vqf`，THM 只写边界清楚的包装和可审查补丁。接口显式 `FixedRateVqf::update(sample)`，丢样由上层重采样/拒绝/重置策略处理；如实现变周期版本，需额外数学验证，不能只改一个 Ts。

## 4. BSP：逐模块、逐文件问题清单

### 4.1 Platform_BSP.h

文件：[BSP/Inc/Platform_BSP.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/Inc/Platform_BSP.h)。

- P2／设计：公共入口直接包含应用 `main.h`；按 STM32F4/H7 大类推断内存域、Flash 与 DMA 能力，粒度不足。
- P2／设计：编译器属性、链接段、缓存策略和芯片选择耦合；`.dma_buffer` 的名字与对齐不证明 DMA 能访问，也不证明缓存一致。
- P2／可移植性：直接 GNU `__attribute__` 导致 MSVC 主机 BSP 测试无法直接构建，本次有实际构建证据。

重写：独立 `platform/stm32`，编译器段属性集中在私有头；芯片 traits 精确到 MCU/板卡；DMA 缓冲由板级链接约定提供，接口写出 DMA master、RAM 域、cache line 与所有权交接规则。

### 4.2 SPI_BSP.h / SPI_BSP.cpp

文件：[BSP/Inc/SPI_BSP.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/Inc/SPI_BSP.h)、[BSP/Src/SPI_BSP.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/Src/SPI_BSP.cpp)。

- P1／条件：构造注册缺少与 ADC/I2C 一样完整的空句柄/重复句柄约束，默认复制不适合已注册资源对象。
- P1／条件：缓存维护开关固定关闭，在 H7 开启 DCache、缓冲所在区域可缓存时可能读旧数据；若 MPU 配为不缓存则另当别论。
- P2／设计：每次传输携带 HAL CS 端口、pin、owner、回调等大量参数，没有持久 `SpiDevice` 绑定。
- P2／设计：即使仅发送或阻塞场景，也要求 tx/rx/owner 一套统一参数，接口过度受全双工异步模型支配。
- P2／实时性：实现已有保存 PRIMASK 的 RAII，并非没有临界区保护；但屏蔽全部中断期间执行拷贝与 HAL 启动，需测量最坏延迟。
- P2／设计：失败后进入 Failed 并由 owner abort 是有价值的保护，但 owner 用 `void*`，缺少带世代的事务身份和统一超时。
- P2／设计：内部复制解决部分 TX 生命周期，RX 目标和回调上下文仍须持续有效；契约要进入类型与文档。

重写：`SpiBus` 单写者，`SpiDevice` 固定 CS/模式/频率，`TransferId` 含 generation；区分 `try_transfer` 与阻塞执行适配器。完成、取消、超时只能产生一次终态；迟到 IRQ 不得完成新事务。忙返回不改变另一个事务的 CS 或缓冲。

### 4.3 UART_BSP.h / UART_BSP.cpp

文件：[BSP/Inc/UART_BSP.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/Inc/UART_BSP.h)、[BSP/Src/UART_BSP.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/Src/UART_BSP.cpp)。

- P1／条件：空/重复句柄及复制约束不完整，部分方法直接访问句柄。
- P1／条件：`busy` 检查、内部拷贝和启动若被多个调用者交错，可覆盖在途缓冲；需要单写者或真正的发送仲裁。
- P1／配置条件：ReceiveToIdle 处理按从缓冲起点复制并重新启动设计，不能直接用于 circular DMA 的累计位置回调，否则可能重复交付数据。必须拒绝不支持模式或实现读写游标。
- P1／条件：错误回调重启接收失败未形成可观察状态，接收链路可能停止而上层只看到“没有数据”。
- P2／设计：`init/start_receive` 的 void 返回隐藏 HAL 结果；字节环形队列缺少统一的容量、溢出与恢复诊断。
- P2／条件：volatile 索引与数据发布需要正式 SPSC 契约；不能把 CAN 的 DMB 机械复制过来就认为支持任意并发。
- P2／设计：硬编码 cache 关闭；回调与 RS485 的 weak 全局钩子让组合行为依赖链接关系。

重写：`UartRxStream` 与 `UartTxExecutor` 分开；普通 DMA 和 circular DMA 为明确配置。RX 块带接收时间与丢失计数，TX 有明确接收/完成语义。ISR 做有界采集，任务做解码；接收错误形成事件和可重启状态。

### 4.4 RS485_BSP.h / RS485_BSP.cpp

文件：[BSP/Inc/RS485_BSP.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/Inc/RS485_BSP.h)、[BSP/Src/RS485_BSP.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/Src/RS485_BSP.cpp)。

- P1／确认：先拉高 DE，再调用 UART；若已有传输导致本次失败，代码拉低 DE，可能截断旧帧。
- P1／条件：只走正常 TX 完成路径释放 DE 不足以覆盖 UART error/abort 等终态，可能卡在发送方向。
- P2／设计：另建 RS485 注册表，使用全局 TX 完成钩子；注册失败与实例方法可用状态没有统一约束。
- P2／设计：软件 DE/硬件 DE 由空指针暗示；缺少前置建立时间、末位真正发送完成与接收切换的契约。

重写：在 UART TX 执行器中预留事务后再切 DE；`DeControl` 是明确策略。DMA 完成不自动等价于线路末位完成，应使用正确的 UART TC 阶段。所有终态统一释放方向，并测试 busy 重入、启动失败、错误、超时、取消和迟到回调。

### 4.5 CAN_BSP.h / CAN_BSP.cpp

文件：[BSP/Inc/CAN_BSP.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/Inc/CAN_BSP.h)、[BSP/Src/CAN_BSP.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/Src/CAN_BSP.cpp)。

- P2／设计：硬件收发、帧队列、ID 分发、receiver 生命周期、外置 CAN 后端集于一类，BSP 反向依赖 MCP25625。
- P2／内存：原生 CAN 实例也内嵌 MCP 的软件队列，付出未使用后端的 RAM 成本。
- P1／条件：共享 TX header 和 HAL mailbox 操作需要发送单写者；不能让不同任务同时修改帧头。
- P2／契约：原生发送是立即尝试，MCP 是软件入队，同一个 bool 返回并不代表相同完成阶段。
- P2／设计：帧缺少统一的到达时间、错误与 drop 诊断；路由项的接收者生命周期、重复 ID 与动态修改时机需要明确。
- P2／实时性：ISR 循环排空 FIFO，在持续总线负载下需要明确工作预算；不能笼统认定 ISR 内一帧复制就不可接受。
- P2／范围：目前主要是 Classical CAN 标准数据帧抽象。是否支持扩展帧、remote、CAN FD，应明确能力，而不是暴露一个含糊 CAN 名称。
- 注意：**本工程使用的 HAL 版本中 FDCAN 长度常量/字段形式须以本地实现为准；不能套用其他 HAL 版本直接认定存在 DLC 右移错误。** 本次未将它列为缺陷。

重写：`CanFrame` 纯值、`ICanTx` 端口、各硬件 backend、独立 `CanRouter`。路由初始化后冻结，或使用有生命周期的订阅；电机组帧器不拥有 HAL 句柄。发送队列按业务定义过期丢弃和优先级，不能一律 FIFO。

### 4.6 I2C_BSP.h / I2C_BSP.cpp

文件：[BSP/Inc/I2C_BSP.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/Inc/I2C_BSP.h)、[BSP/Src/I2C_BSP.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/Src/I2C_BSP.cpp)。

- 已有优点：禁止复制、重复注册校验、7 位地址校验、DMA 配置约束、cache line 独占和 H7 I2C4/BDMA 限制；README 已有单拥有者与缓冲生命周期说明。
- P2／设计：bool 混合 NACK、busy、超时、参数错与硬件错误；`get_error` 不能完全替代操作结果。
- P2／设计：公开可变回调与 user 成对使用，运行中修改可能组合错配；初始化后应冻结或作为事务值传入。
- P2／设计：寄存器地址宽度使用 HAL 宏，设备协议不应知道 HAL 的整数常量。
- P2／条件：在途接收目标的寿命、无完成 IRQ 时的 deadline、取消与总线恢复应有统一模型。
- P2／平台：DMA 区域/控制器可达性不要按整系列推断。

重写：`I2cAddress7`、`RegisterAddress8/16`、`I2cTransaction` 和明确终态。将重试、GPIO 解锁总线放入可配置恢复策略，不在底层无限重试。验收保留地址左移、失败不改 RX、NACK/timeout、cache 交接等现有场景。

### 4.7 ADC_BSP.h / ADC_BSP.cpp

文件：[BSP/Inc/ADC_BSP.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/Inc/ADC_BSP.h)、[BSP/Src/ADC_BSP.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/Src/ADC_BSP.cpp)。

- P2／确认：为声明 `ADC` 类而 `#undef ADC` 污染公共包含环境；直接使用 `AdcDevice` 等名字。
- 已有优点：注册校验、禁止复制、阻塞超时停止转换、DMA 半区对齐、缓存维护、错误后显式 stop 等逻辑已有保护。
- P2／设计：`raw_to_voltage()` 非法输入返回 0，与真实零电压难区分；参考电压/转换位数可用有效配置承载。
- P2／设计：回调交付裸样本指针，消费者必须理解 DMA 半区寿命和扫描 rank；新接口应附通道布局、块序号与时间。
- P2／条件：并发 start/stop 需要单拥有者约束，错误 ISR 与任务停止的顺序要有终态定义。
- P2／平台：H7 校准/ADC3/DMA 能力按具体 MCU traits 表达；不能把当前板卡限制泛化到全体 H7。

重写分开 `AdcOneShot` 与 `AdcScanStream`；原始采样到物理量换算在设备/测量层。零拷贝块必须通过明确租约/回收或“只在回调期间有效”的 view 暴露，否则按值复制至任务队列。

### 4.8 PWM_BSP.h / PWM_BSP.cpp

文件：[BSP/Inc/PWM_BSP.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/Inc/PWM_BSP.h)、[BSP/Src/PWM_BSP.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/Src/PWM_BSP.cpp)。

- 已有优点：参数有限性、定时器运行时拒绝改频、ARR 最大时 100% 不可表示检查，都应成为新验收条件。
- P2／设计：一对象一通道，但 ARR/PSC 归属整个 timer；多个 PWM 通道不能各自拥有改频权限。
- P2／条件：保存的 counter clock 若被外部修改 PSC/时钟树会过期；新库需要唯一 timer base 所有者。
- P2／契约：向上计数、PWM1、有效电平等假设没有进入类型；定时器兼作 HAL 时基尤其应在配置时拒绝冲突。
- P3／设计：频率/脉宽量化误差可通过返回实际值表达。

重写：`TimerBase` 管理时钟与周期，`PwmChannel` 只管理比较值和输出。`FrequencyHz/Duration/DutyRatio` 有范围约束；平台适配层核对通道能力。无需为此引入复杂继承树。

### 4.9 EXTI_BSP.h / EXTI_BSP.cpp

文件：[BSP/Inc/EXTI_BSP.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/Inc/EXTI_BSP.h)、[BSP/Src/EXTI_BSP.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/Src/EXTI_BSP.cpp)。

- P2／确认：`registry_`、`registry_count_` 是过于通用的文件外部链接符号，存在符号冲突风险；放在私有 router 对象或匿名命名空间。
- P1／条件：pin 未强制为单 bit、重复注册和注册期间 ISR 访问的规则不完整。
- P1／生命周期：无完整注销/停止协议，回调 user 必须活到中断终止；局部对象注册后销毁会留下悬挂上下文。
- P2／设计：构造设备时自动注册可能部分成功、后续失败，难以整体回滚。
- 注意：STM32 EXTI 由 line 路由，回调只有 pin 并不自动证明缺少 port 是 bug；GPIO 端口复用由板级配置决定。

重写：`ExtiRouter` 显式 bind、检查 line 冲突、启动前 freeze；长期对象不可移动。动态订阅仅在有完整停止和注销需求时实现。

### 4.10 Flash_BSP.h / Flash_BSP.cpp

文件：[BSP/Inc/Flash_BSP.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/Inc/Flash_BSP.h)、[BSP/Src/Flash_BSP.cpp:208](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/Src/Flash_BSP.cpp:208)。

- P1／确认：H7 写缓冲 `memcpy` 的源是 `copy_begin` 目标地址，输入 `data` 没被用于填充。正确的源应对应 `data + (copy_begin - address)`。目前可能报告 HAL 编程成功却未写入期望内容，还可能消耗 Flash 编程/ECC 单元。
- P1／条件：控制器 unlock/erase/program/lock 是共享硬件序列，并发任务无仲裁会互相干扰。
- P2／平台：Flash 几何、program unit、bank、电压条件写死在 F4/H7 大类分支中，实际只代表特定器件布局。
- P2／边界：裸地址 API 不限制应用可写分区；这不是低层 Flash 必须自带文件系统的问题，但新对外接口应使用 `FlashRegion`，防止参数写到代码区。
- P2／契约：同 bank 擦写时，即便没有显式关中断，取指也可能停顿，不能把“未关中断”解释为“实时中断正常响应”。
- P2／设计：读/写/擦使用同一个 checked range helper，统一边界、长度和单位约束；没有证据时不要将所有加法都描述成已可利用的越界漏洞。

重写分两层：`FlashDevice` 描述几何与控制器，`FlashRegion` 限制可访问区。写入按真实 program unit 对齐，明确是否允许部分单元写、是否必须擦除，RAII 保证解锁后的所有退出路径重新上锁；返回错误和失败位置。参数存储另建版本/长度/CRC/双槽提交记录，进行断电一致性设计。验收先用 FakeFlash 对比输入与写入镜像，再上板验证 ECC、读回、跨边界和断电恢复。

### 4.11 DWT_BSP.h / DWT_BSP.cpp

文件：[BSP/Inc/DWT_BSP.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/Inc/DWT_BSP.h)、[BSP/Src/DWT_BSP.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/Src/DWT_BSP.cpp)。

- 已有优点：重复初始化不清计数器，已有频率有效性检查，文档明确 32 位回绕限制。
- P2／契约：DWT 是周期计数器，不是天然长期单调时钟；550MHz 约 7.8s 回绕，睡眠/调试/改频也影响时间语义。
- P2／条件：跨时钟切换的 delta 不能仅用新频率换算整段；失去计数推进时忙等待可能无法结束。
- P2／设计：profiling、短延迟与通用时间源放在同一组全局函数中，容易被任务长期超时误用。

重写：`CycleCounter` 负责短期测量，长期 `MonotonicClock` 用适合的硬件定时器或经过证明的扩展方案。不能仅把返回类型改为 uint64 就宣称消除了回绕；必须定义采样/溢出维护协议。

### 4.12 TICK_BSP.h / TICK_BSP.cpp

文件：[BSP/Inc/TICK_BSP.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/Inc/TICK_BSP.h)、[BSP/Src/TICK_BSP.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/Src/TICK_BSP.cpp)。

- 已有优点：无符号差值与周期相位保持逻辑有价值，C 风格 API 本身不是错误。
- P2／设计：HAL tick、RTOS tick、微秒忙等待混在一起，调用者容易混淆单位与可阻塞上下文。
- P2／契约：超长等待、tick 回绕、时基被中断屏蔽的场景需要明确上限；任务延时不该依赖 HAL 忙等待。

重写：纯 `elapsed/deadline/periodic_schedule` 操作接收时间值，时钟通过端口提供；任务休眠属于 FreeRTOS adapter，硬件短延迟属于 STM32 adapter。

### 4.13 USB_BSP.h / USB_BSP.cpp

文件：[BSP/Inc/USB_BSP.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/Inc/USB_BSP.h)、[BSP/Src/USB_BSP.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/Src/USB_BSP.cpp)。

- P2／确认：通过 `extern hUsbDevice*` 绑定应用固定符号，按 F4→FS/H7→HS 推断控制器，不能支持不同板卡组合。
- P1／条件：共享 TX 缓冲的 busy 检查与拷贝存在并发窗口，USB reset/disconnect 也可能改变 class state，需要统一执行上下文。
- P2／设计：weak RX 钩子只有一个全局接入点，难以多实例、测试和组合；缺少 RX 排队、溢出与断线诊断。
- 已有优点：TX 拷贝内部缓冲可避免调用者栈缓冲在异步发送时过期，新实现仍须明确完成前缓冲所有权。
- 待验证：是否需要 DMA 内存约束取决于实际 USB DMA 配置，不能因为名字带 USB 就一律套用 SPI DMA 结论。

重写：`CdcStream` 注入实例 backend，处理 configured/disconnected/reset 状态；一处 C 回调桥转发至显式实例，应用不再通过 extern 查找库对象。

### 4.14 BSP/README.md

文件：[BSP/README.md](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/README.md)。

- P2／设计：现有 README 对 ADC/I2C 的生命周期、DMA 和单任务所有权说明较好，但 SPI/UART/CAN/RS485/Flash/USB 契约覆盖不齐。
- P3／确认：路径 `unimux` 与当前 `Unimux`、F4“废弃/兼容”的描述应明确当前支持矩阵。
- P2／重写文档要求：为每个接口列出线程/ISR 上下文、缓存/缓冲寿命、超时、错误、取消、资源冲突与可用平台；代码样例必须随测试编译，避免再次漂移。

## 5. Device：逐模块、逐文件问题清单

### 5.1 Motor.h：Motor / Motor_Group / Motor_Service

文件：[Device/Actuator/Inc/Motor.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Actuator/Inc/Motor.h)。

- P2／设计：Motor 的 variant 包装同时暴露控制器、设备使能、反馈解析、位置累积与协议发送，方法太多，责任边界不清。
- P2／语义：DJI 的软件 MIT 力律与 DM 的原生 MIT 命令不具有完全相同的执行位置、更新率与反馈延迟，不能因为参数同名就隐藏这些能力差异。
- P1／条件：公开 `parse_feedback/calculate_position/state_update` 允许重复累积或不按顺序更新；新设计应由单一入口提交反馈状态。
- P2／设计：`as<T>()` 方便但会让上层依赖具体型号；公共能力应使用明确 capability，型号专用配置直接交给具体设备构建。
- P1／条件：DM add 没有检查重复对象/ID 与总线一致性，组对象接收的 CAN 并不约束 DM 实际发送所用的 CAN。
- P1／可靠性：`send_cmd()` 不返回组内每条发送的接收/失败状态，失能与实时控制都可能在 mailbox 满时静默丢弃。
- P2／确认：Motor_Service 是空类，没有能力，重写时删除该占位抽象。

新边界：`MotorFeedback`、型号 codec、控制算法、驱动状态机、总线组帧器分别存在。可以有统一的物理状态，不要求所有电机拥有同一组 setter。命令用 `variant<TorqueCommand, VelocityCommand, ImpedanceCommand, DisableCommand>` 等有限集合表达，实际接受哪些命令由设备能力说明。

### 5.2 Motor_DJI.h / Motor_DJI.cpp

文件：[Device/Actuator/Motor/Inc/Motor_DJI.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Actuator/Motor/Inc/Motor_DJI.h)、[Device/Actuator/Motor/Src/Motor_DJI.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Actuator/Motor/Src/Motor_DJI.cpp)。

- P1／条件：型号表是公开可构造的浮点配置，减速比、电流刻度、限值、扭矩常数没有统一合法性验证；除零、NaN 和转换到整数前越界均需防护。
- P1／条件：`set_current(NaN)` 不会被普通大小比较夹住，随后组帧做浮点到整数转换，不能依赖编译器给出安全结果。
- P1／条件：离线卸力发生在 setter，而 Bus 持续发送缓存时不重新检查反馈/命令期限；停止更新目标后仍冲刷旧命令的行为需要被新执行器明确拒绝。
- P1／配置：同一组允许不同 pack ID，发送时以最后一个电机决定 ID，注释要求调用者避免，却没有在 add 阶段检查。证据：[Device/Actuator/Motor/Src/Motor_DJI.cpp:466](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Actuator/Motor/Src/Motor_DJI.cpp:466)。
- P2／确认：反馈 byte7 标为无标准错误码，但仍被写入 `err` 对外提供；新状态应区分“协议没有此字段”和“错误码为零”。
- P2／时间：超时常量是 RTOS ticks，只有 1kHz 时才是 100ms；tick=0 又被用作未接收哨兵。
- P2／数学契约：编码器是 8192 个离散位置，代码按 8191 映射到 360°；重写应按实际协议确认量化定义，通常一圈的格距应为 `2π/8192`，不能把闭区间端点映射当作周期角度刻度。
- P2／配置待核对：无减速与带减速的型号表中减速比、速度限值和“出轴 KT”的组合需按实际电机/电调重新核定；例如 DJI_2006 与 DJI_2006P36 的配置命名与减速语义容易误读。不要直接认定所有 KT 数值都错。
- P2／设计：位置/速度/PID 当前混用 deg、rpm 与 rad SI 接口；单位换算和控制计算分散。
- P1／条件：逐帧最短路展开多圈位置，默认两次反馈间运动小于半圈；丢帧、重连后无法凭单圈编码器恢复真实累计圈数。应提供 `position_continuity_lost`，不能静默假装绝对多圈。

重写：`DjiCodec` 只解码原始反馈/编码电流；`DjiMotorModel` 明确转子/出轴与校准参数；`AngleUnwrapper` 明确连续性条件；`DjiGroupEncoder` 以 `(bus, command_id, slot)` 建映射，配置阶段拒绝冲突。控制器单独接收带 dt 的状态，组帧前统一处理反馈过期、命令过期与限流。

### 5.3 Motor_DM.h / Motor_DM.cpp

文件：[Device/Actuator/Motor/Inc/Motor_DM.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Actuator/Motor/Inc/Motor_DM.h)、[Device/Actuator/Motor/Src/Motor_DM.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Actuator/Motor/Src/Motor_DM.cpp)。

- P0／确认：`disable()` 只发送帧，没有期望失能标志；`send_mit()` 离线自动 enable，`parse_feedback()` 恢复边沿自动 enable。调用失能之后可能再次被库自动使能。证据：[Device/Actuator/Motor/Src/Motor_DM.cpp:206](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Actuator/Motor/Src/Motor_DM.cpp:206)、[Device/Actuator/Motor/Src/Motor_DM.cpp:344](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Actuator/Motor/Src/Motor_DM.cpp:344)。
- P1／确认：enable/disable/clear_error 丢弃 CAN 发送结果；disable 的返回不能说明命令已排队或已执行。
- P1／条件：型号量程默认可为零，浮点编码依赖区间除法和 `lround`；必须验证量程正有限和命令有限。
- P1／条件：MIT 缓存缺少有效期，自动重连后沿用旧目标的行为需要显式策略，不能由 codec 决定。
- P2／确认：`init()` 最多约 600 个 RTOS ticks 的阻塞重试，依赖其他执行流处理反馈，返回 void，不能区分超时与成功。
- P2／确认：接收反馈过程中会发控制命令，解析具有外部副作用，不利于保证执行上下文和总线预算。
- P2／配置：can_id/mst_id 使用 uint8，不能表达所有标准 CAN ID；是否应限制为设备地址必须按具体 DM 协议明确，不应混同 CAN 仲裁 ID。
- P2／时间：同样存在 RTOS tick 单位与零时间哨兵问题；“首帧一定是恢复”仅靠 `now-last > timeout` 并不成立。
- P2／数值契约：多圈展开阈值与量程关系需要独立命名；即使修正阈值，也不能突破丢帧后位置不可恢复的观测限制。

重写：`DmMitCodec`、`DmFeedback`、`DmLifecycle` 分离。状态机包括 `Disabled/Enabling/Enabled/Faulted/Offline`，另有独立 `desired_enabled`。**只有显式请求使能才允许进入使能流程**；离线不覆盖期望状态，恢复不自动恢复旧力矩。初始化/恢复逐步推进，带 deadline 与重试预算。验收包含 disable→offline→feedback 恢复、mailbox 满、命令超时、NaN、无应答与迟到应答。

### 5.4 WS2812.h / WS2812.cpp

文件：[Device/Actuator/WS2812/Inc/WS2812.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Actuator/WS2812/Inc/WS2812.h)、[Device/Actuator/WS2812/Src/WS2812.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Actuator/WS2812/Src/WS2812.cpp)。

- P0／确认：灯数大于固定容量时 init 拒绝，但对象计数仍非法；set_pixel 只与计数比较，set_all/clear/encode 都按非法计数访问固定数组。失败初始化不等于可以允许后续内存破坏。
- P1／条件：未初始化、空 SPI 句柄仍可 show；接口缺少有效状态检查。
- P1／配置：根据任意波特率夹住 high bits 并不保证 T0H/T1H/总 bit 时间合规，reset slots 截断也可能不足目标复位低电平。
- P2／资源：直接 HAL_SPI_Transmit 绕过共享 SPI 所有权，和使用 SPI_BSP 的设备可能争用同一外设。
- P2／实时性：阻塞 timeout 是 50ms，不能用注释里单一配置“不到200us”代替最坏阻塞说明；多灯数据长度也需计入。

重写：纯 `Ws2812Encoder<N>` 或经过验证的运行时容量对象，输入 `std::array<Rgb,N>`；编码配置先验证合法波形。输出通过专用 SPI 流 backend，不强迫所有总线交易都带 CS。验收分别覆盖数组边界、波形位序、复位时间、非法波特率和多设备资源冲突。

### 5.5 BoardComm.h / BoardComm.cpp

文件：[Device/Comm/Inc/BoardComm.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Comm/Inc/BoardComm.h)、[Device/Comm/Src/BoardComm.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Comm/Src/BoardComm.cpp)。

- 已有优点：有限值/角度范围检查、reserved 字段检查、has_received 独立标志、外部 now_ms 注入，接口比部分旧模块清楚。
- P2／职责：固定 ID、Yaw/Pitch 目标和 fric_on 是机器人应用协议；从通用 Unimux 移出，或作为独立可选 `robot_protocols` 包，不塞在基础通信模块。
- P2／接口：`send_yaw_target` 实际也发送 pitch=0、fric=false，不是“只更新 yaw”；应使用完整命令值或明确局部更新协议。
- P2／协议设计：没有版本、序号、命令有效期与接收端重启识别。CAN 已有链路 CRC，不必机械再加一层 CRC；是否增加端到端校验取决于系统链路。
- P2／时间：update 使用处理时间，新队列架构应使用接收时间评估 freshness。
- P2／条件：多个 getter 跨任务可能组合出不同更新时刻的数据，按值 snapshot 更清楚。

重写为纯 `encode/decode(BoardCommand)`，传输与时钟独立注入，明确量化、溢出、保留字段和未知版本策略。协议字段按实际需求重新设计，不兼容旧 8 字节布局也可以。

### 5.6 MCP25625.h / MCP25625.cpp

文件：[Device/Comm/Inc/MCP25625.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Comm/Inc/MCP25625.h)、[Device/Comm/Src/MCP25625.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Comm/Src/MCP25625.cpp)。

- 已有优点：配置核对、寄存器读回、有限 TX/RX 队列，以及入队临界区已有实现，不是每次调用都直接阻塞发送一帧。
- P2／契约：只支持20MHz晶振和几档比特率，却用一般 `oscillator_hz/bitrate` 配置；应把支持范围显式化或实现可验证的位时序求解。
- P2／设计：init 包含忙等延时与模式轮询；update 中多个阻塞 SPI 操作，单次更新预算可能达到多个 timeout。
- P1／条件：硬件 TX request 清除不等于成功发出，需检查 abort/error/arbitration/bus-off 等结果；当前完成语义与统计不充分。
- P2／设计：部分 receive/modify 结果被忽略，通信失败不易被上层感知；RX drop 计数保存在内部但未形成统一诊断接口。
- P2／调度：补读一次可减少漏边沿，但不能替代“INT 仍低时继续调度”的规则；持续负载下需有预算与后续唤醒。
- P2／并发：TX 入队已有 PRIMASK 保护，但 update 的出队和硬件状态仍要求单一执行者；不应把 volatile count 宣称为通用线程安全队列。
- P2／架构：应是 Can backend，不应该被通用 CAN BSP 头反向包含；发送标准帧、接收扩展帧的能力差异也要明确。

重写：`Mcp25625Controller` 依赖 `SpiDevice`，具名寄存器 codec 与配置表；非阻塞或有预算的推进状态机，输出硬件错误与计数。CanTx 返回入队凭据，完成事件区分实际成功、仲裁/总线错误和取消。主机使用寄存器模型，实机做饱和总线、断线重连和 bus-off 验证。

### 5.7 RC.h / RC.cpp

文件：[Device/Comm/Inc/RC.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Comm/Inc/RC.h)、[Device/Comm/Src/RC.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Comm/Src/RC.cpp)。

- P1／确认：协议配置允许任意 data_length，但 SBUS 解析读取固定位置。0/过短/过大值没有验证，可能出现边界下溢、越界或把非当前帧字节当数据。
- P1／配置：归一化端点没有保证大小关系与非零跨度，可能除零或失真。
- P2／确认：声明 Dbus 枚举但实际更新仅实现 Sbus；不支持的协议不能静默表现为一直离线。
- P2／时间：每次 update 至多返回一帧，在队列积压时按解析时刻刷新在线时间，可能把陈旧命令视为新命令。
- P2／确认：时间0被用作未收帧哨兵，tick0和回绕边界语义有歧义；另有 RTOS ticks 被当毫秒的默认假设。
- P2／策略：failsafe/frame_lost 的连续帧消抖、通道校准和接收器协议混在一起，应拆分。
- P2／接口：逐通道 getter 不提供一致快照，模拟/数字通道与有效位应分别建模。
- 待验证：SBUS 尾字节与各接收器变体的支持范围要按协议/抓包定义；严格单尾字节不自动是通用 SBUS 支持。

重写：纯 `SbusDecoder::consume(ByteView, ReceiveTime)`，长度为编译期协议常量；输出 `RawRcFrame`。通道标定单独 `RcCalibration`，健康/失控策略另建状态机，应用选择最新有效命令。字节流 fuzz 覆盖任意分片、噪声、丢字节、连续帧头与超长输入。

### 5.8 VOFA.h / VOFA.cpp

文件：[Device/Comm/Inc/VOFA.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Comm/Inc/VOFA.h)、[Device/Comm/Src/VOFA.cpp:38](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Comm/Src/VOFA.cpp:38)。

- P1／确认：`snprintf` 返回的是所需长度，不是实际写入长度；代码直接累加，极大浮点格式化可能让 offset 超过缓冲容量。当前 UART/USB 还有长度拒绝，所以不能未经证明就声称已发生任意越界读取，但可以造成截断、格式破坏或整帧发送失败。
- P2／确认：全局 settings 与 tx_buf 是单实例共享状态，不能独立配置多个流，也不支持并发使用。
- P2／接口：头中 extern C 包含 C++ 类依赖、枚举类与引用 API，不是真正可供 C 编译器消费的 C ABI；全量重写直接提供 C++ 接口即可。
- P2／协议：raw float memcpy 依赖 float 表示和字节序，明确 IEEE754 binary32/LE，并以 C++17 `memcpy` 编解码，不使用 C++20 bit_cast。
- P2／契约：绘图接口不报告 busy/断线/参数错；丢包没有统计，发送策略也没有预算。
- P3／文档：UART 阻塞发送注释与当前异步发送路径不一致；FireWater 文本格式应以独立上位机互通确认。

重写：`VofaEncoder` 只格式化，返回已写长度；`TelemetryStream` 依赖 ByteSink，明确满时丢弃策略。固定最大通道数与 `std::array` 足够，无需每帧分配 vector/string。验收包括 FLT_MAX、NaN/Inf策略、最大通道、容量差1和忙时发送。

### 5.9 DM_IMU.h / DM_IMU.cpp

文件：[Device/Modules/Inc/DM_IMU.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Modules/Inc/DM_IMU.h)、[Device/Modules/Src/DM_IMU.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Modules/Src/DM_IMU.cpp)。

- P1／确认行为：任一测量类型到达即更新统一 online/frame_number；单独加速度或温度信息可以掩盖陀螺/姿态已停更，恢复也可能只等到一个不完整类型就成功。
- P1／可靠性：查询一次连发四条 CAN，发送结果全部忽略；mailbox 容量/拥塞会使部分类型长期得不到请求。
- P2／设计：协议解码、CAN 注册、订阅/查询周期、SensorService 与恢复等待耦合，难以单测 codec。
- P2／条件：公开 update(frame) 没有完整 ID/类型契约，当前主要依赖 router 预过滤；新 codec 应明确输入是受信路由帧还是任意总线帧。
- P2／配置：frame_timeout、枚举有效值、ID 范围需要统一构建校验，不能分散依靠下游 register。
- P2／接口：裸 out 数组、has_* 与逐项 getter 不能表达一份带时间的有效数据；零四元数也不应该被默认为可用姿态。
- 待验证：四元数 w 解包用 `(p[2]&0xF8)>>2`，使一个位不参与通常的连续14位解释，与“56位紧排”注释有疑点。应拿原厂帧向量验证是否存在保留位，未取得手册证据前不定性为确定协议 bug。

重写：`DmImuCodec` 输出类型化事件；每个测量有独立时间/序号/有效性；`DmImuSession` 负责请求调度与应答，恢复完成依据所需字段集合和 deadline。四元数验证范数与布局，按协议误差范围决定归一化或拒绝。

### 5.10 EXAMEN_AHRS.h / EXAMEN_AHRS.cpp

文件：[Device/Modules/Inc/EXAMEN_AHRS.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Modules/Inc/EXAMEN_AHRS.h)、[Device/Modules/Src/EXAMEN_AHRS.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Modules/Src/EXAMEN_AHRS.cpp)。

- P1／确认路径：send_subscriptions 连续调用异步 UART transmit，而 UART 只有一个在途 TX。首条成功后其余可 busy，最后 enable 也可能丢弃，但 init 仍宣布成功。这不是简单多加一个 osDelay 就能形成可靠协议。证据：[Device/Modules/Src/EXAMEN_AHRS.cpp:233](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Modules/Src/EXAMEN_AHRS.cpp:233)。
- P1／可靠性：CAN 连续订阅同样忽略发送结果；没有把“已提交、已发送、已应答、已收到目标数据”分开。
- P1／行为：CPU/温度等任意包刷新整体新鲜度，不能证明姿态/角速度仍然可用；恢复也是任一 frame_number 变化即成功。
- P2／设计：UART parser、CAN bit packing、订阅流程和恢复共用巨型类，帧长度定义是负载长度还是总长不直观，需要协议向量核对。
- P2／解析可靠性：头匹配失败/CRC错误后重新同步策略、帧中间长时间停顿、任意分片都应 fuzz；不能把“有 CRC”当作解析器不会失步。
- P2／实时性：drain_uart 和 flush 持续排空循环没有单次预算，在输入持续到达时可能挤占其他设备。
- P2／单位：gyro 对外 deg/s，与库内主要 SI 表达不统一；转换应在协议边界完成。

重写：独立 UART decoder / CAN decoder，共用测量事件类型；`ExamenSession` 按发送完成和可用应答逐步订阅，明确启动状态与重试。每个测量独立 freshness，必要时组装时间容差内的融合输入；通信在线和姿态可用分别返回。

### 5.11 Nooploop_ToF.h / Nooploop_ToF.cpp

文件：[Device/Modules/Inc/Nooploop_ToF.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Modules/Inc/Nooploop_ToF.h)、[Device/Modules/Src/Nooploop_ToF.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Modules/Src/Nooploop_ToF.cpp)。

- 已有优点：有校验和、设备ID匹配、量程/状态有效位，区分“收到帧”和“距离有效”的基础已经存在。
- P2／契约：恢复用新帧而非有效测距判定成功，可以是合理的链路恢复语义，但必须命名清楚，不能上层误解为测距已可用。
- P1／条件：查询发送失败被忽略，却推进 last_query_ms，拥塞时需要等待下一周期且无法诊断。
- P2／确认：负距离被夹到0后丢失原始信息；应保留原始值/错误原因，由有效性决定是否可用。
- P2／设计：UART/CAN parser、周期查询、SensorService、健康状态集中一类；公开 CAN update 依赖外层 ID 过滤。
- P2／实时性：UART drain/flush 没有预算，arrival 与 parse 时间混用。
- P2／协议待验证：UART 32bit 与 CAN24bit 距离的有符号、量纲、设备型号差异要以具体协议版本固定，不能擅自统一 cast。

重写：`TofMeasurement {distance, status, signal, sampled_at/received_at, valid}`；两种 codec 和 Session 分开。每次推进只处理限定字节/帧数，余量留待后续调度。验收无目标、超量程、弱信号、负原始值、错ID、截断和忙时查询。

### 5.12 XD_PowerMeter.h / XD_PowerMeter.cpp

文件：[Device/PowerControl/Inc/XD_PowerMeter.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/PowerControl/Inc/XD_PowerMeter.h)、[Device/PowerControl/Src/XD_PowerMeter.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/PowerControl/Src/XD_PowerMeter.cpp)。

- P2／职责：实际是电压/电流/功率测量，不是功率控制器，目录应迁至 measurement 或具体 device。
- P2／时间：解析时刻替代接收时刻，零 tick 哨兵与固定 ticks 超时需要统一。
- P2／接口：多个 getter 应改为同一份 MeasurementSnapshot，附 validity 与序号。
- P2／配置：物理量范围/异常值策略要明确，不必默认所有合法帧都是真实可信测量。
- 待验证：电流是否允许负值/回馈电流取决于设备协议，当前 uint16 解码不能未经手册就认定错。
- 已有优点：ID 与完整长度检查及注册结果处理，可以转成新 codec 的验收用例。

重写：纯 power-meter codec，输出 SI 测量；功率限制、缓冲能量估计和电机分配是另一个控制组件，不能塞回这个设备驱动。

### 5.13 Sensor.h

文件：[Device/Sensor/Inc/Sensor.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Sensor/Inc/Sensor.h)。

- P2／设计：接口同时承担初始化、阻塞恢复、非阻塞恢复、轮询、健康判定和 Service 管理身份，不同设备被迫实现很宽的基类。
- P2／设计：Sensor 持有 service_owner 与析构脱离回调，基类知道服务层；生命周期双向耦合。
- P2／能力：没有测量结果类型，只能继续向具体类索取数据；接口统一的是管理流程，不是“传感器数据”。
- P2／契约：get_frame_number 在不同设备表示不同字段更新，并且恢复时重置，不能直接作为全局单调序号。
- 已有优点：删除复制移动、防重复管理、保护性非虚析构允许禁止通过基类 delete。**不能把 protected 非虚析构机械判成错误。**

重写：保留必要的小型运行端口如 `IDeviceLifecycle::poll(now)`，测量接口独立。Service 持有引用/句柄，设备不回指 Service；绑定期检查生命周期。若允许基类拥有对象，才使用 public virtual destructor；不拥有则采用受保护析构或清楚的 non-owning 端口契约。

### 5.14 SensorService.h / SensorService.cpp

文件：[Device/Sensor/Inc/SensorService.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Sensor/Inc/SensorService.h)、[Device/Sensor/Src/SensorService.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Sensor/Src/SensorService.cpp)。

- 已有优点：调用方提供固定 Slot，禁止复制、注册错误明确、启动后不允许注册、周期相位处理和有限步骤恢复已有测试。
- P1／条件：update/recover/destructor/get_state 没有内部同步。若分别放到不同任务并发运行，Slot 状态与设备流程可能竞争；顺序单任务调用下不能泛称“必然竞态”。
- P2／设计：拆成两个公开推进函数但没有强制唯一执行者，容易被误用于“采样任务+恢复任务”。
- P2／可测试性：内部直接读 HAL_GetTick，不能作为平台无关服务复用；传入 now 与调度预算更明确。
- P2／语义：Ready 仅表明流程状态，不等于首帧存在或测量有效；硬件传感器与远程模块恢复成功条件也不同。
- P2／生命周期：自动 detach 处理了部分顺序销毁场景，但仍要求 Slot 内存活过 Service，且不能与运行并发析构。
- P2／实时性：逐设备 step 即使只做一次阻塞 SPI，也可能累计多个 timeout，需要总预算与公平性。

重写：一个单拥有者 `DeviceSupervisor::poll(now, budget)`，内部统一调度恢复与采样，消费者只读快照/事件。可用 `std::array<Slot,N>` 直接拥有槽位，或显式 view 注入；设备状态机返回下一 deadline / 需要的 I/O，不在 service 内拼休眠逻辑。

### 5.15 SensorRecovery.h

文件：[Device/Sensor/Inc/SensorRecovery.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Sensor/Inc/SensorRecovery.h)。

- 已有优点：HAL tick量子、DWT频率变化、等待上限和向上取整已有细致检查；恢复步骤可独立推进，值得作为新验证场景。
- P2／依赖：纯恢复流程通过这个头直接耦合 main/HAL、DWT 与 CMSIS-RTOS，所有设备因此继承运行平台。
- P2／设计：同一工具既给 deadline，又在阻塞包装中睡眠/忙等待；需要区分时间判定与执行策略。
- P2／实时性：run_recovery 的通用循环没有统一总 deadline，完成时间依赖各驱动 phase/retry 的正确性；新接口把总预算作为显式输入。
- P2／上下文：阻塞包装必须声明 task-only、内核状态与可休眠条件，不能误在 ISR 或调度器未运行时走 osDelay。

重写：纯 `Deadline/RecoveryStateMachine` 只接收时间；可选 `BlockingRecoveryRunner` 在平台运行层接收 Clock/Sleeper。每个 phase 的最短等待和总超时分别建模。

### 5.16 IMU.h

文件：[Device/Sensor/Inc/IMU.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Sensor/Inc/IMU.h)。

- P2／设计：variant 包装再继承管理接口，并包含全部设备头；如果型号在编译期确定，多出封装和依赖没有收益。
- P2／确认：`set_icm_ranges()` 对 BMI 静默不做事，对 ICM 丢弃失败；调用者无法确认配置被接受。
- P2／设计：自动 Service 注册在构造里发生，注册错误需再查询，依赖装配顺序隐藏。
- P2／接口：gyro/accel 分别 getter，即使各自有临界区也不是同一次联合快照；不能提供采样同步保证。

重写：具体驱动输出共同 `ImuSample`，运行时选型才使用可选 variant 包装。型号专用配置在构建该型号时完成，移除统一外壳里的 `if constexpr` 特例 setter。构造不自动注册。

### 5.17 Gyro.h

文件：[Device/Sensor/Inc/Gyro.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Sensor/Inc/Gyro.h)。

- P2／设计：只有一个 XV7021BB 成员却重复转发大部分方法，增加一层命名而未提供真正独立能力。
- P2／依赖：为了统一管理而耦合 Service，构造自动注册。
- P2／条件：get_state 返回实现内部引用，不能作为跨任务稳定快照。

重写：直接使用具体驱动，输出 `AngularRateSample`；单轴设备明确 axis/valid_axes，不用两个0伪装成已测得完整三轴。需要异构集合时使用小型测量端口或 variant，选择一种主要分派机制即可。

### 5.18 IMU_BMI088.h / IMU_BMI088.cpp

文件：[Device/Sensor/IMU/Inc/IMU_BMI088.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Sensor/IMU/Inc/IMU_BMI088.h)、[Device/Sensor/IMU/Src/IMU_BMI088.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Sensor/IMU/Src/IMU_BMI088.cpp)。

- 已有优点：配置验证、保存中断屏蔽的 RAII、设备 owner abort、逐步恢复、寄存器读回与任务读取临界区已经存在。
- P1／行为：在线与 frame_number 主要依据 gyro，accel 更新没有独立新鲜度；accel 停止仍可能报告 IMU online。证据：[Device/Sensor/IMU/Src/IMU_BMI088.cpp:484](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Sensor/IMU/Src/IMU_BMI088.cpp:484)。
- P2／采样：两颗芯片独立 DRDY，当前数据可能来自不同时刻；两个 getter 不能证明同步，需保留各自 timestamp。
- P2／行为：读取温度会占用一次加速度读取机会；这是采样策略，应公开实际输出频率/丢样诊断，而不是藏在驱动细节里。
- P2／条件：共享 SPI 忙时 DRDY 被直接跳过，丢样缺少统一统计与可选补偿；不能随意排队过期采样，因为读取数据寄存器不一定能重建历史样本。
- P1／生命周期：构造自动注册两条 EXTI，第一条成功第二条失败时没有事务式撤销；销毁也必须解绑，否则上下文悬挂。
- P2／设计：寄存器初始化流程、传输、健康策略与 RTOS 临界区耦合。临界区能否屏蔽相应 IRQ 还取决于优先级，必须实机核对。

重写：BMI 两个采样源分别形成 timestamped sample；用具名配置枚举和 constexpr 寄存器计划。外部 bind EXTI，驱动单拥有者处理事件；温度作为低速独立测量。装配失败可回滚；报告 missed_drdy/bus_busy/io_error 与 continuity。恢复增加 generation，防旧 DMA 结果混入新状态。

### 5.19 IMU_ICM45686.h / IMU_ICM45686.cpp

文件：[Device/Sensor/IMU/Inc/IMU_ICM45686.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Sensor/IMU/Inc/IMU_ICM45686.h)、[Device/Sensor/IMU/Src/IMU_ICM45686.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Sensor/IMU/Src/IMU_ICM45686.cpp)。

- 已有优点：直接/间接寄存器恢复状态机、读回、采样启动互斥、诊断事务占用、错误计数都有实现，不能说“没有状态机/没有并发保护”。
- P2／确认：set_ranges 修改配置但没有同步改硬件/灵敏度，也没有在函数内禁止运行时调用。包装注释要求初始化前，但具体公开接口不强制；新配置必须在 start 前冻结或走完整重配事务。
- P2／数据：一次 burst 包含 accel/gyro/temp，但对外拆为多个 getter，失去一次读取的一致性和时间信息。
- P2／行为：read_raw 诊断路径更新测量值却不更新常规 frame freshness，调用者容易误判数据来源；诊断和采样发布应分开命名。
- P2／条件：忙时 DRDY 直接跳过，没有统一 missed sample 信息；timestamp 是 DMA 完成后的 HAL tick，非精确采样时刻。
- P2／设计：直接使用 FreeRTOS 临界区与 PRIMASK 混合保护，恢复/运行/诊断的允许调用上下文复杂。
- P1／生命周期：EXTI 注册和异步 user 指针要求对象地址长期稳定；已有不可复制基础还不等于已支持任意销毁。

重写：`Icm45686Config` 固定量程/ODR/模式组合，build/start 验证；寄存器模型、配置流程与采样 decoder 分离。按值返回一次 burst 的完整 Sample 与 valid_axes、time、sequence。诊断结果独立返回，不偷偷替换公共最新采样。

### 5.20 Gyro_XV7021BB.h / Gyro_XV7021BB.cpp

文件：[Device/Sensor/Gyro/Inc/Gyro_XV7021BB.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Sensor/Gyro/Inc/Gyro_XV7021BB.h)、[Device/Sensor/Gyro/Src/Gyro_XV7021BB.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Sensor/Gyro/Src/Gyro_XV7021BB.cpp)。

- 已有优点：探测地址、寄存器配置读回、温度符号扩展、busy 与异常区分，以及细致恢复测试；不要把它简化为“缺少检查的读寄存器”。
- P2／实时性：每次 update 多个阻塞 SPI 事务，健康查询与采样频率绑定；高频时需要评估共享总线预算。
- P2／接口：get_state 返回内部引用，诊断状态字段和运行数据同样缺少快照；若全程同一个任务读取可以工作，但不适合跨任务发布。
- P2／语义：单轴采样映射到三轴数组，0不代表其他轴测得零；用明确 valid_axes。
- P2／时间：计数更新时间是处理时间，硬件 ODR 与主机轮询周期不同；若无 DRDY/FIFO支持，不能宣称每次 update 都是唯一新采样。
- P2／设计：错误字节、地址位、寄存器字段和诊断 stage 混合；用分层错误及原始设备状态独立表达。

重写：单轴 `AngularRateSample`、独立诊断快照、可配置低速健康轮询；寄存器交互通过 SpiDevice。对协议不支持的能力明确标记，不为了统一抽象虚构硬件同步保证。

### 5.21 TaskMonitor.h / TaskMonitor.cpp / img.png

文件：[Device/System/Inc/TaskMonitor.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/System/Inc/TaskMonitor.h)、[Device/System/Src/TaskMonitor.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/System/Src/TaskMonitor.cpp)、[Device/System/Inc/img.png](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/System/Inc/img.png)。

- P1／条件：TaskStatus 保存 `pcTaskName` 指针，分多次 UART 发送；若期间任务被删除且名字位于已释放 TCB，延迟格式化可能读取过期指针。动态删除场景应在采集时复制名称。
- P2／设计：公共头按包含顺序定义 FreeRTOS 配置宏，配合 CMake 强制 include 修改内核编译，隐藏副作用过强。
- P2／时间：运行统计直接用32位 DWT cycle counter，要核对内核版本在回绕时的累计逻辑；报告周期小于回绕周期也不自动证明所有任务切换统计正确。
- P2／统计语义：以当前存活任务差值之和作为分母，对新建/删除任务的区间 CPU 占比可能失真；需要定义报告区间和不可归属时间。
- P2／设计：全局单实例采集状态与 UART 文本输出耦合；诊断模块不应拥有通信路径。
- P2／确认：关闭开关时 `TaskMonitor_Update(UART&,...)` 与开启时 `const UART&` 不一致，配置开关改变调用契约。
- P3／确认：容量错误文字写死16，实际容量由宏可配；task_index 的窄类型也应与容量范围匹配。
- P3／资料：img.png 实际为 Algorithm/AHRS 目录截图，与 TaskMonitor 接口无直接关系；移至相应文档资源目录或删除无用途资料，不应在公共 include 目录保存截图。

重写：移到可选 `runtime/freertos/diagnostics`；平台明确配置 runtime stats 时钟，不通过库公共头偷改 FreeRTOSConfig。采集器输出固定容量值快照，格式化器与传输端各自独立。测量采集耗时、调度暂停时间与丢报告数，诊断不得显著扰动被测系统。

## 6. 构建、第三方代码与测试文件

### 6.1 Unimux/CMakeLists.txt

文件：[CMakeLists.txt](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/CMakeLists.txt)。

- P2／设计：单一 thm 静态目标编译全部算法、设备和平台实现。静态链接可能丢弃未引用段，但不会免除全部源码的编译依赖和公开头耦合。
- P2／确认：所有 include 目录 PUBLIC 平铺，容易出现同名头和隐式依赖；公开头路径应使用 `thm/...`。
- P2／确认：PUBLIC 绑定调用方固定 target `stm32cubemx`，算法不能独立构建；库本身缺少明确 C++17 编译要求。
- P1／集成：无条件修改 FreeRTOS target，并使用 GCC `-include`，导致目标不存在、编译器不同、配置不一致时集成失败。证据：[CMakeLists.txt:71](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/CMakeLists.txt:71)。
- P2／设计：测试各自建立工程，没有统一测试入口、功能开关、平台能力选择或安装导出边界。
- P2／配置：CMSIS matrix check 定义应通过后端目标一致控制，不能只看 thm 一个私有宏是否设置。

重写：独立库工程可被 add_subdirectory 使用；`thm::math/control/protocol/devices/stm32/freertos` 为模块目标别名。配置检查由库自己报告，调用方提供板级目标。所有硬件/RTOS扩展可选；**不修改调用方 target 的 compile options**。

### 6.2 third_party/cmsis_dsp_matrix 的六个 C 文件

文件：[third_party/cmsis_dsp_matrix/arm_mat_add_f32.c](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/third_party/cmsis_dsp_matrix/arm_mat_add_f32.c)、[third_party/cmsis_dsp_matrix/arm_mat_init_f32.c](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/third_party/cmsis_dsp_matrix/arm_mat_init_f32.c)、[third_party/cmsis_dsp_matrix/arm_mat_inverse_f32.c](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/third_party/cmsis_dsp_matrix/arm_mat_inverse_f32.c)、[third_party/cmsis_dsp_matrix/arm_mat_mult_f32.c](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/third_party/cmsis_dsp_matrix/arm_mat_mult_f32.c)、[third_party/cmsis_dsp_matrix/arm_mat_sub_f32.c](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/third_party/cmsis_dsp_matrix/arm_mat_sub_f32.c)、[third_party/cmsis_dsp_matrix/arm_mat_trans_f32.c](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/third_party/cmsis_dsp_matrix/arm_mat_trans_f32.c)。

| 文件 | 当前问题/限制 | 重写决定 |
|---|---|---|
| arm_mat_init_f32.c | 描述符不拥有数据，复制包含描述符的对象不能自动复制所有权 | 不公开长期自引用 descriptor；调用时临时建 view |
| arm_mat_add_f32.c | 维度检查由宏控制，不负责非法地址、寿命或 NaN | 类型层保证维度，后端只执行计算 |
| arm_mat_sub_f32.c | 同上，别名支持不能靠猜测 | 对每个操作声明可否原地运算 |
| arm_mat_mult_f32.c | scratch/输入输出别名、维度和浮点舍入需要契约 | 独立后端一致性测试，避免外部直接使用 scratch |
| arm_mat_trans_f32.c | 不应假定任意输入输出重叠均被支持 | 新 Matrix API 明确 out-of-place 约束 |
| arm_mat_inverse_f32.c | Gauss-Jordan 求逆数值敏感；返回成功不代表条件良好或所有结果有限 | 优先对需要的系统做分解求解，保留求逆时做病态/奇异测试 |

这六个是第三方 C 实现，**无需为了“现代 C++”把成熟底层循环全改写成模板**。需要修的是来源固定、版本、许可资料、编译选项、后端接口与测试。部分文件标注 CMSIS-DSP V1.6.0/Apache-2.0，重整为完整可追溯 vendor 包，避免与固件已链接的其他 CMSIS-DSP 实现重复提供相同符号。不得无依据修改上游公式或删版权头。

### 6.3 Tests/AHRS

文件：[Tests/AHRS/CMakeLists.txt](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/AHRS/CMakeLists.txt)、[Tests/AHRS/AHRS_Test.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/AHRS/AHRS_Test.cpp)。

- 已有静止、恒定转速、倾斜、重力对准/暖机、set_yaw、非法输入/配置、偏置和门控场景，本次实际通过。
- CMake 将具体源码列表再抄一份，且无编译器条件使用 GCC flags；重写后链接被测模块 target，通过编译器条件配置警告。
- 测试量主要是合成场景；需要加入复制语义、有限但极端输入、丢样、变周期、长时协方差与独立真值。
- 相同门控规则的后端互比不等于独立验证；ready 不应仅按旧行为断言，要按新定义重写用例。

### 6.4 Tests/BSP

文件：[Tests/BSP/CMakeLists.txt](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/BSP/CMakeLists.txt)、[Tests/BSP/BSP_Test.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/BSP/BSP_Test.cpp)、[Tests/BSP/mocks/main.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/BSP/mocks/main.h)。

- BSP_Test 已覆盖 F4/H7 条件分支、SPI 事务归属/迟到回调/abort、I2C、ADC、PWM、DWT/tick 等场景，有实用故障注入价值。
- 单一大测试文件+巨大 main.h mock 难以发现与真实 HAL 签名或行为的偏差，建议按外设拆 fixture，mock 接口与真实头编译检查分开。
- 没覆盖 UART/CAN/RS485/Flash/USB/EXTI 的完整行为，不能用“BSP tests”名称概括所有硬件接口已经验证。
- 当前 GNU 属性和 flags 使测试并非所有 C++17 主机编译器开箱即用；本次未成功执行该套，具体记录见第11节。
- mock 验证 cache API 被调用，不证明真实 DMA 内存域、cache line 邻居污染或 NVIC 优先级正确。

### 6.5 Tests/Host

文件：[Tests/Host/arm_math.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/Host/arm_math.h)、[Tests/Host/arm_math.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/Host/arm_math.cpp)。

- 这是主机替身，不是生产 CMSIS 代码；求逆用自建增广矩阵/主元选择/阈值，与生产实现数值路径不同。
- 因此 AHRS 主机通过不等价于 ARM CMSIS 后端数值等价；需要两套后端同一向量对照，尤其奇异阈值和接近奇异输入。
- 重写后通过显式 MathBackend 选择；普通纯算法测试优先使用生产便携后端，替身仅模拟必要接口。

### 6.6 Tests/Probe

文件：[Tests/Probe/CMakeLists.txt](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/Probe/CMakeLists.txt)、[Tests/Probe/Filter_Probe.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/Probe/Filter_Probe.cpp)。

- 实际是多 AHRS 的仿真/参数扫描工具，不是普通数字滤波器单元测试，命名应改为 attitude_benchmark/simulation。
- 主要打印结果并返回0，没有统一通过阈值，不应加入 CI 后仅凭 exit0宣称算法质量合格。
- CMake 写死 MSVC `/utf-8`，注释因旧 MinGW 缺 optional 而要求 MSVC，这属于当前工具版本限制，不是 C++17 程序只能由 MSVC 编译。
- 重写为可复现输入数据/随机种子、配置、误差指标、机器可读结果；基准和正确性测试分开。加入运动真值和观测器噪声独立建模，防止比较器和被测算法共享同一错误假设。

### 6.7 Tests/Sensor 的各测试文件

文件入口：[Tests/Sensor/CMakeLists.txt](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/Sensor/CMakeLists.txt)。

| 文件 | 已有验证价值 | 重写后补充/调整 |
|---|---|---|
| [Tests/Sensor/BMI088RecoveryTest.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/Sensor/BMI088RecoveryTest.cpp) | 芯片初始化顺序、延迟、寄存器、失败、采样/恢复 | 双采样源时间、部分 EXTI 绑定失败、missed DRDY、generation |
| [Tests/Sensor/ICM45686RecoveryTest.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/Sensor/ICM45686RecoveryTest.cpp) | 直接/间接配置、恢复、错误与采样 | 运行时改量程契约、诊断和正常采样隔离、一致 burst 快照 |
| [Tests/Sensor/XV7021BBRecoveryTest.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/Sensor/XV7021BBRecoveryTest.cpp) | 多地址探测、配置、温度、异常、恢复步骤 | 同一硬件样本重复轮询、健康查询预算、单轴有效性 |
| [Tests/Sensor/SensorRecoveryWaitTest.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/Sensor/SensorRecoveryWaitTest.cpp) | 粗tick、DWT频率、上限、等待与异常 | 注入新 Clock，纯 deadline 与 Sleeper 分开测试 |
| [Tests/Sensor/SensorServiceTest.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/Sensor/SensorServiceTest.cpp) | 固定存储、注册/销毁顺序、状态转换、周期 | 新 supervisor 的单写者契约、公平性与总预算 |
| [Tests/Sensor/ManualSensorLinkTest.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/Sensor/ManualSensorLinkTest.cpp) | 不依赖 Service 的驱动使用、复制约束 | 独立设备 target 的头自包含与最小链接验证 |
| [Tests/Sensor/SensorServiceIntegrationTest.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/Sensor/SensorServiceIntegrationTest.cpp) | 多设备并行采样、故障隔离、恢复、时间量子 | 真实时间戳、总线饥饿、事件溢出和可观测数据缺口 |

这些测试可以作为重写时的协议与时序证据，但断言需要改写为新接口/新契约；不要求旧类型和旧流程继续存在。CMake 的重复源码列表改为链接模块目标，GCC flags 按编译器分支设置。

### 6.8 Tests/Sensor/models

文件：[Tests/Sensor/models/Bmi088Model.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/Sensor/models/Bmi088Model.h)、[Tests/Sensor/models/Icm45686Model.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/Sensor/models/Icm45686Model.h)、[Tests/Sensor/models/Xv7021BbModel.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/Sensor/models/Xv7021BbModel.h)。

三者分别模拟对应芯片的寄存器和初始化交互，适合验证驱动发了什么。但模型与驱动都由项目代码表达，可能共享错误。重写后逐个记录协议来源、手册版本、预期时序和抓包向量；至少部分向量必须来自独立手册/实际记录，不能只把驱动输出录下来当黄金标准。模型中添加明确故障场景，而不是不区分地址/状态一概返回成功。

### 6.9 Tests/Sensor/mocks 的各文件

| 文件 | 问题与重写定位 |
|---|---|
| [Tests/Sensor/mocks/main.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/Sensor/mocks/main.h) | 板级/HAL替身，不应成为纯算法头能够编译的必要条件；新 core 不依赖它 |
| [Tests/Sensor/mocks/SPI_BSP.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/Sensor/mocks/SPI_BSP.h) | 替换整套旧SPI API，可能与真实实现漂移；改为实现新 SpiPort 的 fake |
| [Tests/Sensor/mocks/EXTI_BSP.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/Sensor/mocks/EXTI_BSP.h) | 模拟路由，加入重复绑定/销毁/迟到IRQ；不等于真实 NVIC 验证 |
| [Tests/Sensor/mocks/DWT_BSP.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/Sensor/mocks/DWT_BSP.h) | 人工周期时间适合可重复测试；新统一 FakeClock 不假装所有系统时钟等价 |
| [Tests/Sensor/mocks/cmsis_os2.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/Sensor/mocks/cmsis_os2.h) | osDelay 模拟不具有真实调度语义；阻塞运行器单独测试 |
| [Tests/Sensor/mocks/FreeRTOS.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/Sensor/mocks/FreeRTOS.h) | mock critical 宏不证明IRQ屏蔽正确；平台临界区需要专门验证 |
| [Tests/Sensor/mocks/task.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/Sensor/mocks/task.h) | task API 替身应限于 runtime adapter 测试，不被设备协议依赖 |
| [Tests/Sensor/mocks/SensorTest.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/Sensor/mocks/SensorTest.h) | fake环境总入口，职责较宽；拆 FakeClock/FakeSpi/FakeIrq fixture |
| [Tests/Sensor/mocks/SensorTest.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/Sensor/mocks/SensorTest.cpp) | 集中维护模拟状态/时序；按实例隔离，确保一个测试不残留另一个测试的注册与时间 |

### 6.10 Tests/Sensor/Arm

文件：[Tests/Sensor/Arm/CMakeLists.txt](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/Sensor/Arm/CMakeLists.txt)、[Tests/Sensor/Arm/toolchain.cmake](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/Sensor/Arm/toolchain.cmake)。

- 有 ARM 编译验证入口是优点，但依赖额外 framework 根目录；编译整个静态库不等价于运行硬件测试。
- H7/F4 分支与 HAL 头/RTOS port/芯片宏需按精确板卡确认；不能用一个大系列名字替代真实目标能力。
- 重写后 toolchain 只描述编译器/CPU/ABI，board preset 提供芯片/链接/DMA/RTOS配置。生产 target 编译检查、最终固件链接、实际运行测试分别报告，避免把 archive build 当链接通过。

### 6.11 .clang-format / .gitignore

文件：[.clang-format](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/.clang-format)、[.gitignore](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/.gitignore)。

- `.clang-format` 是有效的统一格式资产，没有发现功能性缺陷。`ColumnLimit: 0` 与禁止短函数同一行会产生另一种可读性取舍；新库可设适当行宽并固定 clang-format 版本，由 CI 检查。格式规则不能代替依赖和接口审查。
- `.gitignore` 已覆盖常见构建、IDE和目标文件，没有理由为重写而全部删除。新目录增加主机可执行文件、基准结果/临时日志等忽略规则时，应按输出位置限定，避免误忽略真实协议样本和文档。配置样本与公开 CMakePresets 可以入库，机器私有路径留在 UserPresets。

## 7. 建议的新目录与依赖结构

不延续 Inc/Src+大类堆叠，也不把所有接口都做成抽象基类。建议公开头按库命名空间组织，第三方、平台和运行适配独立。

```text
Unimux/
  CMakeLists.txt
  cmake/                         # 编译器工具链、选项与target导出
  include/thm/
    core/                        # Result、ByteView、单位、时间值、固定容量工具
    math/                        # Vec3、Rotation、Matrix、statistics
    control/                     # PID、滤波器、前馈、angle unwrap
    attitude/                    # 各姿态算法的独立公共API
    transport/                   # CanFrame、I/O端口、事务/完成类型
    protocol/                    # CRC、SBUS、VOFA等纯codec
    devices/                     # 芯片/设备会话与状态类型
  src/
    math/ control/ attitude/ protocol/ devices/
  platform/stm32/
    include/thm/stm32/            # HAL绑定、SpiBus、CanBackend、FlashRegion等
    src/                         # 最小C ABI回调桥、cache/IRQ实现
  runtime/freertos/
    include/thm/freertos/         # 静态队列、通知、快照与诊断适配
    src/
  third_party/
    cmsis_dsp/                   # 固定版本/来源/许可
    vqf/                         # 原始代码+明确补丁
  tests/
    unit/ contract/ model/ numerical/ integration/
    support/                     # FakeClock/FakeSpi/芯片模型
  benchmarks/                    # 仿真与性能测量，不混入普通单测
  docs/                          # 架构、协议、上下文与硬件验证
```

```mermaid
flowchart TD
    Core[core: 值类型/时间/错误] --> Math[math与control]
    Core --> Ports[transport端口与帧]
    Core --> Codec[纯protocol codec]
    Math --> Attitude[attitude算法]
    Ports --> Devices[devices: 芯片/设备状态机]
    Codec --> Devices
    Ports --> Stm32[platform/stm32: HAL适配]
    Core --> Rtos[runtime/freertos: 队列/快照/通知]
    Devices --> Supervisor[设备运行监督器]
    Core --> Supervisor
```

箭头表示“向上游能力构建下游组件”，不是 include 方向；例如 Devices 使用 Ports，而 Ports 不包含 Devices。STM32 adapter 实现端口，设备不包含 STM32 adapter 头。图中没有 User 业务架构，仅描述库内部边界。

### 7.1 每层的允许与禁止

| 层 | 可以知道 | 不应知道 |
|---|---|---|
| core | 标准C++17、固定容量和值语义 | HAL、FreeRTOS、具体机器人 |
| math/control/attitude | 基础类型、数值后端、显式dt | GPIO、任务句柄、UART日志 |
| protocol | 字节/帧/协议常量 | 总线启动、osDelay、设备重试策略 |
| devices | 传输端口、测量状态、设备流程 | HAL全局句柄、控制任务或机器人模式 |
| platform/stm32 | 具体HAL、IRQ、DMA/MPU/cache | SBUS通道业务、姿态算法与电机控制策略 |
| runtime/freertos | RTOS、静态通道与通知 | 芯片寄存器协议和具体机器人全局对象 |

### 7.2 不兼容重写后哪些东西直接删除

删除空 Motor_Service、只为旧 API 转发的 Gyro 外壳、含型号特例 setter 的统一 IMU 外壳、weak 全局协议钩子、自动跨服务注册构造函数、带机器人字段的基础 BoardComm、公开可改矩阵 scratch、算法的 main.h 依赖，以及库对 FreeRTOS target 的强制注入。

AHRS/Motor 的 variant 外壳如果没有真实运行时选型需求也直接删除。需要保留时，把它们作为可选组合组件重新设计，不要求新外壳复刻旧方法集。

## 8. C++17 接口设计：具体到怎么写

以下代码是**新接口草图**，用于表达契约，不是已经加入库、可直接链接运行的实现。所有草图仅使用 C++17 能力。

### 8.1 字节视图、结果与回调

```cpp
namespace thm {
struct ByteView {
    const std::uint8_t* data;
    std::size_t size;
}; // 不拥有内存；size>0时data必须有效

enum class IoError : std::uint8_t {
    InvalidArgument, Busy, QueueFull, Timeout, Cancelled,
    Nack, Disconnected, HardwareFault
};

template<class T, class E>
class Result; // 封装variant<T,E>等；构造强制选择成功或失败

struct TransferId {
    std::uint16_t slot;
    std::uint32_t generation;
};

struct Completion {
    TransferId id;
    std::size_t transferred;
    // 结果类型必须能表达成功；不要拿IoError的某个错误值冒充成功
    Result<std::size_t, IoError> result;
};
}
```

注意事项：

- C++17 没有 `std::span/std::expected/std::bit_cast`，不可把它们写进“C++17方案”里；使用小型自有 view/result 或经评估的嵌入式库。
- view 不拥有寿命。异步请求必须选择“提交时复制”“明确buffer租约”“固定池块句柄”其中一种，不能只换个 Span 名字就消除悬挂。
- 单纯“无值”用 `optional`，需要失败原因用 Result；纯判定返回 bool 即可，不把全部函数都复杂化。
- 回调可用非分配的 `{void* context, function pointer}`，内部这个 void* 是类型擦除，不等于暴露全局对象。通过模板绑定成员函数，绑定时保证签名和寿命；异步运行中不得随意更换 context。
- `std::function` 可在少数非实时构建逻辑中评估，但不默认用于 ISR/DMA热路径；它可能分配，也隐藏所有权。

### 8.2 不变量与资源类型

```cpp
class SpiBus final {
public:
    SpiBus(const SpiBus&) = delete;
    SpiBus& operator=(const SpiBus&) = delete;
    SpiBus(SpiBus&&) = delete;
    SpiBus& operator=(SpiBus&&) = delete;

    [[nodiscard]] Result<TransferId, IoError>
    try_submit(const SpiTransaction& request) noexcept;

    void poll(TimePoint now) noexcept;  // 明确唯一执行上下文
};
```

RAII 应用于确定可结束的资源：临界区 guard、锁、Flash unlock、订阅token/缓冲租约。嵌入式静态对象销毁可能永不发生，因此 **不能只指望析构函数完成必须及时发生的硬件 stop**，需要显式 `stop/cancel` 并验证返回结果。

总线模式/频率/CS 放在 SpiDevice 配置，驱动不每次传输再传 GPIO。设备配置先完整验证，再进行 bind/start，不允许“部分已经注册，返回失败却无法清理”的构造副作用。

### 8.3 纯算法的值接口

```cpp
struct PidInput {
    float setpoint;
    float measurement;
    Seconds dt;
    float applied_output; // 用于饱和tracking；不需要时可另设专用接口
};

struct PidOutput {
    float requested;
    float limited;
    bool saturated;
};

class Pid final {
public:
    [[nodiscard]] Result<PidOutput, NumericError>
    step(const PidInput& input) noexcept;
    void reset(float measurement, float initial_output) noexcept;
private:
    PidConfig config_;
    PidState state_;
};
```

不要把目标 setter 写成“调用一次就计算一次 PID”。控制计算在显式 step 中发生，每次调用都有 dt。数值失败时要么保持上次有效状态并返回错误，要么进入定义好的 reset/fault；不要悄悄产出 identity/0 并返回成功。

### 8.4 测量与姿态结果

```cpp
struct ImuSample {
    Vec3 acceleration_mps2;
    Vec3 angular_rate_radps;
    float temperature_c;
    TimePoint gyro_at;
    TimePoint accel_at;
    TimePoint received_at;
    std::uint32_t sequence;
    std::uint32_t generation;
    SampleValidity validity;
};

struct AttitudeEstimate {
    Rotation body_to_navigation;
    Vec3 gyro_bias_radps;
    TimePoint estimated_at;
    std::uint32_t sequence;
    EstimateQuality quality;
    UpdateMode update_mode; // PredictedOnly/Corrected/Rejected等
};
```

所有算法说明坐标系、重力符号、角速度单位、四元数分量顺序和乘法方向。标定/轴映射在独立基础处理模块完成，避免每种算法重复做一套。6轴无磁/外部航向约束时 yaw 的不可观测性应体现在质量描述中，不用 warmup 结束来暗示航向绝对可靠。

多个时间字段不是要求硬件凭空提供精确采样时间：不能获得时明确估算来源与精度，最低也区分数据到达和解析发布时刻。

### 8.5 什么时候用模板、variant、虚函数

| 手段 | 合适用途 | 不建议用途 |
|---|---|---|
| `std::array<T,N>` | 固定池、固定维矩阵、小型帧/采样 | 代替所有缓冲寿命管理 |
| 模板/`if constexpr` | 维度、容量、明确可消除的后端差异 | 每个设备套多层CRTP，让业务错误变成长模板报错 |
| `std::variant` | 有限且确需运行时选择的算法/命令集合 | 每个实例同时依赖所有设备，掩盖能力差异 |
| 小型虚端口 | 运行时注入传输/时钟，fake替换；调用频率可接受 | 把全部数据结构继承成复杂层级 |
| 直接具体类型 | 编译期固定型号、无异构集合 | 为“统一”增加纯转发包装 |
| `constexpr` | 型号常量、查表、位字段规则、可校验配置 | 将运行时硬件行为强行变成编译期配置 |
| `optional/Result` | 数据不存在/错误原因 | 为每个简单getter增加不必要层级 |

虚函数不要求动态分配，variant 也不是天然零成本；实际比较 `.text/.bss`、栈、周期、可读性后选用。动态分配、异常、RTTI在实时路径默认禁用，但这不意味着不能使用标准库值类型。

## 9. 任务间、模块间通信：减少 extern 的具体方案

目标是减少**隐式共享可变对象**。单纯把 `extern Motor motor` 改成 `Motor::instance()` 或全局 `Context::get()`，依赖仍然隐藏，并发问题仍在。

### 9.1 所有权规则

1. 每条总线有一个执行者，统一启动传输和处理完成；其他模块提交值请求。
2. 每个有状态设备/控制器只有一个写者，其他任务只读取已发布数据或提交命令。
3. 装配位置持有对象，构造函数传入引用或端口；对象关系显式，不通过任意模块的全局头寻找依赖。
4. 驱动回调只完成有限硬件处理并发布事件/数据，禁止在反馈 decoder 中自动调用 enable、阻塞恢复或复杂控制。
5. 不复制 HAL 句柄、RTOS拥有者或内部带自引用 descriptor 的对象到消息队列。

这些规则只规定库的端口与执行模型，不要求本次改写 User 层。

### 9.2 按消息语义选通道

| 内容 | 推荐 | 满/慢消费者时的行为 |
|---|---|---|
| 最新电机反馈、遥控状态、姿态、功率测量 | `Latest<T>` 快照 | 覆盖旧状态，保留序号让读者看到跳帧 |
| 必须逐条处理的配置、故障转换、订阅应答 | 固定容量 Queue | 返回 QueueFull，定义重试/丢弃/故障策略 |
| 高频传感器原始采样，需要每帧积分 | SPSC采样环或固定块池 | 报丢样数，时间戳暴露缺口；不能无声只留最后一帧 |
| 唤醒“数据已到/可继续推进” | task notification/事件位 | 允许合并唤醒，但数据保存在队列/快照，不靠通知承载完整帧 |
| 参数配置结果 | Request/Reply + request_id | 超时、取消与迟到应答有明确归属 |
| 持续电机目标值 | 带deadline的最新命令槽 | 过期即不再施加；不要积压几十帧旧控制目标 |
| 失能/停机 | 独立锁存意图+确认流程 | 不能因普通数据队列满而被覆盖；具体失能能力以设备为准 |

“最新状态”和“每个事件”不能全部用一个消息总线。库也不必先实现全局发布订阅框架；少量强类型端口更容易跟踪数据流和预算。

### 9.3 快照如何实现才安全

最先实现可证明正确的方式：同一任务内部直接按值使用；任务间小快照用互斥保护的复制；ISR写、任务读时使用能够屏蔽该 ISR 的短临界区，或RTOS提供的正确 FromISR 通道。

必须明确保护范围。FreeRTOS 的 task critical 通常不屏蔽所有优先级中断，若写者IRQ高于屏蔽阈值，单靠它不够。双核/缓存一致性又是另一套约束，不能把单核结论直接扩展。

若性能实测要求无锁：单生产者单消费者队列可用 acquire/release 索引和不相交槽所有权；锁自由原子宽度必须与 MCU/工具链核对。**不建议写“前后读序号，中间 memcpy 非原子结构体”的普通 seqlock**：在标准 C++ 并发模型下可能仍是数据竞争。普通双缓冲若读者长期持有旧指针，写者下一轮重用同一块也不安全。需要读者租约/固定池/真正经过证明的发布协议。

### 9.4 FreeRTOS 消息的类型约束

```cpp
template<class T, std::size_t N>
class StaticQueue {
    static_assert(std::is_trivially_copyable_v<T>,
                  "FreeRTOS按字节拷贝的队列要求消息可平凡复制");
    // 内部拥有StaticQueue_t与固定storage；不可复制移动
    // 提供task与FromISR的不同入口，返回明确状态
};
```

`trivially_copyable` 只是必要检查之一：消息即便只含一个裸指针，也可能平凡可复制但寿命无效。因此默认发送拥有数据的定长值；大块数据发固定池句柄，完成消费后归还。不得把 `std::string/vector/拥有资源的variant` 直接塞给只做字节复制的 C 队列。

### 9.5 extern 还能出现在哪里

允许而且正常的边界：

- HAL要求的 `extern "C" void HAL_...Callback(...)`，因为这是链接约定，不是共享业务状态。
- 板级生成的 C 句柄在**单一绑定实现文件**引用，例如把 hspi 传给 SpiBus，其他设备不直接引用。
- 启动代码、链接脚本边界符号或明确的硬件寄存器定义。

HAL桥内部可有一个私有、启动前配置并冻结的 handle→instance router，它是与 HAL 集成的受限全局状态，不需要追求全工程一个静态变量都没有。关键是范围小、唯一所有者、初始化明确、无任意查询式业务访问。

不允许作为日常模块通信方式：公开全局 motor/imu/ahrs/rc、公开可变消息结构体、全局 ServiceLocator、各任务通过 extern 同时改一个控制器。

### 9.6 依赖注入示意

```cpp
class Bmi088 {
public:
    Bmi088(SpiDevice& accel, SpiDevice& gyro, Clock& clock);
    [[nodiscard]] Result<ImuSample, DeviceError> read_sample();
};

class AttitudeProcessor {
public:
    explicit AttitudeProcessor(AttitudeEstimator& estimator);
    [[nodiscard]] Result<AttitudeEstimate, NumericError>
    process(const ImuSample& sample);
};
```

处理器不需要 extern imu；它接收一份值。驱动不需要 extern spi；它接收明确设备端口。库对象通常无需知道RTOS任务句柄，只有负责唤醒的运行适配器持有通知目标。

## 10. 构建策略与重写实施顺序

### 10.1 目标与编译检查

```cmake
add_library(unimux_core INTERFACE)
add_library(thm::core ALIAS unimux_core)
target_compile_features(unimux_core INTERFACE cxx_std_17)
target_include_directories(unimux_core INTERFACE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)

add_library(unimux_control STATIC src/control/pid.cpp)
add_library(thm::control ALIAS unimux_control)
target_link_libraries(unimux_control PUBLIC thm::core)
set_target_properties(unimux_control PROPERTIES CXX_EXTENSIONS OFF)

# STM32、FreeRTOS、特定设备按配置建立独立目标。
# GNU/Clang的-pedantic-errors、MSVC的/permissive-按编译器设置。
# 不向调用方的FreeRTOS目标强行添加-include。
```

`cxx_std_17` 表示最低能力，不自动证明没有扩展；CI 需要标准严格模式，至少检查指定初始化等C++20语法。公开头逐个做自包含编译，避免依靠别的头碰巧先 include。

纯算法/codec 主机测试不需要复制 main.h。平台 contract 测试使用 fake HAL，另做真实HAL头编译检查。ARM 最终链接检查异常、RTTI、heap、浮点 printf 和静态初始化引入；需要这些能力时显式说明，不靠“用了现代C++”推断一定更大或一定更快。

### 10.2 推荐实施顺序：新系统从基础契约建立

| 顺序 | 交付物 | 通过条件 |
|---|---|---|
| 1 | 新目录/targets、错误/时间/字节/单位/帧类型 | core独立C++17编译；头自包含；没有HAL/RTOS依赖 |
| 2 | FakeClock、FakeTransport、严格codec测试框架 | 能注入busy/timeout/迟到完成/字节分片 |
| 3 | STM32总线、DMA/cache、IRQ桥与单拥有者契约 | 每事务唯一终态，资源冲突不破坏在途操作 |
| 4 | 数值类型、PID/滤波/统计/四元数与矩阵 | 独立参考向量、异常输入不污染状态 |
| 5 | 新设备codec与状态机 | 无隐式enable/恢复，配置合法，数据附时间与有效性 |
| 6 | AHRS各独立算法与统一结果语义 | 时间模型清楚，拒绝/降级可诊断，数值验证通过 |
| 7 | 可选FreeRTOS通道/supervisor/诊断 | 单写者、静态容量、满队列/超时行为经验证 |
| 8 | 真实板卡装配与系统验证 | DMA/NVIC/波形/控制安全语义/长期运行均有记录 |

这是从零建立新库的依赖顺序，不是兼容迁移方案。旧库可以作为只读行为参考；新系统不提供旧 API 过渡层。每完成一个基础模块先验证其契约，再建立依赖它的模块，避免一次写完后才发现基础时间/缓冲模型不成立。

### 10.3 全量重写必须保留的工程约束

- 固定容量必须有依据：峰值输入速率×消费者最长不运行时间+余量，而不是统一拍脑袋写16/128。
- 每个队列、缓冲池、variant/矩阵实例统计 `.bss` 成本；栈上大矩阵、格式化缓冲和递归一律纳入最坏栈预算。
- 采样中断、HAL启动、cache维护、队列发布记录最坏周期；有界工作优先于平均速度。
- 驱动每次poll说明最多处理多少帧/字节/事务，超出时如何继续推进，不无限排空繁忙输入。
- 每个配置标明单位、范围、缺省值依据和运行中能否修改。
- 静态全局对象只存依赖，不在系统时钟/外设尚未初始化时操作硬件；启动阶段显式 bind/configure/start。
- 统一格式和命名是必要基础，但代码行数减少、模板更多、extern更少都不能代替可验证的可靠性。

## 11. 本次已做的验证与后续验收清单

### 11.1 已执行的验证

本次只读审查库源码；构建和临时探针均在系统临时目录执行，没有修改原测试/生产源码。

| 项目 | 结果 | 证据范围 |
|---|---|---|
| AHRS_Test | 通过 | 当前四后端包装与已有合成场景 |
| SensorRecoveryWaitTest | 通过 | 当前时基/等待保护逻辑 |
| BMI088RecoveryTest | 通过 | 当前芯片模型恢复与采样 |
| ICM45686RecoveryTest | 通过 | 当前芯片模型恢复与采样 |
| XV7021BBRecoveryTest | 通过 | 当前芯片模型恢复与采样 |
| SensorServiceTest | 通过 | 当前服务注册/生命周期/顺序状态机 |
| ManualSensorLinkTest | 通过 | 当前脱离Service的最小使用 |
| SensorServiceIntegrationTest | 通过 | 当前多设备模型集成 |
| Filter_Probe | 编译成功，未据此判定算法优劣 | 仿真工具没有普通测试式统一通过阈值 |
| Kalman/PID/AccelGate临时探针 | 复现三项边界问题 | 见下方输出 |
| BSP_F4_Test / BSP_H7_Test | 未成功构建执行 | MinGW工具链试编译失败；MSVC不识别生产BSP中的GNU属性 |
| ARM最终固件链接/硬件运行 | 本次未执行 | 本文不作实机正确性保证 |

成功测试使用 MSVC 19.44.35217、Ninja、C++17；临时 CMake 入口仅把原测试的 GCC 警告参数换为 MSVC `/W4 /UNDEBUG /utf-8`，保持测试源码与被测逻辑不变。标准断言启用。8个CTest项目全部通过。

临时探针的关键输出：

```text
kalman_copy_alias=1 pid_dt_zero_finite=0 gate_nan_config_error=0
```

分别表示：复制后Kalman矩阵仍别名到原对象；dt=0的PID输出非有限；NaN重力配置没有触发AccelGate配置错误。Flash/RS485/WS2812/DM/EXAMEN问题是代码路径证据，本次没有声称做了实机复现。

本次 BSP 构建失败属于测试可移植性/当前工具环境限制，不能记为测试通过，也不能推断这些已有BSP功能全部错误。

### 11.2 新库最小验收矩阵

| 范围 | 必须验证 |
|---|---|
| 标准与结构 | 严格C++17、公开头自包含、无跨层include、禁复制资源、可复制算法值语义 |
| codec | 独立协议向量、边界长度、端序/符号、错误头尾/CRC、随机分片、噪声fuzz、无堆分配 |
| 总线 | busy重入、启动失败、error/abort/timeout、迟到IRQ、generation、防双完成、队列满 |
| RS485 | 旧帧忙时新请求不改变DE；真正TC后释放；全部异常终态释放 |
| Flash | 随机payload写读一致、非对齐策略、跨边界、未擦除、program unit、读回、控制器互斥、断电 |
| 执行器 | 禁止失能后自动使能、命令过期、反馈过期、发送失败、重连默认行为、非法数值 |
| 数值算法 | 独立高精度参考、NaN/Inf/极端有限输入、小角/奇异输入、状态事务性、协方差性质 |
| 传感器 | 配置读回、DRDY丢失、SPI忙、时间戳/采样缺口、部分测量停更、恢复世代隔离 |
| 通信原语 | 单写者/SPSC条件、队列溢出、通知合并、对象寿命、块回收、ISR优先级约束 |
| 上板 | H7 cache开关/MPU与DMA实际一致、IRQ优先级、波形/采样率、bus-off、长期运行与回绕 |
| 资源 | 最坏栈、静态RAM、ISR耗时、最长poll、总线占用、日志/监控对实时性的影响 |

最值得优先落实的三个新设计决定是：**设备状态只有一个写者；数据是带时间和有效性的值；所有异步请求都有明确的所有权与唯一终态。** 这三点成立后，再用 C++17 类型系统把它们固定下来，现代化才会改善整体逻辑，而不是只改变代码外观。

## 附录 A：原有128个文件覆盖索引

以下索引按审查前文件清单生成，逐个指向对应审查小节。它不表示每个文件都有确定bug；第三方、测试、许可证与图片的处理理由也已经单独说明。

| 文件（原路径） | 审查小节 |
|---|---|
| [.clang-format](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/.clang-format) | 6.11 |
| [.gitignore](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/.gitignore) | 6.11 |
| [Algorithm/AHRS/6D_ESKF/Inc/AHRS_6D_ESKF.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/AHRS/6D_ESKF/Inc/AHRS_6D_ESKF.h) | 3.12 |
| [Algorithm/AHRS/6D_ESKF/Src/AHRS_6D_ESKF.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/AHRS/6D_ESKF/Src/AHRS_6D_ESKF.cpp) | 3.12 |
| [Algorithm/AHRS/Inc/AHRS.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/AHRS/Inc/AHRS.h) | 3.8 |
| [Algorithm/AHRS/Inc/AccelGate.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/AHRS/Inc/AccelGate.h) | 3.9 |
| [Algorithm/AHRS/Mahony/Inc/AHRS_Mahony.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/AHRS/Mahony/Inc/AHRS_Mahony.h) | 3.10 |
| [Algorithm/AHRS/Mahony/Src/AHRS_Mahony.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/AHRS/Mahony/Src/AHRS_Mahony.cpp) | 3.10 |
| [Algorithm/AHRS/QuaternionEKF/Inc/AHRS_QuaternionEKF.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/AHRS/QuaternionEKF/Inc/AHRS_QuaternionEKF.h) | 3.11 |
| [Algorithm/AHRS/QuaternionEKF/Src/AHRS_QuaternionEKF.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/AHRS/QuaternionEKF/Src/AHRS_QuaternionEKF.cpp) | 3.11 |
| [Algorithm/AHRS/VQF/Inc/AHRS_VQF.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/AHRS/VQF/Inc/AHRS_VQF.h) | 3.13 |
| [Algorithm/AHRS/VQF/Src/AHRS_VQF.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/AHRS/VQF/Src/AHRS_VQF.cpp) | 3.13 |
| [Algorithm/Inc/CRC.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/Inc/CRC.h) | 3.1 |
| [Algorithm/Inc/Filter.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/Inc/Filter.h) | 3.4 |
| [Algorithm/Inc/KalmanFilter.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/Inc/KalmanFilter.h) | 3.6 |
| [Algorithm/Inc/PID.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/Inc/PID.h) | 3.3 |
| [Algorithm/Inc/QuaternionMath.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/Inc/QuaternionMath.h) | 3.7 |
| [Algorithm/Inc/Statistics.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/Inc/Statistics.h) | 3.5 |
| [Algorithm/Inc/Unit.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/Inc/Unit.h) | 3.2 |
| [Algorithm/Src/CRC.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/Src/CRC.cpp) | 3.1 |
| [Algorithm/Src/Filter.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/Src/Filter.cpp) | 3.4 |
| [Algorithm/Src/KalmanFilter.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/Src/KalmanFilter.cpp) | 3.6 |
| [Algorithm/Src/PID.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/Src/PID.cpp) | 3.3 |
| [Algorithm/Src/QuaternionMath.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/Src/QuaternionMath.cpp) | 3.7 |
| [Algorithm/Src/Statistics.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/Src/Statistics.cpp) | 3.5 |
| [Algorithm/VQF_LICENSE_MIT.txt](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Algorithm/VQF_LICENSE_MIT.txt) | 3.13 |
| [BSP/Inc/ADC_BSP.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/Inc/ADC_BSP.h) | 4.7 |
| [BSP/Inc/CAN_BSP.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/Inc/CAN_BSP.h) | 4.5 |
| [BSP/Inc/DWT_BSP.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/Inc/DWT_BSP.h) | 4.11 |
| [BSP/Inc/EXTI_BSP.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/Inc/EXTI_BSP.h) | 4.9 |
| [BSP/Inc/Flash_BSP.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/Inc/Flash_BSP.h) | 4.10 |
| [BSP/Inc/I2C_BSP.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/Inc/I2C_BSP.h) | 4.6 |
| [BSP/Inc/PWM_BSP.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/Inc/PWM_BSP.h) | 4.8 |
| [BSP/Inc/Platform_BSP.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/Inc/Platform_BSP.h) | 4.1 |
| [BSP/Inc/RS485_BSP.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/Inc/RS485_BSP.h) | 4.4 |
| [BSP/Inc/SPI_BSP.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/Inc/SPI_BSP.h) | 4.2 |
| [BSP/Inc/TICK_BSP.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/Inc/TICK_BSP.h) | 4.12 |
| [BSP/Inc/UART_BSP.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/Inc/UART_BSP.h) | 4.3 |
| [BSP/Inc/USB_BSP.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/Inc/USB_BSP.h) | 4.13 |
| [BSP/README.md](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/README.md) | 4.14 |
| [BSP/Src/ADC_BSP.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/Src/ADC_BSP.cpp) | 4.7 |
| [BSP/Src/CAN_BSP.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/Src/CAN_BSP.cpp) | 4.5 |
| [BSP/Src/DWT_BSP.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/Src/DWT_BSP.cpp) | 4.11 |
| [BSP/Src/EXTI_BSP.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/Src/EXTI_BSP.cpp) | 4.9 |
| [BSP/Src/Flash_BSP.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/Src/Flash_BSP.cpp) | 4.10 |
| [BSP/Src/I2C_BSP.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/Src/I2C_BSP.cpp) | 4.6 |
| [BSP/Src/PWM_BSP.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/Src/PWM_BSP.cpp) | 4.8 |
| [BSP/Src/RS485_BSP.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/Src/RS485_BSP.cpp) | 4.4 |
| [BSP/Src/SPI_BSP.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/Src/SPI_BSP.cpp) | 4.2 |
| [BSP/Src/TICK_BSP.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/Src/TICK_BSP.cpp) | 4.12 |
| [BSP/Src/UART_BSP.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/Src/UART_BSP.cpp) | 4.3 |
| [BSP/Src/USB_BSP.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/BSP/Src/USB_BSP.cpp) | 4.13 |
| [CMakeLists.txt](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/CMakeLists.txt) | 6.1 |
| [Device/Actuator/Inc/Motor.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Actuator/Inc/Motor.h) | 5.1 |
| [Device/Actuator/Motor/Inc/Motor_DJI.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Actuator/Motor/Inc/Motor_DJI.h) | 5.2 |
| [Device/Actuator/Motor/Inc/Motor_DM.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Actuator/Motor/Inc/Motor_DM.h) | 5.3 |
| [Device/Actuator/Motor/Src/Motor_DJI.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Actuator/Motor/Src/Motor_DJI.cpp) | 5.2 |
| [Device/Actuator/Motor/Src/Motor_DM.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Actuator/Motor/Src/Motor_DM.cpp) | 5.3 |
| [Device/Actuator/WS2812/Inc/WS2812.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Actuator/WS2812/Inc/WS2812.h) | 5.4 |
| [Device/Actuator/WS2812/Src/WS2812.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Actuator/WS2812/Src/WS2812.cpp) | 5.4 |
| [Device/Comm/Inc/BoardComm.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Comm/Inc/BoardComm.h) | 5.5 |
| [Device/Comm/Inc/MCP25625.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Comm/Inc/MCP25625.h) | 5.6 |
| [Device/Comm/Inc/RC.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Comm/Inc/RC.h) | 5.7 |
| [Device/Comm/Inc/VOFA.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Comm/Inc/VOFA.h) | 5.8 |
| [Device/Comm/Src/BoardComm.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Comm/Src/BoardComm.cpp) | 5.5 |
| [Device/Comm/Src/MCP25625.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Comm/Src/MCP25625.cpp) | 5.6 |
| [Device/Comm/Src/RC.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Comm/Src/RC.cpp) | 5.7 |
| [Device/Comm/Src/VOFA.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Comm/Src/VOFA.cpp) | 5.8 |
| [Device/Modules/Inc/DM_IMU.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Modules/Inc/DM_IMU.h) | 5.9 |
| [Device/Modules/Inc/EXAMEN_AHRS.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Modules/Inc/EXAMEN_AHRS.h) | 5.10 |
| [Device/Modules/Inc/Nooploop_ToF.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Modules/Inc/Nooploop_ToF.h) | 5.11 |
| [Device/Modules/Src/DM_IMU.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Modules/Src/DM_IMU.cpp) | 5.9 |
| [Device/Modules/Src/EXAMEN_AHRS.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Modules/Src/EXAMEN_AHRS.cpp) | 5.10 |
| [Device/Modules/Src/Nooploop_ToF.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Modules/Src/Nooploop_ToF.cpp) | 5.11 |
| [Device/PowerControl/Inc/XD_PowerMeter.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/PowerControl/Inc/XD_PowerMeter.h) | 5.12 |
| [Device/PowerControl/Src/XD_PowerMeter.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/PowerControl/Src/XD_PowerMeter.cpp) | 5.12 |
| [Device/Sensor/Gyro/Inc/Gyro_XV7021BB.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Sensor/Gyro/Inc/Gyro_XV7021BB.h) | 5.20 |
| [Device/Sensor/Gyro/Src/Gyro_XV7021BB.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Sensor/Gyro/Src/Gyro_XV7021BB.cpp) | 5.20 |
| [Device/Sensor/IMU/Inc/IMU_BMI088.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Sensor/IMU/Inc/IMU_BMI088.h) | 5.18 |
| [Device/Sensor/IMU/Inc/IMU_ICM45686.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Sensor/IMU/Inc/IMU_ICM45686.h) | 5.19 |
| [Device/Sensor/IMU/Src/IMU_BMI088.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Sensor/IMU/Src/IMU_BMI088.cpp) | 5.18 |
| [Device/Sensor/IMU/Src/IMU_ICM45686.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Sensor/IMU/Src/IMU_ICM45686.cpp) | 5.19 |
| [Device/Sensor/Inc/Gyro.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Sensor/Inc/Gyro.h) | 5.17 |
| [Device/Sensor/Inc/IMU.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Sensor/Inc/IMU.h) | 5.16 |
| [Device/Sensor/Inc/Sensor.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Sensor/Inc/Sensor.h) | 5.13 |
| [Device/Sensor/Inc/SensorRecovery.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Sensor/Inc/SensorRecovery.h) | 5.15 |
| [Device/Sensor/Inc/SensorService.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Sensor/Inc/SensorService.h) | 5.14 |
| [Device/Sensor/Src/SensorService.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/Sensor/Src/SensorService.cpp) | 5.14 |
| [Device/System/Inc/TaskMonitor.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/System/Inc/TaskMonitor.h) | 5.21 |
| [Device/System/Inc/img.png](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/System/Inc/img.png) | 5.21 |
| [Device/System/Src/TaskMonitor.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Device/System/Src/TaskMonitor.cpp) | 5.21 |
| [Tests/AHRS/AHRS_Test.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/AHRS/AHRS_Test.cpp) | 6.3 |
| [Tests/AHRS/CMakeLists.txt](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/AHRS/CMakeLists.txt) | 6.3 |
| [Tests/BSP/BSP_Test.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/BSP/BSP_Test.cpp) | 6.4 |
| [Tests/BSP/CMakeLists.txt](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/BSP/CMakeLists.txt) | 6.4 |
| [Tests/BSP/mocks/main.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/BSP/mocks/main.h) | 6.4 |
| [Tests/Host/arm_math.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/Host/arm_math.cpp) | 6.5 |
| [Tests/Host/arm_math.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/Host/arm_math.h) | 6.5 |
| [Tests/Probe/CMakeLists.txt](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/Probe/CMakeLists.txt) | 6.6 |
| [Tests/Probe/Filter_Probe.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/Probe/Filter_Probe.cpp) | 6.6 |
| [Tests/Sensor/Arm/CMakeLists.txt](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/Sensor/Arm/CMakeLists.txt) | 6.10 |
| [Tests/Sensor/Arm/toolchain.cmake](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/Sensor/Arm/toolchain.cmake) | 6.10 |
| [Tests/Sensor/BMI088RecoveryTest.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/Sensor/BMI088RecoveryTest.cpp) | 6.7 |
| [Tests/Sensor/CMakeLists.txt](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/Sensor/CMakeLists.txt) | 6.7 |
| [Tests/Sensor/ICM45686RecoveryTest.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/Sensor/ICM45686RecoveryTest.cpp) | 6.7 |
| [Tests/Sensor/ManualSensorLinkTest.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/Sensor/ManualSensorLinkTest.cpp) | 6.7 |
| [Tests/Sensor/SensorRecoveryWaitTest.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/Sensor/SensorRecoveryWaitTest.cpp) | 6.7 |
| [Tests/Sensor/SensorServiceIntegrationTest.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/Sensor/SensorServiceIntegrationTest.cpp) | 6.7 |
| [Tests/Sensor/SensorServiceTest.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/Sensor/SensorServiceTest.cpp) | 6.7 |
| [Tests/Sensor/XV7021BBRecoveryTest.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/Sensor/XV7021BBRecoveryTest.cpp) | 6.7 |
| [Tests/Sensor/mocks/DWT_BSP.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/Sensor/mocks/DWT_BSP.h) | 6.9 |
| [Tests/Sensor/mocks/EXTI_BSP.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/Sensor/mocks/EXTI_BSP.h) | 6.9 |
| [Tests/Sensor/mocks/FreeRTOS.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/Sensor/mocks/FreeRTOS.h) | 6.9 |
| [Tests/Sensor/mocks/SPI_BSP.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/Sensor/mocks/SPI_BSP.h) | 6.9 |
| [Tests/Sensor/mocks/SensorTest.cpp](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/Sensor/mocks/SensorTest.cpp) | 6.9 |
| [Tests/Sensor/mocks/SensorTest.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/Sensor/mocks/SensorTest.h) | 6.9 |
| [Tests/Sensor/mocks/cmsis_os2.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/Sensor/mocks/cmsis_os2.h) | 6.9 |
| [Tests/Sensor/mocks/main.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/Sensor/mocks/main.h) | 6.9 |
| [Tests/Sensor/mocks/task.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/Sensor/mocks/task.h) | 6.9 |
| [Tests/Sensor/models/Bmi088Model.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/Sensor/models/Bmi088Model.h) | 6.8 |
| [Tests/Sensor/models/Icm45686Model.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/Sensor/models/Icm45686Model.h) | 6.8 |
| [Tests/Sensor/models/Xv7021BbModel.h](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/Tests/Sensor/models/Xv7021BbModel.h) | 6.8 |
| [third_party/cmsis_dsp_matrix/arm_mat_add_f32.c](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/third_party/cmsis_dsp_matrix/arm_mat_add_f32.c) | 6.2 |
| [third_party/cmsis_dsp_matrix/arm_mat_init_f32.c](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/third_party/cmsis_dsp_matrix/arm_mat_init_f32.c) | 6.2 |
| [third_party/cmsis_dsp_matrix/arm_mat_inverse_f32.c](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/third_party/cmsis_dsp_matrix/arm_mat_inverse_f32.c) | 6.2 |
| [third_party/cmsis_dsp_matrix/arm_mat_mult_f32.c](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/third_party/cmsis_dsp_matrix/arm_mat_mult_f32.c) | 6.2 |
| [third_party/cmsis_dsp_matrix/arm_mat_sub_f32.c](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/third_party/cmsis_dsp_matrix/arm_mat_sub_f32.c) | 6.2 |
| [third_party/cmsis_dsp_matrix/arm_mat_trans_f32.c](D:/RoboMaster/Heavy_Robot/THM_Heavy_Robot_2027/Unimux/third_party/cmsis_dsp_matrix/arm_mat_trans_f32.c) | 6.2 |
