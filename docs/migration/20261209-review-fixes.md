# 20261209：外部审查后的语义修正（不递增 API 版本）

本轮修正不递增 `UNIMUX_API_VERSION`,仍为 `20261209`:库当前没有外部调用方,
签名变化只影响库内与测试。语义约定变化逐条记在这里,外部工程接入前请先读一遍。

## `MotorFeedback::version` 与重复帧

| 变更 | 说明 |
|---|---|
| `device::MotorFeedback` 新增 `std::uint32_t version` | 反馈帧序号,每解出一帧新反馈加一 |
| `module::Actuator::update()` 新增重复帧判定 | 版本与上一拍相同返回 `NotReady`,命令保持上一拍的值 |

- 大疆的反馈结构就是 `MotorFeedback`,`DJIMotor::feed()` 自己填版本号。
- 达妙、灵足、宇树的反馈是型号专属结构,装配层转成 `MotorFeedback` 时要填
  `version = feedback_version()`。不填(保持 0)时 `Actuator` 不做重复帧检查,
  行为与本轮之前一致。
- 重复帧返回 `NotReady` 且不清空命令:重复帧不是故障,清零会让力矩在两帧之间掉一拍。
- 版本号在这一拍真正进入控制律时才记下,超时或 `dt` 非法的这一拍不消耗这一帧。
- 只判相等不判大小,32 位回绕不影响判重。

## `MotionCollector` 的 `is_valid` 与时间戳

| 变更 | 旧语义 | 新语义 |
|---|---|---|
| `sample().is_valid` | `fresh` 里含 Gyro | 至少有一个通道读到过值(结构可用) |
| `sample().timestamp` | 三通道里最新的采样时刻 | 陀螺的采样时刻;陀螺从未读到过时退化为最新通道 |

- 新鲜度一律由 `fresh` 表达。旧语义把「这一拍没有新陀螺」写成 `is_valid == false`,
  `module::Attitude::update()` 会把它当成来源出错返回 `InvalidArgument`,`NotReady` 分支
  对采集器样本永远不可达;现在这一拍返回 `NotReady`,状态保持不变。
- 时间戳代表陀螺的年龄。旧语义取三通道最新值,磁力计比陀螺新时姿态状态会显得比它
  实际积分的数据更新,`Attitude::expire()` 的过期判断随之偏晚。
- 只有磁力计的装配现在 `is_valid == true`;能否积分姿态看 `fresh` 里有没有 Gyro。

## `TaskMonitor::health()` 改按值返回快照

| 旧写法 | 新写法 |
|---|---|
| `const TaskHealth *health = monitor.health(i)` | `const auto health = monitor.health(i)` |
| `health == nullptr` 判越界 | `!health.is_ok()`,越界是 `OutOfRange` |
| `health->runs` | `health.value().runs` |

- 旧接口把读者直接指进写者正在改的槽位,读者可能读到半更新的一帧(`runs` 已经算到新的一次,
  `last_start` 还停在上一拍),`WatchdogSupervisor::missed_at()` 据此可能误判超期。
- 现在写者在自己独占的副本上改完整帧再整份发布,读者按值拿到一份一致快照;下标越界返回
  `OutOfRange`,写者正在发布且三次重试都没拿到稳定帧时返回 `Busy`。
- `missed_at()` 把 `Busy` 当作「不算超期」:写者正在发布说明该任务此刻正在报到。
- 同一个下标仍然只允许被统计的那个任务调 `begin` / `end`(单写者);读侧可以在任意任务里调。
- 不用 `core::LatestValue`:它的 `read()` 是无限自旋,监督任务优先级高于业务任务时读者自旋
  会饿死写者,双方死锁。

## `system::now()` 不再在 49.7 天后回绕

- FreeRTOS 后端原来直接用 32 位 tick 换算时间基,1 kHz 下 49.7 天回绕到 0,
  之后所有超时与新鲜度判断失效。本版本(V10.3.1)没有 `xTaskGetTickCount64()`,
  后端现在自己把计数扩展成 64 位。
- 扩展要求调用间隔小于一个回绕周期:至少每 49.7 天要有一次 `system::now()`。
  `Runtime` 的监督任务每拍都调,实际不会漏;完全不用 `system::now()` 的工程不受影响。
- 读计数、比较、写回三步在 `portSET_INTERRUPT_MASK_FROM_ISR()` 里完成,
  任务与中断上下文都能调用(原先的 `taskENTER_CRITICAL()` 在中断里不安全)。
- 接口签名不变;`docs/core/time.md` 里「`TimePoint` 是 64 位,回绕周期远超设备寿命」
  的说法已改成实际情况:类型不回绕,回绕风险在来源。

## `Runtime` 启动后只读

| 旧写法 | 新写法 |
|---|---|
| `runtime.samples().add(...)` | `runtime.samples_mut().value()->add(...)` |
| `runtime.health().add(...)` | `runtime.health_mut().value()->add(...)` |
| `void set_safe_state_handler(h)` | `core::Status set_safe_state_handler(h)`,已启动返回 `Busy` |

- `samples()` / `health()` / `watchdog()` 现在只有 const 重载,任何时刻都可用;
  登记入口改名为 `samples_mut()` / `health_mut()`,返回 `core::Result<T *>`,
  `start()` 之后返回 `Busy`。
- 启动后监督任务每拍都在遍历采样表与故障表,再登记是数据竞争;
  `health().set_on_fault()` 还会覆盖 `Runtime` 内部绑定的那条故障上报链路,
  让故障再也到不了安全任务。
- 看门狗表不再提供登记入口:多一条没人报到的条目会让 `update()` 永不喂狗,必然硬件复位。
- `set_safe_state_handler()` 改成返回 `core::Status`,`start()` 之后返回 `Busy`:
  安全任务随时可能在读这个回调。
- 锁存故障在启动后无法通过 `Runtime` 清除(`health()` 只读,`clear_latched()` 不可达),
  锁存语义因此是「置位后保持到复位或重新启动」。独立的 `HealthService` 实例不受影响。
