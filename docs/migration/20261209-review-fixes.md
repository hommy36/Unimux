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
