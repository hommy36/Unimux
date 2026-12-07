# CAN 路由

`CANRouter` 将来自 `pal::CANPort` 的经典 CAN 数据帧分发给注册的处理器。板级装配在启动前注册路由，轮询任务持有路由器并调用 `poll()`。

- `add(pal::CANId, handler)` 按完整 ID 和帧格式匹配。
- `add_masked(pal::CANId, mask, handler)` 只比较掩码中的有效位。扩展 ID 中带状态位的设备可以使用掩码。路由有重叠时，先注册的匹配项优先。
- `add` / `add_masked` 返回 `core::Status`：空回调或非法 ID、掩码返回 `InvalidArgument`，ID 已注册返回 `Busy`，表满返回 `Overflow`。
- `poll(can, budget)` 最多消费 `budget` 帧，避免其他任务一直等到总线读空。返回 `core::Result<std::size_t>`，成功时带本次消费的帧数；队列空（`NotReady`）视为正常收工，其他状态码原样上抛。
- 处理器在轮询任务内同步运行。没有匹配的帧计入 `dropped()`。

`handler` 是 `core::Callback<void(const pal::CANFrame &) noexcept>`，上下文随回调一起传入。

```cpp
// 注册：非法 ID 或空回调返回 InvalidArgument，ID 已注册返回 Busy，表满返回 Overflow
if (!router.add(pal::CANId{0x201U, false}, {&on_standard_feedback, &context}).is_ok())
{
    // 标准帧路由注册失败
}
if (!router.add_masked(pal::CANId{extended_pattern, true}, extended_mask,
                       {&on_extended_feedback, &context}).is_ok())
{
    // 扩展帧路由注册失败
}

// poll 成功时带本次消费的帧数
const auto result = router.poll(can, 8U);
if (!result.is_ok())
{
    // 后端异常，状态码原样上抛
}
const std::size_t handled = result.value();
```

## FD 路由

FD 帧走独立的表和处理器，和经典路由互不影响：

- `add_fd(pal::CANId, fd_handler)` / `add_masked_fd(...)`，表容量 8，失败原因与经典路由一致。
- `poll_fd(can, budget)` 消费 FD 帧，返回 `core::Result<std::size_t>`，语义与 `poll` 相同。
- `fd_handler` 是 `core::Callback<void(const pal::CANFDFrame &) noexcept>`。
- 没有匹配的 FD 帧计入 `fd_dropped()`，经典帧的丢弃仍计入 `dropped()`。

```cpp
if (!router.add_fd(pal::CANId{0x301U, false}, {&on_fd_feedback, &context}).is_ok())
{
    // FD 路由注册失败
}
const auto fd_result = router.poll_fd(can, 4U);
```

如果后端没有 FD 能力，`poll_fd` 会因为 `receive_fd()` 恒返回 `Unsupported` 而立即返回 `Unsupported` 状态，不会阻塞。
