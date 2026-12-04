# CAN 路由

`CanRouter` 将来自 `pal::CanPort` 的经典 CAN 数据帧分发给注册的处理器。板级装配在启动前注册路由，轮询任务持有路由器并调用 `poll()`。

- `add(pal::CanId, handler)` 按完整 ID 和帧格式匹配。
- `add_masked(pal::CanId, mask, handler)` 只比较掩码中的有效位。扩展 ID 中带状态位的设备可以使用掩码。路由有重叠时，先注册的匹配项优先。
- `poll(can, budget)` 最多消费 `budget` 帧，避免其他任务一直等到总线读空。
- 处理器在轮询任务内同步运行。没有匹配的帧计入 `dropped()`。

`handler` 是 `core::Callback<void(const pal::CanFrame &)>`，上下文随回调一起传入。

```cpp
router.add(pal::CanId{0x201U, false}, {&on_standard_feedback, &context});
router.add_masked(pal::CanId{extended_pattern, true}, extended_mask,
                  {&on_extended_feedback, &context});
router.poll(can, 8U);
```

## FD 路由

FD 帧走独立的表和处理器，和经典路由互不影响：

- `add_fd(pal::CanId, fd_handler)` / `add_masked_fd(...)`，表容量 8。
- `poll_fd(can, budget)` 消费 FD 帧，语义与 `poll` 相同。
- `fd_handler` 是 `core::Callback<void(const pal::CanFdFrame &)>`。
- 没有匹配的 FD 帧计入 `fd_dropped()`，经典帧的丢弃仍计入 `dropped()`。

```cpp
router.add_fd(pal::CanId{0x301U, false}, {&on_fd_feedback, &context});
router.poll_fd(can, 4U);
```

如果后端没有 FD 能力，`poll_fd` 会因为 `receive(CanFdFrame&)` 恒返回 `false` 而立即返回 0，不会阻塞。
