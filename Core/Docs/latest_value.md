# latest_value.hpp

单写者（中断）/ 单读者（任务）的「最新值」发布器。seqlock 实现。

## 为什么放在 Core

异步采集的驱动要把「最近一帧原始字节 + 时间戳」交给任务：写者是 DMA 完成中断，读者是控制任务。

- 不能用 `pal::stm32::InterruptMask`：`Device` 层不能反向依赖 `Pal/Platform`。
- 不能用 `system::Snapshot`：`Device` 层不能反向依赖 `System`。

所以同步机制必须落在 Core。它也不含策略：不关心谁写、谁读、什么时候读。

## 为什么用 seqlock

写者是中断，不能等待；读者是任务，可以重试但不想关中断。

其他方案的问题：

| 方案 | 问题 |
|---|---|
| 双缓冲 + 标志 | 需要判「哪个是新的」，读者侧多一次判断；读者和写者仍要约定顺序 |
| 关中断拷贝 | 读者要拿平台原语，违反分层；中断延迟也被读者拖长 |
| 互斥量 | 中断里不能等，且引入 RTOS 依赖 |

seqlock 只有三次 32 位原子读：写者在写前后各推进一次序号，读者读前后比对序号，不一致就重读。读者全程不关中断。

## 用法

```cpp
core::LatestValue<Pending> latest_;

// 写者(中断)
latest_.publish(pending);

// 读者(任务)
const Pending frame = latest_.read();
const std::uint32_t version = latest_.version();   // 判断是不是新的一帧
```

## 语义边界

- **只保证读到的是「某一帧的完整副本」**，不保证是「最新的那帧」。
- **只允许一个写者**。多个中断同时 publish 会让序号交错，读者可能永远读不到稳定帧。
- **读者必须能重试**。写入期间被抢占时序号会变，`read()` 循环重读到一致为止。写者若是中断，它总会跑完，不存在永久重试。
- `version()` 每次 publish 加 1。用它避免把同一帧重复喂给滤波器——重复喂会让积分随调用次数虚增。

## 类型约束

`T` 必须满足 `std::is_trivially_copyable_v`。拷贝不能有构造/析构副作用，否则「拷贝到一半被抢占再重试」这个协议不成立。

## 验证

`Tests/Core/core_tests.cpp` 的 `latest value` 段：

- 默认值、publish 后读回、version 单调；
- 后发布覆盖先发布；
- **真并发**：写者连续 publish 20 万次（每次写入 `seq` 与 `~seq`），读者校验每一份副本里两者互补——撕裂就会对不上。
