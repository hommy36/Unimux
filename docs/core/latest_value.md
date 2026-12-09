# latest_value.hpp

`LatestValue<T>` 保存最新一帧数据，适合中断发布、任务读取的异步采集场景。

## 并发方式

`T` 必须可平凡复制。载荷按字节放在 lock-free 的原子对象中，序号标记写入开始和结束。读者在载荷复制前后读取序号，序号变化时丢弃本次结果并重试。序号和载荷原子操作使用顺序一致的内存序，避免普通对象在并发读写时产生 C++ 数据竞争。

目标平台需要支持 lock-free 的 8 位和 32 位原子操作，不满足时会在编译期报错。发布端只允许一个写者。多中断都可能发布同一对象时，调用方必须先串行化写者。

## 用法

```cpp
core::LatestValue<Pending> latest_;

// 写者通常是中断
latest_.publish(pending);

// 读载荷和版本必须使用同一次读取
const auto reading = latest_.read_with_version();
if (reading.version != last_version)
{
    last_version = reading.version;
    consume(reading.value);
}
```

`read()` 只返回载荷，保留给不需要版本号的调用方。`read_with_version()` 同时返回载荷与 64 位版本。`try_read_with_version()` 可限制重试次数，获取不到稳定副本时返回 `false`。`read_with_version()` 会持续重试，适用于中断写者能在任务继续运行前完成的场景。

初始化后、首次 `publish()` 前，读取结果是默认载荷，版本为 0。每次发布版本加 1。

## 语义边界

- 读取拿到一份完整发布值，不保证它仍是函数返回时的最新值。
- 发布者写入期间，读者可能重试或在有限重试接口上收到失败。
- 不要从高优先级任务无限重试读取一个可能被低优先级任务写入的对象。可用 `try_read_with_version()` 并在失败时稍后再读。

## 验证

`Tests/Core/core_tests.cpp` 覆盖默认值、发布覆盖、版本递增和并发读写时载荷一致性。
