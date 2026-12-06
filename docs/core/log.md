# log

编译期等级门控的日志出口。

## 等级

`core::LogLevel` 的底层值就是编译期开关 `UNIMUX_LOG_LEVEL` 的取值:`None` = 0、`Error` = 1、`Warn` = 2、`Info` = 3(默认)、`Debug` = 4、`Trace` = 5。

`UNIMUX_LOG_LEVEL` 由 CMake 选项传入并 PUBLIC 传播:头文件用 `if constexpr` 做门控,库与消费方必须用同一个等级。等级为 0 时 `UNIMUX_LOG` 整条被去掉,`log_write` 也不提供定义,链接产物里不会出现这个符号。

## 用法

绑定出口:`core::set_log_sink(sink)`,传空回调即解绑;固件用它接 UART、USB CDC、VOFA 或 RTT。

写一条:`UNIMUX_LOG(core::LogLevel::Warn, "can", "bus off")`。

- `level` 必须是编译期常量:门控靠 `if constexpr` 在编译期裁掉整条语句。
- `module` 是固定字符串,用来区分来源。
- 不引入 printf / fmt:格式化通常要堆分配或大栈缓冲,这里只传 `std::string_view` 字面量。
- 没有绑定 sink 时 `log_write` 什么都不做。

## 验证

- 主机测试覆盖 sink 绑定、等级门控与解绑。
- 用 `-DUNIMUX_LOG_LEVEL=0` 重新配置后,链接产物里不出现 `log_write`。
