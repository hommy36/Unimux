var core =
[
    [ "assert.hpp", "md_docs_2core_2assert.html", [
      [ "文件", "core.html#autotoc_md403", null ],
      [ "依赖规则", "core.html#autotoc_md404", null ],
      [ "谁在用它", "core.html#autotoc_md405", null ],
      [ "验证", "core.html#autotoc_md406", null ],
      [ "已知限制", "core.html#autotoc_md407", null ],
      [ "文档索引", "core.html#autotoc_md408", null ],
      [ "assert_fail", "md_docs_2core_2assert.html#autotoc_md350", null ],
      [ "UNIMUX_ASSERT", "md_docs_2core_2assert.html#autotoc_md351", null ],
      [ "覆盖默认实现", "md_docs_2core_2assert.html#autotoc_md352", null ],
      [ "数据异常不是契约破坏", "md_docs_2core_2assert.html#autotoc_md353", null ],
      [ "什么时候用", "md_docs_2core_2assert.html#autotoc_md354", null ],
      [ "热路径", "md_docs_2core_2assert.html#autotoc_md355", null ],
      [ "中断上下文", "md_docs_2core_2assert.html#autotoc_md356", null ]
    ] ],
    [ "bytes.hpp", "md_docs_2core_2bytes.html", [
      [ "边界", "md_docs_2core_2bytes.html#autotoc_md358", null ]
    ] ],
    [ "callback.hpp", "md_docs_2core_2callback.html", [
      [ "两种入口", "md_docs_2core_2callback.html#autotoc_md360", [
        [ "选哪个入口", "md_docs_2core_2callback.html#autotoc_md361", null ]
      ] ],
      [ "为什么需要上下文", "md_docs_2core_2callback.html#autotoc_md362", null ],
      [ "成员", "md_docs_2core_2callback.html#autotoc_md363", null ],
      [ "构造函数", "md_docs_2core_2callback.html#autotoc_md364", null ],
      [ "可调用对象的约束", "md_docs_2core_2callback.html#autotoc_md365", null ],
      [ "reset 与 is_valid", "md_docs_2core_2callback.html#autotoc_md366", null ],
      [ "operator()", "md_docs_2core_2callback.html#autotoc_md367", null ],
      [ "noexcept 偏特化", "md_docs_2core_2callback.html#autotoc_md368", [
        [ "目标必须自身声明 noexcept", "md_docs_2core_2callback.html#autotoc_md369", null ],
        [ "为什么要有这个特化", "md_docs_2core_2callback.html#autotoc_md370", null ]
      ] ],
      [ "绑定成员函数", "md_docs_2core_2callback.html#autotoc_md371", null ],
      [ "三种上下文", "md_docs_2core_2callback.html#autotoc_md372", null ],
      [ "寿命", "md_docs_2core_2callback.html#autotoc_md373", null ],
      [ "中断安全", "md_docs_2core_2callback.html#autotoc_md374", null ],
      [ "示例", "md_docs_2core_2callback.html#autotoc_md375", null ],
      [ "尺寸与复制", "md_docs_2core_2callback.html#autotoc_md376", null ],
      [ "已知限制", "md_docs_2core_2callback.html#autotoc_md377", null ]
    ] ],
    [ "event_hook.hpp", "md_docs_2core_2event__hook.html", [
      [ "1. 职责与边界", "md_docs_2core_2event__hook.html#autotoc_md379", null ],
      [ "2. EventHook", "md_docs_2core_2event__hook.html#autotoc_md380", [
        [ "2.1 接口", "md_docs_2core_2event__hook.html#autotoc_md381", null ],
        [ "2.2 fire(bool in_isr)", "md_docs_2core_2event__hook.html#autotoc_md382", null ],
        [ "2.3 目标必须自身声明 noexcept", "md_docs_2core_2event__hook.html#autotoc_md383", null ],
        [ "2.4 绑定时机", "md_docs_2core_2event__hook.html#autotoc_md384", null ]
      ] ],
      [ "3. EventFlag", "md_docs_2core_2event__hook.html#autotoc_md385", null ],
      [ "4. 接线点", "md_docs_2core_2event__hook.html#autotoc_md386", null ],
      [ "5. 三种接线范式", "md_docs_2core_2event__hook.html#autotoc_md387", [
        [ "范式 A：回调直连", "md_docs_2core_2event__hook.html#autotoc_md388", null ],
        [ "范式 B：队列 + 唤醒", "md_docs_2core_2event__hook.html#autotoc_md389", null ],
        [ "范式 C：裸机标志位", "md_docs_2core_2event__hook.html#autotoc_md390", null ]
      ] ],
      [ "6. 验证清单", "md_docs_2core_2event__hook.html#autotoc_md391", null ]
    ] ],
    [ "latest_value.hpp", "md_docs_2core_2latest__value.html", [
      [ "为什么放在 Core", "md_docs_2core_2latest__value.html#autotoc_md393", null ],
      [ "为什么用 seqlock", "md_docs_2core_2latest__value.html#autotoc_md394", null ],
      [ "用法", "md_docs_2core_2latest__value.html#autotoc_md395", null ],
      [ "语义边界", "md_docs_2core_2latest__value.html#autotoc_md396", null ],
      [ "类型约束", "md_docs_2core_2latest__value.html#autotoc_md397", null ],
      [ "验证", "md_docs_2core_2latest__value.html#autotoc_md398", null ]
    ] ],
    [ "log", "md_docs_2core_2log.html", [
      [ "等级", "md_docs_2core_2log.html#autotoc_md400", null ],
      [ "用法", "md_docs_2core_2log.html#autotoc_md401", null ],
      [ "验证", "md_docs_2core_2log.html#autotoc_md402", null ]
    ] ],
    [ "result.hpp", "md_docs_2core_2result.html", [
      [ "为什么这样设计", "md_docs_2core_2result.html#autotoc_md410", null ],
      [ "接口", "md_docs_2core_2result.html#autotoc_md411", null ],
      [ "约束与坑", "md_docs_2core_2result.html#autotoc_md412", null ],
      [ "验证方法", "md_docs_2core_2result.html#autotoc_md413", null ]
    ] ],
    [ "ring_buffer.hpp", "md_docs_2core_2ring__buffer.html", [
      [ "1. 为什么覆盖最旧", "md_docs_2core_2ring__buffer.html#autotoc_md415", null ],
      [ "2. 接口", "md_docs_2core_2ring__buffer.html#autotoc_md416", null ],
      [ "3. 并发契约", "md_docs_2core_2ring__buffer.html#autotoc_md417", [
        [ "<span class=\"tt\">pop</span> 期间必须屏蔽生产者中断", "md_docs_2core_2ring__buffer.html#autotoc_md418", null ],
        [ "<span class=\"tt\">peek</span>、<span class=\"tt\">consume_to</span> 与 <span class=\"tt\">pop</span> 的关系", "md_docs_2core_2ring__buffer.html#autotoc_md419", null ],
        [ "消费绝对序号", "md_docs_2core_2ring__buffer.html#autotoc_md420", null ]
      ] ],
      [ "4. 内存序", "md_docs_2core_2ring__buffer.html#autotoc_md421", null ],
      [ "5. 索引回绕", "md_docs_2core_2ring__buffer.html#autotoc_md422", null ],
      [ "6. 典型用法", "md_docs_2core_2ring__buffer.html#autotoc_md423", null ],
      [ "7. 验证清单", "md_docs_2core_2ring__buffer.html#autotoc_md424", null ]
    ] ],
    [ "status.hpp", "md_docs_2core_2status.html", [
      [ "StatusCode", "md_docs_2core_2status.html#autotoc_md426", null ],
      [ "Source", "md_docs_2core_2status.html#autotoc_md427", null ],
      [ "Status", "md_docs_2core_2status.html#autotoc_md428", null ],
      [ "Ok", "md_docs_2core_2status.html#autotoc_md429", null ],
      [ "示例", "md_docs_2core_2status.html#autotoc_md430", null ],
      [ "边界", "md_docs_2core_2status.html#autotoc_md431", null ]
    ] ],
    [ "time.hpp", "md_docs_2core_2time.html", [
      [ "SteadyClock", "md_docs_2core_2time.html#autotoc_md433", null ],
      [ "Duration 与 TimePoint", "md_docs_2core_2time.html#autotoc_md434", null ],
      [ "is_stale", "md_docs_2core_2time.html#autotoc_md435", null ],
      [ "TimePoint{} 的含义", "md_docs_2core_2time.html#autotoc_md436", null ],
      [ "时间从哪来", "md_docs_2core_2time.html#autotoc_md437", null ],
      [ "常见错误", "md_docs_2core_2time.html#autotoc_md438", null ]
    ] ],
    [ "units.hpp", "md_docs_2core_2units.html", [
      [ "设计取舍", "md_docs_2core_2units.html#autotoc_md440", null ],
      [ "类型", "md_docs_2core_2units.html#autotoc_md441", null ],
      [ "换算", "md_docs_2core_2units.html#autotoc_md442", null ],
      [ "PI", "md_docs_2core_2units.html#autotoc_md443", null ],
      [ "示例", "md_docs_2core_2units.html#autotoc_md444", null ],
      [ "什么时候不加类型", "md_docs_2core_2units.html#autotoc_md445", null ],
      [ "已知限制", "md_docs_2core_2units.html#autotoc_md446", null ]
    ] ]
];