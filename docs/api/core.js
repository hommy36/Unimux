var core =
[
    [ "assert.hpp", "md_docs_2core_2assert.html", [
      [ "文件", "core.html#autotoc_md298", null ],
      [ "依赖规则", "core.html#autotoc_md299", null ],
      [ "谁在用它", "core.html#autotoc_md300", null ],
      [ "验证", "core.html#autotoc_md301", null ],
      [ "已知限制", "core.html#autotoc_md302", null ],
      [ "文档索引", "core.html#autotoc_md303", null ],
      [ "assert_fail", "md_docs_2core_2assert.html#autotoc_md245", null ],
      [ "UNIMUX_ASSERT", "md_docs_2core_2assert.html#autotoc_md246", null ],
      [ "覆盖默认实现", "md_docs_2core_2assert.html#autotoc_md247", null ],
      [ "数据异常不是契约破坏", "md_docs_2core_2assert.html#autotoc_md248", null ],
      [ "什么时候用", "md_docs_2core_2assert.html#autotoc_md249", null ],
      [ "热路径", "md_docs_2core_2assert.html#autotoc_md250", null ],
      [ "中断上下文", "md_docs_2core_2assert.html#autotoc_md251", null ]
    ] ],
    [ "bytes.hpp", "md_docs_2core_2bytes.html", [
      [ "边界", "md_docs_2core_2bytes.html#autotoc_md253", null ]
    ] ],
    [ "callback.hpp", "md_docs_2core_2callback.html", [
      [ "两种入口", "md_docs_2core_2callback.html#autotoc_md255", [
        [ "选哪个入口", "md_docs_2core_2callback.html#autotoc_md256", null ]
      ] ],
      [ "为什么需要上下文", "md_docs_2core_2callback.html#autotoc_md257", null ],
      [ "成员", "md_docs_2core_2callback.html#autotoc_md258", null ],
      [ "构造函数", "md_docs_2core_2callback.html#autotoc_md259", null ],
      [ "可调用对象的约束", "md_docs_2core_2callback.html#autotoc_md260", null ],
      [ "reset 与 is_valid", "md_docs_2core_2callback.html#autotoc_md261", null ],
      [ "operator()", "md_docs_2core_2callback.html#autotoc_md262", null ],
      [ "noexcept 偏特化", "md_docs_2core_2callback.html#autotoc_md263", [
        [ "目标必须自身声明 noexcept", "md_docs_2core_2callback.html#autotoc_md264", null ],
        [ "为什么要有这个特化", "md_docs_2core_2callback.html#autotoc_md265", null ]
      ] ],
      [ "绑定成员函数", "md_docs_2core_2callback.html#autotoc_md266", null ],
      [ "三种上下文", "md_docs_2core_2callback.html#autotoc_md267", null ],
      [ "寿命", "md_docs_2core_2callback.html#autotoc_md268", null ],
      [ "中断安全", "md_docs_2core_2callback.html#autotoc_md269", null ],
      [ "示例", "md_docs_2core_2callback.html#autotoc_md270", null ],
      [ "尺寸与复制", "md_docs_2core_2callback.html#autotoc_md271", null ],
      [ "已知限制", "md_docs_2core_2callback.html#autotoc_md272", null ]
    ] ],
    [ "event_hook.hpp", "md_docs_2core_2event__hook.html", [
      [ "1. 职责与边界", "md_docs_2core_2event__hook.html#autotoc_md274", null ],
      [ "2. EventHook", "md_docs_2core_2event__hook.html#autotoc_md275", [
        [ "2.1 接口", "md_docs_2core_2event__hook.html#autotoc_md276", null ],
        [ "2.2 fire(bool in_isr)", "md_docs_2core_2event__hook.html#autotoc_md277", null ],
        [ "2.3 目标必须自身声明 noexcept", "md_docs_2core_2event__hook.html#autotoc_md278", null ],
        [ "2.4 绑定时机", "md_docs_2core_2event__hook.html#autotoc_md279", null ]
      ] ],
      [ "3. EventFlag", "md_docs_2core_2event__hook.html#autotoc_md280", null ],
      [ "4. 接线点", "md_docs_2core_2event__hook.html#autotoc_md281", null ],
      [ "5. 三种接线范式", "md_docs_2core_2event__hook.html#autotoc_md282", [
        [ "范式 A：回调直连", "md_docs_2core_2event__hook.html#autotoc_md283", null ],
        [ "范式 B：队列 + 唤醒", "md_docs_2core_2event__hook.html#autotoc_md284", null ],
        [ "范式 C：裸机标志位", "md_docs_2core_2event__hook.html#autotoc_md285", null ]
      ] ],
      [ "6. 验证清单", "md_docs_2core_2event__hook.html#autotoc_md286", null ]
    ] ],
    [ "latest_value.hpp", "md_docs_2core_2latest__value.html", [
      [ "为什么放在 Core", "md_docs_2core_2latest__value.html#autotoc_md288", null ],
      [ "为什么用 seqlock", "md_docs_2core_2latest__value.html#autotoc_md289", null ],
      [ "用法", "md_docs_2core_2latest__value.html#autotoc_md290", null ],
      [ "语义边界", "md_docs_2core_2latest__value.html#autotoc_md291", null ],
      [ "类型约束", "md_docs_2core_2latest__value.html#autotoc_md292", null ],
      [ "验证", "md_docs_2core_2latest__value.html#autotoc_md293", null ]
    ] ],
    [ "log", "md_docs_2core_2log.html", [
      [ "等级", "md_docs_2core_2log.html#autotoc_md295", null ],
      [ "用法", "md_docs_2core_2log.html#autotoc_md296", null ],
      [ "验证", "md_docs_2core_2log.html#autotoc_md297", null ]
    ] ],
    [ "result.hpp", "md_docs_2core_2result.html", [
      [ "为什么这样设计", "md_docs_2core_2result.html#autotoc_md305", null ],
      [ "接口", "md_docs_2core_2result.html#autotoc_md306", null ],
      [ "约束与坑", "md_docs_2core_2result.html#autotoc_md307", null ],
      [ "验证方法", "md_docs_2core_2result.html#autotoc_md308", null ]
    ] ],
    [ "ring_buffer.hpp", "md_docs_2core_2ring__buffer.html", [
      [ "1. 为什么覆盖最旧", "md_docs_2core_2ring__buffer.html#autotoc_md310", null ],
      [ "2. 接口", "md_docs_2core_2ring__buffer.html#autotoc_md311", null ],
      [ "3. 并发契约", "md_docs_2core_2ring__buffer.html#autotoc_md312", [
        [ "<span class=\"tt\">pop</span> 期间必须屏蔽生产者中断", "md_docs_2core_2ring__buffer.html#autotoc_md313", null ],
        [ "<span class=\"tt\">peek</span>、<span class=\"tt\">consume_to</span> 与 <span class=\"tt\">pop</span> 的关系", "md_docs_2core_2ring__buffer.html#autotoc_md314", null ],
        [ "消费绝对序号", "md_docs_2core_2ring__buffer.html#autotoc_md315", null ]
      ] ],
      [ "4. 内存序", "md_docs_2core_2ring__buffer.html#autotoc_md316", null ],
      [ "5. 索引回绕", "md_docs_2core_2ring__buffer.html#autotoc_md317", null ],
      [ "6. 典型用法", "md_docs_2core_2ring__buffer.html#autotoc_md318", null ],
      [ "7. 验证清单", "md_docs_2core_2ring__buffer.html#autotoc_md319", null ]
    ] ],
    [ "status.hpp", "md_docs_2core_2status.html", [
      [ "StatusCode", "md_docs_2core_2status.html#autotoc_md321", null ],
      [ "Source", "md_docs_2core_2status.html#autotoc_md322", null ],
      [ "Status", "md_docs_2core_2status.html#autotoc_md323", null ],
      [ "Ok", "md_docs_2core_2status.html#autotoc_md324", null ],
      [ "示例", "md_docs_2core_2status.html#autotoc_md325", null ],
      [ "边界", "md_docs_2core_2status.html#autotoc_md326", null ]
    ] ],
    [ "time.hpp", "md_docs_2core_2time.html", [
      [ "SteadyClock", "md_docs_2core_2time.html#autotoc_md328", null ],
      [ "Duration 与 TimePoint", "md_docs_2core_2time.html#autotoc_md329", null ],
      [ "短别名", "md_docs_2core_2time.html#autotoc_md330", null ],
      [ "is_stale", "md_docs_2core_2time.html#autotoc_md331", null ],
      [ "TimePoint{} 的含义", "md_docs_2core_2time.html#autotoc_md332", null ],
      [ "时间从哪来", "md_docs_2core_2time.html#autotoc_md333", null ],
      [ "常见错误", "md_docs_2core_2time.html#autotoc_md334", null ]
    ] ],
    [ "units.hpp", "md_docs_2core_2units.html", [
      [ "设计取舍", "md_docs_2core_2units.html#autotoc_md336", null ],
      [ "类型", "md_docs_2core_2units.html#autotoc_md337", null ],
      [ "换算", "md_docs_2core_2units.html#autotoc_md338", null ],
      [ "PI", "md_docs_2core_2units.html#autotoc_md339", null ],
      [ "示例", "md_docs_2core_2units.html#autotoc_md340", null ],
      [ "什么时候不加类型", "md_docs_2core_2units.html#autotoc_md341", null ],
      [ "已知限制", "md_docs_2core_2units.html#autotoc_md342", null ]
    ] ]
];