var core =
[
    [ "assert.hpp", "md_docs_2core_2assert.html", [
      [ "文件", "core.html#autotoc_md595", null ],
      [ "依赖规则", "core.html#autotoc_md596", null ],
      [ "谁在用它", "core.html#autotoc_md597", null ],
      [ "验证", "core.html#autotoc_md598", null ],
      [ "已知限制", "core.html#autotoc_md599", null ],
      [ "文档索引", "core.html#autotoc_md600", null ],
      [ "assert_fail", "md_docs_2core_2assert.html#autotoc_md542", null ],
      [ "UNIMUX_ASSERT", "md_docs_2core_2assert.html#autotoc_md543", null ],
      [ "覆盖默认实现", "md_docs_2core_2assert.html#autotoc_md544", null ],
      [ "数据异常不是契约破坏", "md_docs_2core_2assert.html#autotoc_md545", null ],
      [ "什么时候用", "md_docs_2core_2assert.html#autotoc_md546", null ],
      [ "热路径", "md_docs_2core_2assert.html#autotoc_md547", null ],
      [ "中断上下文", "md_docs_2core_2assert.html#autotoc_md548", null ]
    ] ],
    [ "bytes.hpp", "md_docs_2core_2bytes.html", [
      [ "边界", "md_docs_2core_2bytes.html#autotoc_md550", null ]
    ] ],
    [ "callback.hpp", "md_docs_2core_2callback.html", [
      [ "两种入口", "md_docs_2core_2callback.html#autotoc_md552", [
        [ "选哪个入口", "md_docs_2core_2callback.html#autotoc_md553", null ]
      ] ],
      [ "为什么需要上下文", "md_docs_2core_2callback.html#autotoc_md554", null ],
      [ "成员", "md_docs_2core_2callback.html#autotoc_md555", null ],
      [ "构造函数", "md_docs_2core_2callback.html#autotoc_md556", null ],
      [ "可调用对象的约束", "md_docs_2core_2callback.html#autotoc_md557", null ],
      [ "reset 与 is_valid", "md_docs_2core_2callback.html#autotoc_md558", null ],
      [ "operator()", "md_docs_2core_2callback.html#autotoc_md559", null ],
      [ "noexcept 偏特化", "md_docs_2core_2callback.html#autotoc_md560", [
        [ "目标必须自身声明 noexcept", "md_docs_2core_2callback.html#autotoc_md561", null ],
        [ "为什么要有这个特化", "md_docs_2core_2callback.html#autotoc_md562", null ]
      ] ],
      [ "绑定成员函数", "md_docs_2core_2callback.html#autotoc_md563", null ],
      [ "三种上下文", "md_docs_2core_2callback.html#autotoc_md564", null ],
      [ "寿命", "md_docs_2core_2callback.html#autotoc_md565", null ],
      [ "中断安全", "md_docs_2core_2callback.html#autotoc_md566", null ],
      [ "示例", "md_docs_2core_2callback.html#autotoc_md567", null ],
      [ "尺寸与复制", "md_docs_2core_2callback.html#autotoc_md568", null ],
      [ "已知限制", "md_docs_2core_2callback.html#autotoc_md569", null ]
    ] ],
    [ "event_hook.hpp", "md_docs_2core_2event__hook.html", [
      [ "1. 职责与边界", "md_docs_2core_2event__hook.html#autotoc_md571", null ],
      [ "2. EventHook", "md_docs_2core_2event__hook.html#autotoc_md572", [
        [ "2.1 接口", "md_docs_2core_2event__hook.html#autotoc_md573", null ],
        [ "2.2 fire(bool in_isr)", "md_docs_2core_2event__hook.html#autotoc_md574", null ],
        [ "2.3 目标必须自身声明 noexcept", "md_docs_2core_2event__hook.html#autotoc_md575", null ],
        [ "2.4 绑定时机", "md_docs_2core_2event__hook.html#autotoc_md576", null ]
      ] ],
      [ "3. EventFlag", "md_docs_2core_2event__hook.html#autotoc_md577", null ],
      [ "4. 接线点", "md_docs_2core_2event__hook.html#autotoc_md578", null ],
      [ "5. 三种接线范式", "md_docs_2core_2event__hook.html#autotoc_md579", [
        [ "范式 A：回调直连", "md_docs_2core_2event__hook.html#autotoc_md580", null ],
        [ "范式 B：队列 + 唤醒", "md_docs_2core_2event__hook.html#autotoc_md581", null ],
        [ "范式 C：裸机标志位", "md_docs_2core_2event__hook.html#autotoc_md582", null ]
      ] ],
      [ "6. 验证清单", "md_docs_2core_2event__hook.html#autotoc_md583", null ]
    ] ],
    [ "latest_value.hpp", "md_docs_2core_2latest__value.html", [
      [ "为什么放在 Core", "md_docs_2core_2latest__value.html#autotoc_md585", null ],
      [ "为什么用 seqlock", "md_docs_2core_2latest__value.html#autotoc_md586", null ],
      [ "用法", "md_docs_2core_2latest__value.html#autotoc_md587", null ],
      [ "语义边界", "md_docs_2core_2latest__value.html#autotoc_md588", null ],
      [ "类型约束", "md_docs_2core_2latest__value.html#autotoc_md589", null ],
      [ "验证", "md_docs_2core_2latest__value.html#autotoc_md590", null ]
    ] ],
    [ "log", "md_docs_2core_2log.html", [
      [ "等级", "md_docs_2core_2log.html#autotoc_md592", null ],
      [ "用法", "md_docs_2core_2log.html#autotoc_md593", null ],
      [ "验证", "md_docs_2core_2log.html#autotoc_md594", null ]
    ] ],
    [ "result.hpp", "md_docs_2core_2result.html", [
      [ "为什么这样设计", "md_docs_2core_2result.html#autotoc_md602", null ],
      [ "接口", "md_docs_2core_2result.html#autotoc_md603", null ],
      [ "约束与坑", "md_docs_2core_2result.html#autotoc_md604", null ],
      [ "验证方法", "md_docs_2core_2result.html#autotoc_md605", null ]
    ] ],
    [ "ring_buffer.hpp", "md_docs_2core_2ring__buffer.html", [
      [ "1. 为什么覆盖最旧", "md_docs_2core_2ring__buffer.html#autotoc_md607", null ],
      [ "2. 接口", "md_docs_2core_2ring__buffer.html#autotoc_md608", null ],
      [ "3. 并发契约", "md_docs_2core_2ring__buffer.html#autotoc_md609", [
        [ "<span class=\"tt\">pop</span> 期间必须屏蔽生产者中断", "md_docs_2core_2ring__buffer.html#autotoc_md610", null ],
        [ "<span class=\"tt\">peek</span>、<span class=\"tt\">consume_to</span> 与 <span class=\"tt\">pop</span> 的关系", "md_docs_2core_2ring__buffer.html#autotoc_md611", null ],
        [ "消费绝对序号", "md_docs_2core_2ring__buffer.html#autotoc_md612", null ]
      ] ],
      [ "4. 内存序", "md_docs_2core_2ring__buffer.html#autotoc_md613", null ],
      [ "5. 索引回绕", "md_docs_2core_2ring__buffer.html#autotoc_md614", null ],
      [ "6. 典型用法", "md_docs_2core_2ring__buffer.html#autotoc_md615", null ],
      [ "7. 验证清单", "md_docs_2core_2ring__buffer.html#autotoc_md616", null ]
    ] ],
    [ "status.hpp", "md_docs_2core_2status.html", [
      [ "StatusCode", "md_docs_2core_2status.html#autotoc_md618", null ],
      [ "Source", "md_docs_2core_2status.html#autotoc_md619", null ],
      [ "Status", "md_docs_2core_2status.html#autotoc_md620", null ],
      [ "Ok", "md_docs_2core_2status.html#autotoc_md621", null ],
      [ "示例", "md_docs_2core_2status.html#autotoc_md622", null ],
      [ "边界", "md_docs_2core_2status.html#autotoc_md623", null ]
    ] ],
    [ "time.hpp", "md_docs_2core_2time.html", [
      [ "SteadyClock", "md_docs_2core_2time.html#autotoc_md625", null ],
      [ "Duration 与 TimePoint", "md_docs_2core_2time.html#autotoc_md626", null ],
      [ "is_stale", "md_docs_2core_2time.html#autotoc_md627", null ],
      [ "TimePoint{} 的含义", "md_docs_2core_2time.html#autotoc_md628", null ],
      [ "时间从哪来", "md_docs_2core_2time.html#autotoc_md629", null ],
      [ "常见错误", "md_docs_2core_2time.html#autotoc_md630", null ]
    ] ],
    [ "units.hpp", "md_docs_2core_2units.html", [
      [ "设计取舍", "md_docs_2core_2units.html#autotoc_md632", null ],
      [ "类型", "md_docs_2core_2units.html#autotoc_md633", null ],
      [ "换算", "md_docs_2core_2units.html#autotoc_md634", null ],
      [ "PI", "md_docs_2core_2units.html#autotoc_md635", null ],
      [ "示例", "md_docs_2core_2units.html#autotoc_md636", null ],
      [ "什么时候不加类型", "md_docs_2core_2units.html#autotoc_md637", null ],
      [ "已知限制", "md_docs_2core_2units.html#autotoc_md638", null ]
    ] ]
];