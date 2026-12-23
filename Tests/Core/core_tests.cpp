// Core 层验证:尺寸与不变量在编译期检查,行为在运行期检查。
#include "unimux/core/bytes.hpp"
#include "unimux/core/callback.hpp"
#include "unimux/core/codec.hpp"
#include "unimux/core/event_hook.hpp"
#include "unimux/core/latest_value.hpp"
#include "unimux/core/lockable.hpp"
#include "unimux/core/result.hpp"
#include "unimux/core/ring_buffer.hpp"
#include "unimux/core/status.hpp"
#include "test_check.hpp"
#include "unimux/core/time.hpp"
#include "unimux/core/units.hpp"

#include <array>
#include <atomic>
#include <bit>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <span>
#include <thread>
#include <type_traits>

using namespace unimux::core;

// ---------- 编译期不变量 ----------

static_assert(sizeof(Status) == 4);
static_assert(std::is_trivially_copyable_v<Status>);
static_assert(Status{}.is_ok());
static_assert(!Status{StatusCode::Busy, Source::Device}.is_ok());

// Result 平铺存储 Status 与 T:名义开销是 sizeof(T) + sizeof(Status)。
// 对齐会在 Status 之后补空洞(Result<std::size_t> 里 4 字节的 Status 被补到 8 字节边界),
// 精确相等由对齐决定,所以这里只断言不小于。
static_assert(sizeof(Result<std::size_t>) >= sizeof(std::size_t) + sizeof(Status));
static_assert(sizeof(Result<std::uint8_t>) >= sizeof(std::uint8_t) + sizeof(Status));

// detail 加宽到 16 位后 Status 是 4 字节 align 2:align >= 4 的 payload 尺寸不变
// (3 字节的 Status 本来就要补一个字节到 4 字节边界),只有小 payload 多 2 字节。
static_assert(sizeof(Result<std::size_t>) == sizeof(std::size_t) + 8U);
static_assert(sizeof(Result<bool>) == 6U);

// 字节视图就是 span 别名,不额外包装。
static_assert(std::is_same_v<ByteView, std::span<const std::byte>>);

static_assert(sizeof(TimePoint) == 8);
static_assert(std::is_trivially_copyable_v<TimePoint>);

static_assert(sizeof(Rad) == 4);
static_assert(sizeof(Rpm) == 4);
static_assert(!std::is_convertible_v<float, Rpm>);
static_assert(!std::is_convertible_v<Rpm, float>);

// 三个指针:分发入口 + 内联负载(函数指针与上下文),与目标位宽无关
static_assert(sizeof(Callback<void(int)>) == 3 * sizeof(void *));
static_assert(sizeof(Callback<bool()>) == 3 * sizeof(void *));

// 可能从中断触发的回调与事件钩子同样是三个指针
static_assert(sizeof(Callback<void(int) noexcept>) == 3 * sizeof(void *));
static_assert(sizeof(EventHook) == 2 * sizeof(void *));

// 两个特化共用一份实现:仍然可平凡复制,类型上仍然互不等价
static_assert(std::is_trivially_copyable_v<Callback<void(int)>>);
static_assert(std::is_trivially_copyable_v<Callback<void(int) noexcept>>);
static_assert(!std::is_same_v<Callback<void(int)>, Callback<void(int) noexcept>>);

// 裸机事件标志是原子标志 + 主循环检查,不可拷贝
static_assert(!std::is_copy_constructible_v<EventFlag>);
static_assert(!std::is_copy_assignable_v<EventFlag>);

// ---------- Status ----------

void test_status()
{
    CHECK(Status{}.is_ok());
    CHECK(Ok.is_ok());
    CHECK(!Status{StatusCode::Overflow}.is_ok());

    const Status timeout{StatusCode::Timeout, Source::Device, 7};
    CHECK(timeout.code == StatusCode::Timeout);
    CHECK(timeout.source == Source::Device);
    CHECK_EQ(timeout.detail, 7);

    CHECK(Status{} == Ok);
    CHECK(Status{StatusCode::Busy} != Ok);
}

// ---------- Result ----------

// UNIMUX_TRY 的样例:失败时把同一个 Status 原样往上抛。
Status try_status(bool fail)
{
    // 宏实参里的逗号会被预处理器切开,先绑定到局部变量再交给宏
    const Status status{fail ? StatusCode::Busy : StatusCode::Ok, Source::Core, 9};
    UNIMUX_TRY(status);
    return Ok;
}

// UNIMUX_TRY_ASSIGN 的样例:成功时赋值,失败时提前返回状态。
Status try_assign(int &target, bool succeed)
{
    const Result<int> source =
        succeed ? Result<int>{11}
                : Result<int>{Status{StatusCode::InvalidArgument, Source::Core}};
    UNIMUX_TRY_ASSIGN(target, source);
    return Ok;
}

void test_result()
{
    // 成功路径
    const Result<int> ok{42};
    CHECK(ok.is_ok());
    CHECK(static_cast<bool>(ok));
    CHECK(ok.status() == Ok);
    CHECK(ok.status().code == StatusCode::Ok);
    CHECK_EQ(ok.value(), 42);
    CHECK_EQ(ok.value_or(7), 42);

    // 失败路径:状态带码与来源,value() 会触发断言,只能走 value_or 拿兜底值
    const Result<int> failed{Status{StatusCode::Timeout, Source::Device, 3}};
    CHECK(!failed.is_ok());
    CHECK(!static_cast<bool>(failed));
    CHECK(failed.status().code == StatusCode::Timeout);
    CHECK(failed.status().source == Source::Device);
    CHECK_EQ(failed.status().detail, 3);
    CHECK_EQ(failed.value_or(7), 7);

    // 非 Status 值类型:下标这类整型同样能装
    const Result<std::size_t> index{std::size_t{5}};
    CHECK(index.is_ok());
    CHECK_EQ(index.value(), 5U);
    CHECK_EQ(index.value_or(9U), 5U);

    const Result<std::size_t> missing{Status{StatusCode::Overflow, Source::System}};
    CHECK(!missing.is_ok());
    CHECK(missing.status().code == StatusCode::Overflow);
    CHECK(missing.status().source == Source::System);
    CHECK_EQ(missing.value_or(9U), 9U);

    // 默认构造:状态是 Ok,值是 T 的默认值
    const Result<int> empty{};
    CHECK(empty.is_ok());
    CHECK_EQ(empty.value(), 0);

    // UNIMUX_TRY:失败时从函数返回同一个 Status
    CHECK(try_status(false).is_ok());
    const Status busy = try_status(true);
    CHECK(busy.code == StatusCode::Busy);
    CHECK(busy.source == Source::Core);
    CHECK_EQ(busy.detail, 9);

    // UNIMUX_TRY_ASSIGN:成功时赋值,失败时提前返回且不赋值
    int assigned = 0;
    CHECK(try_assign(assigned, true).is_ok());
    CHECK_EQ(assigned, 11);
    assigned = 0;
    const Status invalid = try_assign(assigned, false);
    CHECK(invalid.code == StatusCode::InvalidArgument);
    CHECK(invalid.source == Source::Core);
    CHECK_EQ(assigned, 0);
}

// ---------- 时间 ----------

void test_time()
{
    using std::chrono::microseconds;
    using std::chrono::milliseconds;

    const TimePoint t0{};
    const TimePoint t1 = t0 + milliseconds{5};

    CHECK_EQ((t1 - t0).count(), int64_t{5000});
    CHECK(is_stale(t0, t1, milliseconds{4}));
    CHECK(!is_stale(t0, t1, milliseconds{5}));
    CHECK(!is_stale(t0, t1, milliseconds{6}));

    // 时钟值小于时间戳时不判为过期
    CHECK(is_stale(t1, t0, milliseconds{0}));
    CHECK(is_stale(t1, t0, microseconds{1}));
}

// ---------- 单位 ----------

void test_units()
{
    CHECK(std::fabs(to_deg(Rad{PI}).deg - 180.0f) < 1e-3f);
    CHECK(std::fabs(to_rad(Deg{90.0f}).rad - PI * 0.5f) < 1e-6f);
    CHECK(std::fabs(to_deg(to_rad(Deg{37.0f})).deg - 37.0f) < 1e-4f);

    CHECK(std::fabs(to_rpm(Radps{1.0f}).rpm - 9.5492966f) < 1e-3f);
    CHECK(std::fabs(to_radps(Rpm{1000.0f}).radps - 104.71976f) < 1e-2f);
    CHECK(std::fabs(to_radps(to_rpm(Radps{1234.0f})).radps - 1234.0f) < 1e-2f);

    CHECK(std::fabs(to_nm(Kgfcm{1.0f}).nm - 0.0980665f) < 1e-6f);
    CHECK(std::fabs(to_kgfcm(Nm{9.80665f}).kgfcm - 100.0f) < 1e-2f);

    // g 与 m/s^2:量程按 g 标,动力学按 m/s^2 算,往返必须闭合
    CHECK(std::fabs(to_mps2(Gravity{1.0f}).mps2 - GRAVITY) < 1e-6f);
    CHECK(std::fabs(to_gravity(Mps2{GRAVITY}).gravity - 1.0f) < 1e-6f);
    CHECK(std::fabs(to_gravity(to_mps2(Gravity{16.0f})).gravity - 16.0f) < 1e-4f);
    CHECK(std::fabs(to_mps2(Gravity{0.0f}).mps2) < 1e-9f);
}

// ---------- 回调 ----------

struct Counter
{
    int total = 0;

    static void add(void *context, int value)
    {
        static_cast<Counter *>(context)->total += value;
    }

    static bool is_positive(void *, int value)
    {
        return value > 0;
    }

    static int doubled(int value)
    {
        return value * 2;
    }
};

void test_callback()
{
    const Callback<void(int)> empty;
    CHECK(!empty.is_valid());
    CHECK(!empty);
    empty(100);    // 空回调不得崩溃

    Counter counter;
    const Callback<void(int)> cb{&Counter::add, &counter};
    CHECK(cb.is_valid());
    CHECK(cb);
    cb(5);
    cb(7);
    CHECK_EQ(counter.total, 12);

    // 带返回值的签名:空回调返回 R{}
    const Callback<bool(int)> missing;
    CHECK(!missing(5));

    const Callback<bool(int)> is_positive{&Counter::is_positive, &counter};
    CHECK(is_positive(1));
    CHECK(!is_positive(-1));

    // 捕获 lambda:上下文直接进内联负载,不再写 static 跳板
    Counter captured;
    const Callback<void(int)> by_ref{[&captured](int value) { captured.total += value; }};
    CHECK(by_ref.is_valid());
    by_ref(3);
    by_ref(4);
    CHECK_EQ(captured.total, 7);

    // 无捕获的普通函数指针也能直接绑,不需要凑一个 context
    const Callback<int(int)> plain_fn{&Counter::doubled};
    CHECK_EQ(plain_fn(21), 42);

    // 拷贝后仍有效,捕获的引用保持共享
    const Callback<void(int)> copy = by_ref;
    copy(5);
    CHECK_EQ(captured.total, 12);

    // 两个指针的捕获正好占满内联负载
    int left = 0;
    int right = 0;
    const Callback<void()> two_captures{[&left, &right] { ++left; ++right; }};
    two_captures();
    CHECK_EQ(left, 1);
    CHECK_EQ(right, 1);

    // reset 之后退化为空回调,调用既不崩溃也不改动目标
    Callback<void(int)> resettable{[&captured](int value) { captured.total += value; }};
    resettable(1);
    CHECK_EQ(captured.total, 13);
    resettable.reset();
    CHECK(!resettable.is_valid());
    CHECK(!resettable);
    resettable(100);
    CHECK_EQ(captured.total, 13);

    // 重新绑定会覆盖旧目标
    Counter other;
    resettable = Callback<void(int)>{[&other](int value) { other.total += value; }};
    CHECK(resettable.is_valid());
    resettable(9);
    CHECK_EQ(other.total, 9);
    CHECK_EQ(captured.total, 13);

    // = nullptr 解绑,与 reset() 等价
    Callback<void(int)> unbindable{[&captured](int value) { captured.total += value; }};
    unbindable = nullptr;
    CHECK(!unbindable.is_valid());
    unbindable(100);
    CHECK_EQ(captured.total, 13);
}

// ---------- 可能从中断触发的回调 ----------

namespace
{
// 模拟一个可能在中断里跑的回调目标
struct ISRCounter
{
    unsigned total{0};
    unsigned isr_hits{0};

    static void add(void *context, bool in_isr, int value) noexcept
    {
        auto *self = static_cast<ISRCounter *>(context);
        self->total += static_cast<unsigned>(value);
        if (in_isr)
        {
            ++self->isr_hits;
        }
    }

    static bool is_positive(void *, int value) noexcept
    {
        return value > 0;
    }
};

struct HookProbe
{
    unsigned fires{0};
    unsigned isr_fires{0};
    bool last_in_isr{false};

    static void on_event(void *context, bool in_isr) noexcept
    {
        auto *self = static_cast<HookProbe *>(context);
        ++self->fires;
        if (in_isr)
        {
            ++self->isr_fires;
        }
        self->last_in_isr = in_isr;
    }
};
}    // namespace

void test_callback_noexcept()
{
    const Callback<void(bool, int) noexcept> empty;
    CHECK(!empty.is_valid());
    CHECK(!empty);
    empty(true, 1);    // 空回调不得崩溃

    ISRCounter counter;
    const Callback<void(bool, int) noexcept> cb{&ISRCounter::add, &counter};
    CHECK(cb.is_valid());
    CHECK(cb);
    cb(true, 5);
    cb(false, 7);
    CHECK_EQ(counter.total, 12U);
    CHECK_EQ(counter.isr_hits, 1U);    // in_isr 由调用点给出,不是恒为 true

    // 带返回值的 noexcept 签名:空回调返回 R{}
    const Callback<bool(int) noexcept> missing;
    CHECK(!missing(5));
    const Callback<bool(int) noexcept> is_positive{&ISRCounter::is_positive, nullptr};
    CHECK(is_positive(1));
    CHECK(!is_positive(-1));

    // noexcept 的无捕获 lambda 可以直接给
    unsigned hits = 0U;
    const Callback<void(bool) noexcept> from_lambda{
        [](void *context, bool) noexcept { ++*static_cast<unsigned *>(context); }, &hits};
    from_lambda(true);
    CHECK_EQ(hits, 1U);

    // 带捕获的 noexcept lambda:目标自身声明 noexcept 就能绑
    unsigned isr_capture = 0U;
    const Callback<void(bool) noexcept> captured_isr{
        [&isr_capture](bool in_isr) noexcept { isr_capture += in_isr ? 1U : 0U; }};
    CHECK(captured_isr.is_valid());
    captured_isr(true);
    captured_isr(false);
    CHECK_EQ(isr_capture, 1U);

    // reset 之后退化为空回调
    Callback<void(bool) noexcept> resettable_isr{[&isr_capture](bool) noexcept { ++isr_capture; }};
    resettable_isr(true);
    CHECK_EQ(isr_capture, 2U);
    resettable_isr.reset();
    CHECK(!resettable_isr.is_valid());
    resettable_isr(true);
    CHECK_EQ(isr_capture, 2U);

    // noexcept 特化同样支持 = nullptr
    resettable_isr = nullptr;
    CHECK(!resettable_isr.is_valid());
    resettable_isr(true);
    CHECK_EQ(isr_capture, 2U);
}

// ---------- 事件钩子 ----------

void test_event_hook()
{
    const EventHook unbound;
    CHECK(!unbound.is_bound());
    CHECK(!unbound);
    unbound.fire(true);    // 空钩子不得崩溃
    unbound.fire(false);

    HookProbe probe;
    const EventHook hook{&HookProbe::on_event, &probe};
    CHECK(hook.is_bound());
    CHECK(hook);
    hook.fire(true);
    hook.fire(false);
    hook.fire(false);
    CHECK_EQ(probe.fires, 3U);
    CHECK_EQ(probe.isr_fires, 1U);
    CHECK(!probe.last_in_isr);

    // 裸机适配器:置位由钩子做,取走由主循环做
    EventFlag flag;
    CHECK(!flag.is_pending());
    CHECK(!flag.take());

    const EventHook flag_hook = flag.hook();
    CHECK(flag_hook.is_bound());
    flag_hook.fire(true);
    CHECK(flag.is_pending());
    CHECK(flag.is_pending());    // 只读查询不消费
    CHECK(flag.take());
    CHECK(!flag.is_pending());
    CHECK(!flag.take());         // 已取走

    // 多次事件合并成一次,但至少能取到一次:不漏
    flag_hook.fire(true);
    flag_hook.fire(false);
    CHECK(flag.take());

    flag_hook.fire(true);
    flag.clear();
    CHECK(!flag.is_pending());
}

// ---------- 环形缓冲 ----------

void test_ring_buffer()
{
    RingBuffer<int, 4> buffer;
    static_assert(RingBuffer<int, 4>::capacity() == 4);

    int value = 0;
    CHECK(buffer.is_empty());
    CHECK(!buffer.pop(value));

    CHECK(buffer.push(1));
    CHECK(buffer.push(2));
    CHECK_EQ(buffer.size(), 2U);

    CHECK(buffer.pop(value));
    CHECK_EQ(value, 1);
    CHECK(buffer.pop(value));
    CHECK_EQ(value, 2);
    CHECK(buffer.is_empty());

    // 回绕:连续放入 6 个,只保留最新 4 个
    for (int i = 0; i < 6; ++i)
    {
        buffer.push(i);
    }
    CHECK_EQ(buffer.size(), 4U);
    for (int i = 2; i < 6; ++i)
    {
        CHECK(buffer.pop(value));
        CHECK_EQ(value, i);
    }

    // 满时覆盖最旧,并返回 false
    buffer.clear();
    for (int i = 0; i < 4; ++i)
    {
        CHECK(buffer.push(i));
    }
    CHECK(buffer.is_full());
    CHECK(!buffer.push(4));
    CHECK_EQ(buffer.size(), 4U);
    CHECK(buffer.pop(value));
    CHECK_EQ(value, 1);

    buffer.clear();
    CHECK(buffer.is_empty());

    // peek 不消费,consume_to 才推进读位置
    buffer.push(10);
    buffer.push(11);
    buffer.push(12);

    int view[4]{};
    const RingView window = buffer.peek(view, 4);
    CHECK_EQ(window.size, 3U);
    CHECK_EQ(view[0], 10);
    CHECK_EQ(view[1], 11);
    CHECK_EQ(view[2], 12);
    CHECK_EQ(buffer.size(), 3U);

    buffer.consume_to(window.begin + 2U);
    CHECK_EQ(buffer.size(), 1U);
    CHECK_EQ(buffer.front_position(), window.begin + 2U);

    // 只能前进:更早的序号被忽略
    buffer.consume_to(window.begin);
    CHECK_EQ(buffer.size(), 1U);

    // 超过写位置时钳到写位置
    buffer.consume_to(buffer.back_position() + 10U);
    CHECK(buffer.is_empty());

    // peek 受 capacity 限制
    buffer.push(20);
    buffer.push(21);
    const RingView limited = buffer.peek(view, 1);
    CHECK_EQ(limited.size, 1U);
    CHECK_EQ(view[0], 20);

    // 回绕后 peek 顺序仍然正确
    buffer.clear();
    for (int i = 0; i < 6; ++i)
    {
        buffer.push(i);
    }
    const RingView wrapped = buffer.peek(view, 4);
    CHECK_EQ(wrapped.size, 4U);
    for (int i = 0; i < 4; ++i)
    {
        CHECK_EQ(view[i], i + 2);
    }

    // read 语义:peek + consume_to
    const RingView drained = buffer.peek(view, 4);
    buffer.consume_to(drained.begin + static_cast<std::uint32_t>(drained.size));
    CHECK(buffer.is_empty());
}

// ---------- Lockable / LockGuard ----------

// 记录加解锁次数的假实现:第 attempts 次之内才允许拿到锁。
class FakeLockable final : public Lockable
{
public:
    explicit FakeLockable(int succeed_after) noexcept : succeed_after_{succeed_after} {}

    [[nodiscard]] bool lock(Duration) noexcept override
    {
        ++lock_calls;
        if (lock_calls >= succeed_after_)
        {
            is_held = true;
            return true;
        }
        return false;
    }

    void unlock() noexcept override
    {
        ++unlock_calls;
        is_held = false;
    }

    int succeed_after_;
    int lock_calls{0};
    int unlock_calls{0};
    bool is_held{false};
};

void test_lockable()
{
    // 第一次就拿到:析构时解锁
    {
        FakeLockable lockable{1};
        {
            const LockGuard guard{lockable, Duration{0}};
            CHECK(guard.is_locked());
            CHECK(lockable.is_held);
        }
        CHECK(!lockable.is_held);
        CHECK_EQ(lockable.lock_calls, 1);
        CHECK_EQ(lockable.unlock_calls, 1);
    }

    // 拿不到:is_locked() 为 false,析构不调 unlock
    {
        FakeLockable lockable{2};
        {
            const LockGuard guard{lockable, Duration{0}};
            CHECK(!guard.is_locked());
            CHECK(!lockable.is_held);
        }
        CHECK_EQ(lockable.lock_calls, 1);
        CHECK_EQ(lockable.unlock_calls, 0);
    }
}

// ---------- LatestValue ----------

struct LatestProbe
{
    std::uint32_t seq{0};
    std::uint32_t check{0};    // 恒等于 ~seq,撕裂时两者对不上
    std::uint32_t pad[4]{};
};

void test_latest_value()
{
    {
        LatestValue<LatestProbe> latest;
        CHECK_EQ(latest.version(), 0U);
        CHECK_EQ(latest.read().seq, 0U);

        latest.publish(LatestProbe{1U, ~1U, {}});
        CHECK_EQ(latest.version(), 1U);
        CHECK_EQ(latest.read().seq, 1U);

        // 后发布的覆盖先发布的
        latest.publish(LatestProbe{7U, ~7U, {}});
        latest.publish(LatestProbe{9U, ~9U, {}});
        CHECK_EQ(latest.version(), 3U);
        const LatestProbe last = latest.read();
        CHECK_EQ(last.seq, 9U);
        CHECK_EQ(last.check, ~9U);
    }

    // 写者一帧都不写时,读者拿到的是默认值,不会死循环
    {
        struct Idle
        {
            std::uint32_t value{0xFFFFFFFFU};
        };
        LatestValue<Idle> latest;
        (void)latest.read();
        CHECK_EQ(latest.read().value, 0xFFFFFFFFU);
        CHECK_EQ(latest.version(), 0U);
    }

    // 真并发:写者不停发布,读者校验每一份副本都是完整的一帧。
    // seqlock 的全部价值就在这里——撕裂的数据会让 seq 与 ~seq 对不上。
    {
        LatestValue<LatestProbe> latest;
        std::atomic<bool> stop{false};
        std::atomic<std::uint32_t> bad{0};

        std::thread writer{[&]
                           {
                               for (std::uint32_t i = 1U; i <= 200'000U; ++i)
                               {
                                   latest.publish(LatestProbe{i, ~i, {}});
                               }
                               stop.store(true, std::memory_order_release);
                           }};

        std::thread reader{[&]
                           {
                               while (!stop.load(std::memory_order_acquire))
                               {
                                   const LatestProbe probe = latest.read();
                                   if (probe.seq != 0U && probe.check != ~probe.seq)
                                   {
                                       bad.fetch_add(1U, std::memory_order_relaxed);
                                   }
                               }
                           }};

        writer.join();
        reader.join();
        CHECK_EQ(bad.load(), 0U);
        CHECK_EQ(latest.version(), 200'000U);
        CHECK_EQ(latest.read().check, ~latest.read().seq);
    }

    // Callback: 空函数指针保持空状态;支持转发只移动参数
    {
        int (*null_fn)(int) = nullptr;
        Callback<int(int)> empty_cb{null_fn};
        CHECK(!empty_cb);

        struct MoveOnly
        {
            int value{0};
            explicit MoveOnly(int v) noexcept : value{v} {}
            MoveOnly(const MoveOnly &) = delete;
            MoveOnly &operator=(const MoveOnly &) = delete;
            MoveOnly(MoveOnly &&other) noexcept : value{other.value} { other.value = -1; }
            MoveOnly &operator=(MoveOnly &&) = delete;
        };
        Callback<int(MoveOnly)> move_cb{[](MoveOnly m) { return m.value * 3; }};
        CHECK(static_cast<bool>(move_cb));
        CHECK_EQ(move_cb(MoveOnly{7}), 21);

        // 16B 内联 + 8B 对齐跨平台一致: 同时捕获指针与 64 位整数
        int anchor = 5;
        std::int64_t wide = 100;
        Callback<std::int64_t()> wide_cb{[&anchor, wide] { return wide + anchor; }};
        CHECK_EQ(wide_cb(), 105);
    }

    // UNIMUX_TRY_ASSIGN: 支持成员左值与无花括号 if/else
    {
        struct Holder
        {
            int x{0};
        };
        auto parse = [](bool ok, Holder &out) -> Status
        {
            auto produce = [ok]() -> Result<int>
            {
                if (ok)
                {
                    return 42;
                }
                return Status{StatusCode::InvalidArgument, Source::Core};
            };
            if (true)
                UNIMUX_TRY_ASSIGN(out.x, produce());
            else
                out.x = -1;
            return Ok;
        };
        Holder h{};
        CHECK(parse(true, h).is_ok());
        CHECK_EQ(h.x, 42);
        CHECK_EQ(parse(false, h).code, StatusCode::InvalidArgument);
    }
}

// ---------- codec ----------

void test_codec()
{
    constexpr std::array<std::uint8_t, 4> kOneF32LE{0x00U, 0x00U, 0x80U, 0x3FU};
    constexpr std::array<std::uint8_t, 4> kOneF32BE{0x3FU, 0x80U, 0x00U, 0x00U};
    constexpr std::array<std::uint8_t, 8> kOneF64LE{0x00U, 0x00U, 0x00U, 0x00U,
                                                    0x00U, 0x00U, 0xF0U, 0x3FU};
    constexpr std::array<std::uint8_t, 8> kOneF64BE{0x3FU, 0xF0U, 0x00U, 0x00U,
                                                    0x00U, 0x00U, 0x00U, 0x00U};
    static_assert(decode_f32_le(kOneF32LE.data()) == 1.0f);
    static_assert(decode_f32_be(kOneF32BE.data()) == 1.0f);
    static_assert(decode_f64_le(kOneF64LE.data()) == 1.0);
    static_assert(decode_f64_be(kOneF64BE.data()) == 1.0);

    // u32_be / u64_le / u64_be
    {
        std::array<std::uint8_t, 4> u32_buf{};
        encode_u32_be(u32_buf.data(), 0x12345678U);
        CHECK_EQ(static_cast<unsigned>(u32_buf[0]), 0x12U);
        CHECK_EQ(static_cast<unsigned>(u32_buf[1]), 0x34U);
        CHECK_EQ(static_cast<unsigned>(u32_buf[2]), 0x56U);
        CHECK_EQ(static_cast<unsigned>(u32_buf[3]), 0x78U);
        CHECK_EQ(decode_u32_be(u32_buf.data()), 0x12345678U);

        constexpr std::uint64_t kU64 = 0x0123456789ABCDEFULL;
        std::array<std::uint8_t, 8> u64_le{};
        std::array<std::uint8_t, 8> u64_be{};
        encode_u64_le(u64_le.data(), kU64);
        encode_u64_be(u64_be.data(), kU64);
        CHECK_EQ(static_cast<unsigned>(u64_le[0]), 0xEFU);
        CHECK_EQ(static_cast<unsigned>(u64_le[7]), 0x01U);
        CHECK_EQ(static_cast<unsigned>(u64_be[0]), 0x01U);
        CHECK_EQ(static_cast<unsigned>(u64_be[7]), 0xEFU);
        CHECK_EQ(decode_u64_le(u64_le.data()), kU64);
        CHECK_EQ(decode_u64_be(u64_be.data()), kU64);
    }

    // f32 小端/大端已知 IEEE-754 字节序列
    {
        constexpr std::array<std::uint8_t, 4> k25_5LE{0x00U, 0x00U, 0xCCU, 0x41U};
        constexpr std::array<std::uint8_t, 4> k25_5BE{0x41U, 0xCCU, 0x00U, 0x00U};
        constexpr std::array<std::uint8_t, 4> kNeg12_5LE{0x00U, 0x00U, 0x48U, 0xC1U};
        constexpr std::array<std::uint8_t, 4> kNeg12_5BE{0xC1U, 0x48U, 0x00U, 0x00U};

        CHECK(decode_f32_le(kOneF32LE.data()) == 1.0f);
        CHECK(decode_f32_be(kOneF32BE.data()) == 1.0f);
        CHECK(decode_f32_le(k25_5LE.data()) == 25.5f);
        CHECK(decode_f32_be(k25_5BE.data()) == 25.5f);
        CHECK(decode_f32_le(kNeg12_5LE.data()) == -12.5f);
        CHECK(decode_f32_be(kNeg12_5BE.data()) == -12.5f);

        // 非对齐偏移读写 (buf + 1)
        std::array<std::uint8_t, 6> unaligned{};
        encode_f32_le(unaligned.data() + 1U, 25.5f);
        CHECK(unaligned[1] == 0x00U && unaligned[2] == 0x00U &&
              unaligned[3] == 0xCCU && unaligned[4] == 0x41U);
        CHECK(decode_f32_le(unaligned.data() + 1U) == 25.5f);

        encode_f32_be(unaligned.data() + 1U, -12.5f);
        CHECK(unaligned[1] == 0xC1U && unaligned[2] == 0x48U &&
              unaligned[3] == 0x00U && unaligned[4] == 0x00U);
        CHECK(decode_f32_be(unaligned.data() + 1U) == -12.5f);

        // -0.0f 符号位、+Inf 与 quiet NaN 位模式往返
        std::array<std::uint8_t, 4> special{};
        encode_f32_le(special.data(), -0.0f);
        CHECK_EQ(std::bit_cast<std::uint32_t>(decode_f32_le(special.data())), 0x80000000U);
        encode_f32_be(special.data(), -0.0f);
        CHECK_EQ(std::bit_cast<std::uint32_t>(decode_f32_be(special.data())), 0x80000000U);

        const float pos_inf = std::bit_cast<float>(0x7F800000U);
        encode_f32_le(special.data(), pos_inf);
        CHECK_EQ(std::bit_cast<std::uint32_t>(decode_f32_le(special.data())), 0x7F800000U);
        encode_f32_be(special.data(), pos_inf);
        CHECK_EQ(std::bit_cast<std::uint32_t>(decode_f32_be(special.data())), 0x7F800000U);

        const float qnan = std::bit_cast<float>(0x7FC00000U);
        encode_f32_le(special.data(), qnan);
        CHECK_EQ(std::bit_cast<std::uint32_t>(decode_f32_le(special.data())), 0x7FC00000U);
        encode_f32_be(special.data(), qnan);
        CHECK_EQ(std::bit_cast<std::uint32_t>(decode_f32_be(special.data())), 0x7FC00000U);
    }

    // f64 小端/大端已知值与往返
    {
        CHECK(decode_f64_le(kOneF64LE.data()) == 1.0);
        CHECK(decode_f64_be(kOneF64BE.data()) == 1.0);

        constexpr double kSample = -123.456;
        std::array<std::uint8_t, 10> buf{};
        encode_f64_le(buf.data() + 1U, kSample);
        CHECK_EQ(std::bit_cast<std::uint64_t>(decode_f64_le(buf.data() + 1U)),
                 std::bit_cast<std::uint64_t>(kSample));

        encode_f64_be(buf.data() + 1U, kSample);
        CHECK_EQ(std::bit_cast<std::uint64_t>(decode_f64_be(buf.data() + 1U)),
                 std::bit_cast<std::uint64_t>(kSample));
    }
}

int main()
{
    TEST_SECTION("status");
    test_status();    TEST_SECTION("result");
    test_result();
    TEST_SECTION("time");
    test_time();
    TEST_SECTION("units");
    test_units();
    TEST_SECTION("callback");
    test_callback();
    TEST_SECTION("callback noexcept");
    test_callback_noexcept();
    TEST_SECTION("event hook");
    test_event_hook();
    TEST_SECTION("ring_buffer");
    test_ring_buffer();
    TEST_SECTION("lockable");
    test_lockable();
    TEST_SECTION("latest value");
    test_latest_value();
    TEST_SECTION("codec");
    test_codec();
    return thmtest::summary();
}
