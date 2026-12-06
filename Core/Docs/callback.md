# callback.hpp

非拥有的回调：既能存「函数指针 + 上下文」，也能存一个短小的可调用对象（lambda、函数对象）。不分配内存，捕获超过内联负载在编译期拒绝。

```cpp
template <class Signature = void(), std::size_t InlineBytes = 2 * sizeof(void *)>
class Callback;
```

签名按函数类型书写，`Args...` 决定调用时传什么，`R` 决定返回什么：

```cpp
Callback<>                            // void()
Callback<void(bool)>                  // void(bool)
Callback<bool(core::TimePoint)>       // bool(core::TimePoint)
Callback<void(const pal::CANFrame &)> // void(const pal::CANFrame &)
```

## 两种入口

两种入口共用同一个类型，构造时自动分派。

**可调用对象入口**：直接给 lambda、函数对象或普通函数指针，目标按值存一份副本。

```cpp
router.add(id, [this](const pal::CANFrame &frame) { handle(frame); });
```

**函数指针入口**：函数指针 + 上下文指针，第一个参数固定是 `void *context`，两个指针原样存进负载。

```cpp
static void on_frame(void *context, const pal::CANFrame &frame);
router.add(id, {&on_frame, this});
```

### 选哪个入口

| 情形 | 入口 |
|---|---|
| 回调体是一行转发或空实现，捕获状态不超过 `InlineBytes` | 可调用对象入口 |
| 回调体是实质逻辑，值得有自己的名字 | 成员函数 + 注册处 lambda 转发 |
| 捕获状态超过 `InlineBytes` | 函数指针入口，context 指向那块状态 |
| 目标签名由 C 侧固定（HAL 的 `void (*)(void *, ...)`） | 函数指针入口 |
| API 边界上调用方可能是 C 风格代码 | 函数指针入口 |

回调体是实质逻辑时不把函数体搬进 lambda 参数：注册处的 lambda 只做转发，函数体留在成员函数里，断点仍落在成员函数上。

当前生产代码只用可调用对象入口，函数指针入口是给上表后三种情形留的逃生舱。

## 为什么需要上下文

C 的函数指针只记录要执行哪段代码，不记录数据在哪。中断服务函数尤其明显，`HAL_CAN_RxFifo0MsgCallback(CAN_HandleTypeDef*)` 的签名由 HAL 固定，没有位置放"这帧属于哪个电机"。

`void *context` 把这条信息带进去：注册时存下，调用时原样传回。

可调用对象入口把这件事自动化了：lambda 捕获的 `this` 和引用就是上下文，不需要再写 `static` 跳板和 `static_cast`。

## 成员

```cpp
Invoke invoke_{nullptr};                    // 分发入口
alignas(...) std::byte payload_[N]{};       // 内联负载
```

分发指针决定这次调用走哪条路：函数指针入口指向 `invoke_plain`，可调用对象入口指向 `invoke_stored<F>`。空回调就是 `invoke_ == nullptr`。

负载里放两种东西之一：

- 函数指针入口：`(函数指针, 上下文指针)`，16 字节（32 位目标 8 字节）
- 可调用对象：对象本身的一份副本，上限 `InlineBytes`

默认 `InlineBytes = 2 * sizeof(void *)`，64 位目标是 16 字节，正好够捕获 `this` 加一个引用。负载实际大小是 `PAYLOAD_BYTES = max(InlineBytes, sizeof(Plain))`；`InlineBytes` 小于两个指针时由 `static_assert` 拒绝。

尺寸：

| 目标 | 函数指针入口 | 可调用对象入口 |
|---|---|---|
| 64 位 | 8 + 16 = 24 字节 | 24 字节 |
| 32 位 | 4 + 8 = 12 字节 | 12 字节 |

两个入口尺寸相同：函数指针入口的负载正好是 `sizeof(Plain)`，可调用对象入口的负载是 `InlineBytes`，取大者。

分发链：

| 入口 | 调用路径 | 间接调用次数 |
|---|---|---|
| 可调用对象入口 | `invoke_` → `invoke_stored<F>` → 目标 | 1 |
| 函数指针入口 | `invoke_` → `invoke_plain` → `plain.function()` | 2 |

可调用对象入口在 `invoke_stored<F>` 里按具体类型调用目标，编译器可以直接内联；函数指针入口的目标签名在注册时不确定，只能在 `invoke_plain` 里从负载取出函数指针再调用一次。

比旧版（纯函数指针 + context）多一个分发指针。这是支持捕获的物理下限：16 字节只够存「函数指针 + context」，再放捕获内容就必须扩负载，而分发需要一个独立的指针。

参数按值传递，大结构体应写成引用，否则每次调用都复制：

```cpp
Callback<void(const CANFrame &)>    // 传引用
Callback<void(CANFrame)>            // 每次调用复制整个帧
```

## 构造函数

```cpp
constexpr Callback();                                          // 空回调
constexpr Callback(std::nullptr_t);                            // 空回调
Callback(Function function, void *context);                    // 函数指针入口
template <class F> Callback(F &&callable);                     // 可调用对象入口
constexpr Callback &operator=(std::nullptr_t) noexcept;        // 解绑
```

默认构造得到空回调。`operator=(std::nullptr_t)` 等价于 `reset()`，让清空回调可以直接写成 `= nullptr`。

函数指针入口与可调用对象入口的构造函数都不带 `constexpr`：函数体里有 `std::memcpy` 和 placement `new`，无法常量求值。能常量求值的只有空回调的两种构造和 `operator=(std::nullptr_t)`。

`Callback<R(Args...) noexcept>` 偏特化的函数指针入口是模板 + `static_assert`，见下面的「noexcept 偏特化」一节。

## 可调用对象的约束

```cpp
template <class F>
CallbackImpl(F &&callable) noexcept
{
    static_assert(sizeof(Decayed) <= PAYLOAD_BYTES, "捕获内容超过内联负载...");
    static_assert(alignof(Decayed) <= PAYLOAD_ALIGN, "可调用对象的对齐超过内联负载");
    static_assert(std::is_trivially_copyable_v<Decayed>, "回调对象必须可平凡复制");
    static_assert(std::is_trivially_destructible_v<Decayed>, "回调对象必须可平凡析构");
    static_assert(std::is_invocable_r_v<R, const Decayed &, Args...>, "回调签名不匹配");
}
```

这些约束都来自同一个目标：零堆分配、无常驻钩子。约束定义在 `detail::CallbackImpl` 里，两个公开特化共用。

| 约束 | 原因 |
|---|---|
| `sizeof <= InlineBytes` | 超出就没有地方放，只能上堆，不允许 |
| `alignof <= PAYLOAD_ALIGN` | 负载按 `Plain` 的对齐分配，目标的对齐不能超过它 |
| 平凡可复制 | 回调按值复制进注册表，拷贝必须是字节复制 |
| 平凡可析构 | 没有析构钩子，`reset()` 才能只是把分发指针置空 |
| `const` 可调用 | `Callback::operator()` 是 const，`mutable` lambda 不接受 |

捕获超限时编译失败，不降级到运行期。要存更大的状态，用函数指针入口传一个指向它的指针。

## reset 与 is_valid

```cpp
constexpr void reset() noexcept;
constexpr bool is_valid() const noexcept;      // invoke_ != nullptr
constexpr explicit operator bool() const noexcept;
```

`reset()` 解绑，之后调用退化为空回调。负载不清零：目标要求平凡可析构，重新绑定会覆盖。

`is_valid()` 只检查分发指针。函数指针入口传 `nullptr` 函数时保持无效状态，与「没有回调」语义一致。

## operator()

```cpp
R operator()(Args... args) const;
```

空回调被调用时不会跳到地址 0：`R` 为 `void` 时什么也不做，`R` 有返回值时返回 `R{}`（`bool` 就是 `false`）。这让 `SampleService` / `HealthService` 这类"回调必须给结论"的场景可以直接调用，不需要先判空。

`const` 表示调用不修改 `Callback` 自身，const 对象也能调用。

## noexcept 偏特化

可能从中断触发的回调用另一个偏特化：

```cpp
template <class R, class... Args, std::size_t InlineBytes>
class Callback<R(Args...) noexcept, InlineBytes>;
```

两个特化的区别只有三点：

| 项 | `Callback<R(Args...)>` | `Callback<R(Args...) noexcept>` |
|---|---|---|
| `Function` | `R (*)(void *context, Args...)` | `R (*)(void *context, Args...) noexcept` |
| 函数指针入口 | 直接接受 `Function` | 模板 + `static_assert` 拒绝非 `noexcept` 目标 |
| `operator()` | 可能抛异常 | `noexcept`，调用点视为不抛 |

两个特化的函数体不写两遍：公共部分（分发、负载、判空、调用、`reset`）放在 `detail::CallbackImpl<Noexcept, InlineBytes, R(Args...)>` 里，两个公开特化只固定各自不同的那几点。`Noexcept` 决定 `Function` 带不带 `noexcept`、`operator()` 带不带 `noexcept`、可调用对象要不要 `static_assert` 拒绝。

### 目标必须自身声明 noexcept

函数指针入口：

```cpp
template <class F>
Callback(F function, void *context) noexcept
    : Base(static_cast<Function>(function), context)
{
    static_assert(std::is_same_v<F, std::nullptr_t> || std::is_nothrow_invocable_v<F &, void *, Args...>,
                  "可能从中断触发的回调目标必须声明 noexcept");
}
```

可调用对象入口在 `detail::CallbackImpl` 里用同一条约束：

```cpp
static_assert(!Noexcept || std::is_nothrow_invocable_v<const Decayed &, Args...>,
              "可能从中断触发的回调目标必须声明 noexcept");
```

接受：

| 目标 | 结果 |
|---|---|
| 自身声明 `noexcept` 的函数指针 | 接受 |
| `noexcept` 的无捕获 lambda | 接受 |
| `noexcept` 的带捕获 lambda | 接受 |
| `nullptr`，即 `Callback{nullptr, nullptr}` | 接受，等价于空回调 |

拒绝：

| 目标 | 结果 |
|---|---|
| 没有声明 `noexcept` 的目标 | 编译失败，`static_assert` 报错「可能从中断触发的回调目标必须声明 noexcept」 |

机制说明：`noexcept` 函数指针类型只保证「调用点视为不抛」——真抛了会 `std::terminate`，而不是把异常带出中断上下文。C++17 起非 `noexcept` 的函数指针能隐式转换成 `noexcept` 函数指针，所以类型本身拦不住任何东西。真正拦住非 `noexcept` 目标的是 `static_assert`，不是类型转换。

默认构造的空回调不经过这条约束。

### 为什么要有这个特化

异常穿过中断边界在裸机是 HardFault，没有兜底；RTOS 下也会绕过错误钩子。所以「可能从中断触发」这件事必须在类型上表达出来，让漏写 `noexcept` 在编译期就暴露，而不是等上板炸机。

Pal 的 `RXCallback` / `FDRXCallback` / `SPICompletion` / `I2CCompletion` / `EXTICallback` 全部用这个特化，接线范式见 [event_hook.md](event_hook.md)。

## 绑定成员函数

回调体是一行转发时，注册处直接写捕获 `this` 的 lambda：

```cpp
bool subscribe(CANRouter &router, pal::CANId id)
{
    return router.add(id, [this](const pal::CANFrame &frame) { handle(frame); });
}
```

回调体是实质逻辑时，函数体留在成员函数里，注册处的 lambda 只做转发：

```cpp
class BMI088
{
public:
    void attach_drdy(pal::EXTI &exti, pal::Pin pin)
    {
        exti.attach(pin, Edge::Rising, Pull::None,
                    [this](bool in_isr) noexcept { on_accel_drdy(in_isr); });
    }

private:
    void on_accel_drdy(bool in_isr) noexcept;    // 回调体本身
};
```

函数指针入口需要静态跳板，把 `void *` 还原成对象指针：

```cpp
class DJIMotor
{
public:
    bool subscribe(CANRouter &router, pal::CANId id)
    {
        return router.add(id, {&DJIMotor::on_frame, this});
    }

private:
    static void on_frame(void *context, const pal::CANFrame &frame)
    {
        static_cast<DJIMotor *>(context)->handle(frame);
    }

    void handle(const pal::CANFrame &frame);
};
```

跳板只在必须走函数指针入口时使用：它比 lambda 转发多一次间接调用，`void *` 还原错了类型在编译期也发现不了。

## 三种上下文

函数指针入口传什么：

| 传什么 | 适用 | 例子 |
|---|---|---|
| `nullptr` | 无状态的纯函数 | 发送日志、点灯 |
| `this` | 每个对象一份回调 | 电机、IMU |
| 数据指针 | 回调只需要少量状态 | 计数器、统计记录 |

可调用对象入口不需要 `nullptr`：无状态就写无捕获 lambda。

## 寿命

`Callback` 不拥有上下文，也不管理可调用对象里捕获的指针。对象必须在注册期间一直存活，因为中断随时可能回调：

```cpp
Robot::Robot()
{
    // 顺序:先构造 can_，再构造 motor_，最后注册路由
}

// 析构时反过来:先停止并清空注册，再销毁 can_
```

如果对象是静态寿命、运行期间不销毁，这条约束自然满足。

## 中断安全

`Callback` 自身只做一次判空和一次间接调用，可以在中断里执行。目标函数是否安全取决于它做了什么：分配内存、调用非 ISR 版本的 FreeRTOS API、访问未加保护的共享状态，都会破坏这一点。

- 普通特化 `Callback<R(Args...)>` 的 `operator()` 没有加 `noexcept`，是否允许抛出由调用点决定。
- `noexcept` 特化 `Callback<R(Args...) noexcept>` 的 `operator()` 带 `noexcept`：调用点视为不抛，真抛了会 `std::terminate`，而不是把异常带出中断上下文。目标必须自身声明 `noexcept`。

## 示例

函数指针入口：

```cpp
bool sample_imu(void *context, core::TimePoint now)
{
    auto &robot = *static_cast<Robot *>(context);
    return robot.sample_imu(now);
}

sampler.add({"imu", 1ms, 20ms}, {&sample_imu, &robot});
```

可调用对象入口：

```cpp
sampler.add({"imu", 1ms, 20ms},
            [&robot](core::TimePoint now) { return robot.sample_imu(now); });
```

## 尺寸与复制

可平凡复制，赋值就是复制分发指针和整块负载。传参、存入订阅表都按值复制，源对象销毁不影响副本。

可调用对象入口要求目标平凡可析构，所以副本之间不共享所有权，也不需要引用计数。

## 已知限制

- 捕获上限是 `InlineBytes`（默认 16 字节，64 位），超出编译失败
- 可调用对象必须平凡可析构，不能持有 `std::string`、`std::function` 这类有堆资源的成员
- 函数指针入口不检查 context 类型，跳板函数写错无法在编译期发现；可调用对象入口没有这个问题
- 函数指针入口比可调用对象入口多一次间接调用
- `mutable` lambda 不接受，因为 `operator()` 是 const
- 函数指针入口与可调用对象入口的构造函数不是 `constexpr`，能常量求值的只有空回调的两种构造和 `operator=(std::nullptr_t)`
