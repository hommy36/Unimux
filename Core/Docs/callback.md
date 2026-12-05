# callback.hpp

非拥有的回调：一个函数地址加一个上下文指针。不分配内存，不用 lambda 捕获。

```cpp
template <class Signature = void()>
class Callback;
```

签名按函数类型书写，`Args...` 决定调用时传什么，`R` 决定返回什么：

```cpp
Callback<>                            // void()
Callback<void(bool)>                  // void(bool)
Callback<bool(core::TimePoint)>       // bool(core::TimePoint)
Callback<void(const pal::CanFrame &)> // void(const pal::CanFrame &)
```

目标函数的第一个参数固定是 `void *context`，其余参数与签名一致。

## 为什么需要上下文

C 的函数指针只记录要执行哪段代码，不记录数据在哪。中断服务函数尤其明显，`HAL_CAN_RxFifo0MsgCallback(CAN_HandleTypeDef*)` 的签名由 HAL 固定，没有位置放"这帧属于哪个电机"。

`void *context` 把这条信息带进去：注册时存下，调用时原样传回。

## 成员

```cpp
R (*function_)(void *context, Args...){nullptr};
void *context_{nullptr};
```

两个指针。32 位目标上 8 字节，64 位主机上 16 字节。

参数按值传递，大结构体应写成引用，否则每次调用都复制：

```cpp
Callback<void(const CanFrame &)>    // 传引用
Callback<void(CanFrame)>            // 每次调用复制整个帧
```

## 构造函数

```cpp
constexpr Callback();                                     // 空回调
constexpr Callback(Function function, void *context);      // 绑定
```

默认构造得到空回调，两个成员都是 `nullptr`。

`Callback<R(Args...) noexcept>` 偏特化的构造函数是模板 + `static_assert`，见下面的「noexcept 偏特化」一节。

## is_valid 与 operator bool

```cpp
constexpr bool is_valid() const;      // function_ != nullptr
constexpr explicit operator bool() const;
```

只检查函数指针。上下文可以为空，纯函数回调就是这样用的。

## operator()

```cpp
R operator()(Args... args) const;
```

`cb(1, 2)` 执行 `function_(context_, 1, 2)`。

空回调被调用时不会跳到地址 0：`R` 为 `void` 时什么也不做，`R` 有返回值时返回 `R{}`（`bool` 就是 `false`）。这让 `SampleService` / `HealthService` 这类"回调必须给结论"的场景可以直接调用，不需要先判空。

`const` 表示调用不修改 `Callback` 自身，const 对象也能调用。

## noexcept 偏特化

可能从中断触发的回调用另一个偏特化：

```cpp
template <class R, class... Args>
class Callback<R(Args...) noexcept>
{
public:
    using Function = R (*)(void *context, Args...) noexcept;

    constexpr Callback() noexcept = default;
    template <class F>
    constexpr Callback(F function, void *context) noexcept;

    [[nodiscard]] constexpr bool is_valid() const noexcept;
    constexpr explicit operator bool() const noexcept;

    R operator()(Args... args) const noexcept;
};
```

两个特化的区别只有三点：

| 项 | `Callback<R(Args...)>` | `Callback<R(Args...) noexcept>` |
|---|---|---|
| `Function` | `R (*)(void *context, Args...)` | `R (*)(void *context, Args...) noexcept` |
| 构造函数 | `constexpr Callback(Function function, void *context)` | `template <class F> constexpr Callback(F function, void *context)` |
| `operator()` | 可能抛异常 | `noexcept`，调用点视为不抛 |

两个特化的函数体不写两遍：公共部分（两个成员、判空、调用）放在 `detail::CallbackImpl<Noexcept, R, Args...>` 里，两个公开特化只固定各自不同的那几点。`Noexcept` 决定 `Function` 带不带 `noexcept`，也决定 `operator()` 带不带 `noexcept`。

### 目标必须自身声明 noexcept

```cpp
template <class F>
constexpr Callback(F function, void *context) noexcept
{
    static_assert(std::is_same_v<F, std::nullptr_t> || std::is_nothrow_invocable_v<F &, void *, Args...>,
                  "可能从中断触发的回调目标必须声明 noexcept");
}
```

接受：

| 目标 | 结果 |
|---|---|
| 自身声明 `noexcept` 的函数指针 | 接受 |
| `noexcept` 的无捕获 lambda | 接受 |
| `nullptr`，即 `Callback{nullptr, nullptr}` | 接受，等价于空回调 |

拒绝：

| 目标 | 结果 |
|---|---|
| 没有声明 `noexcept` 的目标 | 编译失败，`static_assert` 报错「可能从中断触发的回调目标必须声明 noexcept」 |

机制说明：`noexcept` 函数指针类型只保证「调用点视为不抛」——真抛了会 `std::terminate`，而不是把异常带出中断上下文。C++17 起非 `noexcept` 的函数指针能隐式转换成 `noexcept` 函数指针，所以类型本身拦不住任何东西。真正拦住非 `noexcept` 目标的是构造函数里的 `static_assert`，不是类型转换。

默认构造的空回调不经过这条约束。

### 为什么要有这个特化

异常穿过中断边界在裸机是 HardFault，没有兜底；RTOS 下也会绕过错误钩子。所以「可能从中断触发」这件事必须在类型上表达出来，让漏写 `noexcept` 在编译期就暴露，而不是等上板炸机。

Pal 的 `RxCallback` / `FdRxCallback` / `SpiCompletion` / `I2cCompletion` / `ExtiCallback` 全部用这个特化，接线范式见 [event_hook.md](event_hook.md)。

## 绑定成员函数

成员函数指针带隐含的 `this`，类型是 `void (T::*)(...)`，与 `void (*)(void *, ...)` 不兼容。用静态跳板转换：

```cpp
class DjiMotor
{
public:
    bool subscribe(CanRouter &router, pal::CanId id)
    {
        return router.add(id, {&DjiMotor::on_frame, this});
    }

private:
    static void on_frame(void *context, const pal::CanFrame &frame)
    {
        static_cast<DjiMotor *>(context)->handle(frame);
    }

    void handle(const pal::CanFrame &frame);
};
```

`static_cast` 的目标类型必须与注册时传的指针一致。Callback 只存 `void *`，无法检查，写错就是未定义行为。跳板函数写在对应的类里，两边才能对得上。

## 三种上下文

| 传什么 | 适用 | 例子 |
|---|---|---|
| `nullptr` | 无状态的纯函数 | 发送日志、点灯 |
| `this` | 每个对象一份回调 | 电机、IMU |
| 数据指针 | 回调只需要少量状态 | 计数器、统计记录 |

## 寿命

`Callback` 不拥有上下文。对象必须在注册期间一直存活，因为中断随时可能回调：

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
- `noexcept` 特化 `Callback<R(Args...) noexcept>` 的 `operator()` 带 `noexcept`：调用点视为不抛，真抛了会 `std::terminate`，而不是把异常带出中断上下文。目标必须自身声明 `noexcept`，由构造函数的 `static_assert` 保证。

## 示例

```cpp
bool sample_imu(void *context, core::TimePoint now)
{
    auto &robot = *static_cast<Robot *>(context);
    return robot.sample_imu(now);
}

sampler.add({"imu", 1ms, 20ms}, {&sample_imu, &robot});
```

## 尺寸与复制

可平凡复制，赋值就是复制两个指针。传参、存入订阅表都按值复制，源对象销毁不影响副本。

## 已知限制

- 不能存 lambda 的捕获，状态只能通过 context 传递
- 没有解绑接口，清空只能赋值一个空 `Callback`
- 不检查 context 类型，跳板函数写错无法在编译期发现
