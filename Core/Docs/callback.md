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
Callback<void(const csp::CanFrame &)> // void(const csp::CanFrame &)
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

## 绑定成员函数

成员函数指针带隐含的 `this`，类型是 `void (T::*)(...)`，与 `void (*)(void *, ...)` 不兼容。用静态跳板转换：

```cpp
class DjiMotor
{
public:
    bool subscribe(CanRouter &router, csp::CanId id)
    {
        return router.add(id, {&DjiMotor::on_frame, this});
    }

private:
    static void on_frame(void *context, const csp::CanFrame &frame)
    {
        static_cast<DjiMotor *>(context)->handle(frame);
    }

    void handle(const csp::CanFrame &frame);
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

`Callback` 自身只做一次判空和一次间接调用，可以在中断里执行。目标函数是否安全取决于它做了什么：分配内存、调用非 ISR 版本的 FreeRTOS API、访问未加保护的共享状态，都会破坏这一点。`operator()` 没有加 `noexcept`，是否允许抛出由调用点决定。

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
