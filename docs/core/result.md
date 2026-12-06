# result.hpp

带值返回的错误容器。只关心成败的接口继续返回 `Status`，`Result<T>` 用来同时带回「值」和「失败原因」。

## 为什么这样设计

`Status` 只能表达「成败 + 来源」，带不了值。需要同时返回值和失败原因时，原先有三种变通：`bool f(T& out)`（原因被压成 false，出参在失败时是垃圾值）、`size_t f(...)`（0 既是「没数据」也是「出错」）、哨兵返回值（`add()` 返回 `MAX_XXX` 表示失败）。`Result<T>` 把这些收成一种形状：值在返回值里，原因是 `Status`。

## 接口

```cpp
template <class T> class [[nodiscard]] Result;

constexpr Result() noexcept;
constexpr Result(StatusCode code, Source source = Source::None,
                 std::uint16_t detail = 0) noexcept;  // 失败路径:直接给三元组
constexpr Result(Status status) noexcept;             // 失败路径:传播已有 Status
constexpr Result(T value) noexcept;                   // 成功路径

constexpr bool is_ok() const noexcept;
constexpr explicit operator bool() const noexcept;
constexpr Status status() const noexcept;
constexpr T value_or(T fallback) const noexcept;   // 失败时返回兜底值
constexpr const T &value() const noexcept;         // 失败时断言
constexpr T &value() noexcept;
```

传播宏：

```cpp
UNIMUX_TRY(expr);                  // 失败时从当前函数返回同一个 Status
UNIMUX_TRY_ASSIGN(var, expr);      // 失败时返回 Status，成功时把值赋给 var
```

`UNIMUX_TRY_ASSIGN` 展开是语句序列，只能用在代码块内，不能当表达式。

## 约束与坑

- **失败构造有两个重载**：`return {StatusCode::X, Source::Y}` 走三元组那个，`return some_status` 走 `Status` 那个。两者不能合并：`Result` 不是聚合体，花括号初始化时元素是各自独立的构造函数实参，只带一个 `Status` 形参的构造函数接不住 `{code, source}` 两项。`Status` 自己能用这种写法，是因为它本身是聚合体。
- **平铺存储**，尺寸为 `sizeof(T) + sizeof(Status)`，不用 union / variant。好处是 trivially copyable、零分支；代价是大结构体会变大，这类场景请直接用 `Status` + 调用方缓冲（`ADCPort::read`、`FlashPort::read` 就是这个形状）。
- **值类型必须可默认构造**（`static_assert`）。
- **不支持 `Result<T&>`**：引用成员不可赋值。需要「取指针」语义时用 `Result<T*>`。
- **失败时不要读 `value()`**：会触发断言。不关心失败原因时用 `value_or()`。
- **轮询类接口约定**：「暂时没有数据」返回 `StatusCode::NotReady`，与真实错误（`Overflow`、`PlatformError`、`Timeout`）区分开。这样 `CANRouter::poll` 才能区分「队列空了」和「后端异常」。
- **不要把 `Status` 包成 `Result<Status>`**：只关心成败的接口直接返回 `Status`。
- **业务语义的 bool 不改**：`CANRouter::dispatch`（有没有匹配路由）、`DJIMotor::feed`（这不是我的帧）、`SampleService::SampleFunction`（这一拍没有有效样本）都不是错误。

## 验证方法

`Tests/Core/core_tests.cpp` 覆盖：默认构造、失败构造、值构造、`value_or` 在失败路径、`value()` 的断言、`UNIMUX_TRY` / `UNIMUX_TRY_ASSIGN` 的提前返回、`Result<bool>` 与 `Status` 的区分。
