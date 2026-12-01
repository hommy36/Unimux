# vec3.hpp

三维向量，三个 `float` 字段，12 字节。

```cpp
struct Vec3 {
    float x{0.0f};
    float y{0.0f};
    float z{0.0f};
};
```

默认构造是零向量。没有构造函数，全部用聚合初始化：`Vec3{1.0f, 0.0f, 0.0f}`。

## 运算符

| 写法 | 结果 |
|---|---|
| `a + b`、`a - b` | 逐分量加减 |
| `-a` | 逐分量取反 |
| `a * s`、`a / s` | 缩放 |
| `a += b`、`a -= b` | 原地修改 |

`operator/` 只拒绝除数恰好为 0，小除数（例如 `1e-8`）正常计算。

没有 `==`：浮点向量做相等比较几乎总是错的，需要比较时用 `length(a - b) < 阈值`。

## dot / cross

```cpp
constexpr float dot(const Vec3 &other) const;
constexpr Vec3 cross(const Vec3 &other) const;
```

`dot` 是点乘，`cross` 是叉乘，符合右手定则：`x.cross(y) == z`。

叉乘结果依赖顺序，`a.cross(b) == -b.cross(a)`。

## length_squared 与 length

```cpp
constexpr float length_squared() const;   // x² + y² + z²
float length() const;                     // hypot(x, y, z)
```

只用比较"哪边更长"时用 `length_squared`，省一次开方。

`length()` 用 `std::hypot`，不会因为平方和溢出而返回 `inf`。`Vec3{1e20f,0,0}.length()` 得到 `1e20`。

反过来，`length_squared()` 在大数值下会溢出，只适合做相对比较，不要拿它判断"是否超过某个绝对值"。

## normalized

```cpp
Vec3 normalized() const;
```

先按最大分量缩放，再求模长归一化，避免平方和溢出或下溢。因此 `1e20` 量级的向量也能正确归一化。

返回 NaN 的情况：

- 任一分量是 NaN 或无穷
- 最大分量的绝对值小于 `NORMALIZE_TOLERANCE`

调用方用 `is_finite()` 判断，或者在数据来源处检查一次。

小于阈值的向量被判为"没有方向"，即使它理论上可以归一化。这是绝对阈值的已知限制，当前所有使用者的量级都在 1 附近。

## is_finite

```cpp
bool is_finite() const;
```

三个分量都是有限值时为真。用于在把向量送进后续计算前做一次检查。

## 示例

```cpp
const Vec3 gravity{0.0f, 0.0f, -9.81f};
const Vec3 up = gravity.normalized();          // {0, 0, -1}

const Vec3 axis = a.cross(b).normalized();
if (!axis.is_finite()) {
    return Status{StatusCode::InvalidArgument, Source::Algorithm};
}
```

## 使用注意

- 向量按值传递，12 字节，不需要引用。
- 不提供 `magnitude`、`norm` 等别名，避免同一件事两种写法。
- 单位不进入类型：`Vec3` 可以表示加速度、力矩或方向，含义靠变量名和命名约定表达。
