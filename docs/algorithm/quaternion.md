# quaternion.hpp

姿态用四元数表示，欧拉角只用于显示和对外接口。

右手系，旋转顺序 `Rz(yaw) * Ry(pitch) * Rx(roll)`，与旧实现一致。

## Quaternion

```cpp
struct Quaternion {
    float w{1.0f};
    float x{0.0f};
    float y{0.0f};
    float z{0.0f};
};
```

默认构造是单位四元数，表示没有旋转。几何含义为 `w = cos(θ/2)` 与 `(x, y, z) = 轴 × sin(θ/2)`。

## operator*

```cpp
constexpr Quaternion operator*(const Quaternion &other) const;
```

Hamilton 积。`a * b` 表示先做 `b` 的旋转，再做 `a` 的旋转。

乘法不可交换：`a * b` 与 `b * a` 结果不同。姿态链式组合时顺序写错，静态检查查不出来，只能靠约定和测试。

## conjugate

```cpp
constexpr Quaternion conjugate() const;
```

虚部取反。对单位四元数，共轭等于逆旋转，用于把向量转回原坐标系。

## norm_squared 与 norm

```cpp
constexpr float norm_squared() const;   // w² + x² + y² + z²
float norm() const;                     // hypot 串联,不会溢出
```

单位四元数的两个值都应为 1。连续乘法后模长会漂移成 `1.0003` 这类值，所以每个周期归一化一次。

`norm_squared` 在大数值下会溢出，只用于比例判断；`norm()` 用两次 `hypot` 串联，`1e20` 量级也能算对。

## normalized

```cpp
Quaternion normalized() const;
```

先按最大分量缩放再归一化，避免平方和溢出。

返回 NaN 的情况：

- 任一分量为 NaN 或无穷
- 最大分量的绝对值小于 `NORMALIZE_TOLERANCE`

约定与 `Vec3::normalized()` 相同：失败就是 NaN，由调用方检查，不在这一层返回错误码。

## rotate

```cpp
Vec3 rotate(Vec3 v) const;
```

按 `v + 2w(u × v) + 2u × (u × v)` 旋转向量，其中 `u = (x, y, z)`。

**要求单位四元数**。非单位四元数会把向量一起缩放，函数内用断言拦截 `|q|²` 偏离 1 超过 1e-2 的情况。

一次旋转是两次叉乘，不构造 3×3 矩阵。

## is_finite

四个分量都有限时为真。

## EulerZYX

```cpp
struct EulerZYX {
    float yaw_rad{0.0f};
    float pitch_rad{0.0f};
    float roll_rad{0.0f};
};
```

字段顺序与旋转顺序一致：`yaw` 绕 z，`pitch` 绕 y，`roll` 绕 x。

## euler_to_quat

```cpp
inline Quaternion euler_to_quat(EulerZYX euler);
```

用半角公式展开 `Rz * Ry * Rx`，最后归一化。输入含 NaN 时结果各分量也是 NaN，不做兜底。

## quat_to_euler

```cpp
inline EulerZYX quat_to_euler(Quaternion quaternion);
```

内部先归一化，再分三种情况：

| 条件 | 处理 |
|---|---|
| `sin(pitch) > 1 - 1e-6` | `pitch = π/2`，`roll = 0`，`yaw = -2·atan2(x, w)` |
| `sin(pitch) < -1 + 1e-6` | `pitch = -π/2`，`roll = 0`，`yaw = 2·atan2(x, w)` |
| 其他 | 常规公式 |

## 万向节锁

`pitch` 到 ±90° 时，欧拉角不再唯一：只有 `yaw - roll`（正向）或 `yaw + roll`（负向）能被确定。

如果直接套常规公式，`atan2` 的分子分母同时趋于 0，返回 0，于是 `yaw` 和 `roll` 都被抹掉，转换回去就是另一个姿态。

现在的约定是 `roll = 0`，把组合角全部记在 `yaw` 上。代价是过锁点时 `yaw` 会跳变（例如从 40° 变成 51°），好处是姿态保持等价。

因此：**不要对欧拉角做平滑或插值**，尤其是 `pitch` 接近 90° 时。姿态计算全程用四元数，欧拉角只在显示和日志里出现。

## 示例

```cpp
const Quaternion q = euler_to_quat(EulerZYX{0.3f, 0.1f, -0.05f});
const Vec3 body_z = q.rotate(Vec3{0.0f, 0.0f, 1.0f});

const EulerZYX shown = quat_to_euler(q);    // 仅用于显示

const Quaternion unit = q.normalized();
if (!unit.is_finite()) {
    return Status{StatusCode::InvalidArgument, Source::Algorithm};
}
```

## 使用注意

- 四元数按值传递，16 字节。
- 没有 `==`，姿态相同与否应比较 `|dot|`，不是逐分量相等。
- 乘法的参数顺序有物理含义，注释里写清"先做哪个旋转"。
