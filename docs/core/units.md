# units.hpp

边界接口上的物理量类型，以及它们之间的换算。

## 设计取舍

只在设备反馈、设备命令、模块输出这些接口上使用强类型。算法内部照常用 `float`，进入算法前转换一次。

原因：算法里的表达式每行都要写 `.rpm` 与 `.rad`，噪音大于收益；而接口上把 rpm 当 rad/s 传，数值会差 60 倍或约 57 倍，这类错误靠命名习惯防不住。

禁止给这些类型加隐式 `operator float`。加了以后混用不再报错，强类型失去作用。

## 类型

每个类型只有一个 `float` 字段，字段名与类型名一致，4 字节。

| 类型 | 字段 | 单位 |
|---|---|---|
| `Rad` | `rad` | 弧度 |
| `Deg` | `deg` | 角度 |
| `Radps` | `radps` | 弧度每秒 |
| `Rpm` | `rpm` | 转每分钟 |
| `Ampere` | `ampere` | 安培 |
| `Volt` | `volt` | 伏特 |
| `Nm` | `nm` | 牛米 |
| `Kgfcm` | `kgfcm` | 千克力厘米 |
| `Cel` | `cel` | 摄氏度 |
| `Mps2` | `mps2` | 米每二次方秒 |
| `Gravity` | `gravity` | 以标准重力为单位(1 = 9.80665 m/s²) |

`Mps2` 与 `Gravity` 是同一个量纲的两个单位，不是重复：加速度计量程（±12 g / ±16 g）、
遥测和上位机配置习惯用 g，动力学计算用 m/s²，边界上必须能显式区分——和 `Deg`/`Rad`、
`Rpm`/`Radps`、`Kgfcm`/`Nm` 是同一类关系。

只能显式构造（都是聚合体，没有转换构造）：

```cpp
Rpm target{3000.0f};      // 可以
Rpm wrong = 3000.0f;      // 编译错误：聚合体不接受隐式转换
float raw = target.rpm;   // 取值需要写字段
```

正因为聚合体天然拒绝隐式转换，**不需要额外加 `explicit` 构造**；加了反而要连带补默认构造，没有收益。

## 换算

| 函数 | 签名 | 说明 |
|---|---|---|
| `to_deg` | `Rad → Deg` | 弧度转角度 |
| `to_rad` | `Deg → Rad` | 角度转弧度 |
| `to_rpm` | `Radps → Rpm` | 角速度转转速 |
| `to_radps` | `Rpm → Radps` | 转速转角速度 |
| `to_nm` | `Kgfcm → Nm` | 力矩换算，1 kgf·cm = 0.0980665 N·m |
| `to_kgfcm` | `Nm → Kgfcm` | 反向 |
| `to_mps2` | `Gravity → Mps2` | g 米每秒平方 |
| `to_gravity` | `Mps2 → Gravity` | 反向 |

全部是 `constexpr`，编译期可算，运行时是一次乘法。

## PI

```cpp
inline constexpr float PI = 3.14159265358979323846f;
```

目前放在这里，因为只有换算函数用它。等 Algorithm 建立数学常量模块后再决定是否迁移。

## 示例

设备给的是转速，控制器要角速度：

```cpp
const float w = to_radps(feedback.velocity_rpm).radps;   // 边界转换一次
pid_.update(target_radps - w, dt);                       // 算法内部用 float
```

下发命令时再转回设备单位：

```cpp
motor_.set_speed(to_rpm(Radps{output}));
```

现在的边界实际长这样（`include/unimux/device/actuator/motor/motor.hpp`）：

```cpp
struct MotorFeedback {
    core::Rad position;
    core::Radps velocity;
    core::Ampere current;
    core::Cel temperature;
    core::TimePoint timestamp;
    std::uint32_t version;
    bool is_valid;
};
```

`Module` 与 `Device` 之间用它，`Module` 内部把它转成裸 `float` / `Vec3` 再交给 `Algorithm`——**转换点只有一处**，所以强类型不会向下传染。

## 什么时候不加类型

同一个物理量不会与其它单位混用时，直接用 `float` 更省事。判断标准是"传错单位会不会静默算出错误结果"，会，就加类型。

## 已知限制

- 没有量纲运算，`Radps + Radps` 要写 `a.radps + b.radps`
- 没有比较运算符，需要比较时先取字段
- `Cel` 是摄氏温度，不带华氏或开尔文
