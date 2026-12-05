/**
================================================================================

          ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
          ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
          ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
          ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
          ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
           ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
last update: 2026-11-27
================================================================================
 * @brief 提供统一的强类型单位、数学物理常量与相应的换算函数。
================================================================================
 */
#pragma once

// 边界用的强类型物理量：设备反馈、模块命令这类「给人的接口」用它防止单位混用。
// 全部是单 float 的聚合体，零运行时开销：Rad{1.0f} 与 1.0f 生成的代码一样。
// 聚合体天然拒绝隐式转换（f(Rad) 不能传 1.0f），所以不需要额外加 explicit 构造。
// 算法内部（Algorithm 层）继续用裸 float：强类型一旦进到数值计算，要么每层模板化，
// 要么每个函数第一行都写一遍 .rad 取值，收益抵不过噪音。
// 换算函数用于「协议值 → 强类型」的边界，例如 to_rad(Deg{position_deg})。

namespace unimux::core
{
struct Rad    // 弧度
{
    float rad{0.0f};
};

struct Deg    // 角度
{
    float deg{0.0f};
};

struct Radps    // 弧度/秒
{
    float radps{0.0f};
};

struct Rpm    // 转/分钟
{
    float rpm{0.0f};
};

struct Ampere    // 安培
{
    float ampere{0.0f};
};

struct Volt    // 伏特
{
    float volt{0.0f};
};

struct Nm    // 牛米
{
    float nm{0.0f};
};

struct Kgfcm    // 千克力/厘米
{
    float kgfcm{0.0f};
};

struct Cel    // 摄氏度
{
    float cel{0.0f};
};

struct Mps2    // 米/秒^2
{
    float mps2{0.0f};
};

// 以标准重力加速度为单位的加速度(1 = 9.80665 m/s^2)。
// 和 Mps2 是同一个量纲的两个单位,不是重复类型:加速度计量程(±12 g / ±16 g)、
// 遥测和上位机配置习惯用 g,驱动内部算动力学用 m/s^2,边界上要能显式区分。
struct Gravity
{
    float gravity{0.0f};
};

inline constexpr float PI = 3.14159265358979323846f;
inline constexpr float GRAVITY = 9.80665f;

constexpr Deg to_deg(Rad angle)
{
    return {angle.rad * (180.0f / PI)};
}

constexpr Rad to_rad(Deg angle)
{
    return {angle.deg * (PI / 180.0f)};
}

constexpr Rpm to_rpm(Radps speed)
{
    return {speed.radps * (60.0f / (2.0f * PI))};
}

constexpr Radps to_radps(Rpm speed)
{
    return {speed.rpm * (2.0f * PI / 60.0f)};
}

constexpr Nm to_nm(Kgfcm torque)
{
    return {torque.kgfcm * 0.0980665f};
}

constexpr Kgfcm to_kgfcm(Nm torque)
{
    return {torque.nm / 0.0980665f};
}

constexpr Mps2 to_mps2(Gravity accel)
{
    return {accel.gravity * GRAVITY};
}

constexpr Gravity to_gravity(Mps2 accel)
{
    return {accel.mps2 / GRAVITY};
}
}    // namespace unimux::core
