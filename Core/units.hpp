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

struct Gravity    // 重力加速度
{
    float gravity{0.0f};
};

struct M2ps    // 米/秒^2
{
    float m2ps{0.0f};
};

struct Cel    // 摄氏度
{
    float cel{0.0f};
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
}    // namespace unimux::core
