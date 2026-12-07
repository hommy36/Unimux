// ================================================================================
//
//           ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
//           ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
//           ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
//           ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
//           ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
//            ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
//
// ================================================================================

/**
 * @file units.hpp
 * @brief 提供统一的强类型单位、数学物理常量与相应的换算函数。
 * @date 2026-11-27
 * @details 边界用的强类型物理量：设备反馈、模块命令这类「给人的接口」用它防止单位混用。
 *          全部是单 float 的聚合体，零运行时开销：Rad{1.0f} 与 1.0f 生成的代码一样。
 *          聚合体天然拒绝隐式转换（f(Rad) 不能传 1.0f），所以不需要额外加 explicit 构造。
 *          算法内部（Algorithm 层）继续用裸 float：强类型一旦进到数值计算，要么每层模板化，
 *          要么每个函数第一行都写一遍 .rad 取值，收益抵不过噪音。
 *          换算函数用于「协议值 → 强类型」的边界，例如 to_rad(Deg{position_deg})。
 */
#pragma once

namespace unimux::core
{
/// 弧度
struct Rad
{
    float rad{0.0f};   ///< 弧度值
};

/// 角度
struct Deg
{
    float deg{0.0f};   ///< 角度值
};

/// 弧度/秒
struct Radps
{
    float radps{0.0f};   ///< 弧度每秒值
};

/// 转/分钟
struct Rpm
{
    float rpm{0.0f};   ///< 转每分钟值
};

/// 安培
struct Ampere
{
    float ampere{0.0f};   ///< 安培值
};

/// 伏特
struct Volt
{
    float volt{0.0f};   ///< 伏特值
};

/// 牛米
struct Nm
{
    float nm{0.0f};   ///< 牛米值
};

/// 千克力/厘米
struct Kgfcm
{
    float kgfcm{0.0f};   ///< 千克力厘米值
};

/// 摄氏度
struct Cel
{
    float cel{0.0f};   ///< 摄氏度值
};

/// 米/秒^2
struct Mps2
{
    float mps2{0.0f};   ///< 米每二次方秒值
};

/// 重力加速度 (g) 1g = 9.80665 m/s^2
struct Gravity
{
    float gravity{0.0f};   ///< 重力加速度值
};

/// 微特斯拉 (μT)
struct uT
{
    float ut{0.0f};   ///< 微特斯拉值
};

inline constexpr float PI = 3.14159265358979323846f;   ///< 圆周率
inline constexpr float GRAVITY = 9.80665f;              ///< 标准重力加速度，单位 m/s^2

/**
 * @brief 弧度转角度
 * @param angle 弧度值
 * @return 角度值
 */
constexpr Deg to_deg(Rad angle)
{
    return {angle.rad * (180.0f / PI)};
}

/**
 * @brief 角度转弧度
 * @param angle 角度值
 * @return 弧度值
 */
constexpr Rad to_rad(Deg angle)
{
    return {angle.deg * (PI / 180.0f)};
}

/**
 * @brief 弧度每秒转转每分钟
 * @param speed 弧度每秒值
 * @return 转每分钟值
 */
constexpr Rpm to_rpm(Radps speed)
{
    return {speed.radps * (60.0f / (2.0f * PI))};
}

/**
 * @brief 转每分钟转弧度每秒
 * @param speed 转每分钟值
 * @return 弧度每秒值
 */
constexpr Radps to_radps(Rpm speed)
{
    return {speed.rpm * (2.0f * PI / 60.0f)};
}

/**
 * @brief 千克力厘米转牛米
 * @param torque 千克力厘米值
 * @return 牛米值
 */
constexpr Nm to_nm(Kgfcm torque)
{
    return {torque.kgfcm * 0.0980665f};
}

/**
 * @brief 牛米转千克力厘米
 * @param torque 牛米值
 * @return 千克力厘米值
 */
constexpr Kgfcm to_kgfcm(Nm torque)
{
    return {torque.nm / 0.0980665f};
}

/**
 * @brief 重力加速度转米每二次方秒
 * @param accel 重力加速度值
 * @return 米每二次方秒值
 */
constexpr Mps2 to_mps2(Gravity accel)
{
    return {accel.gravity * GRAVITY};
}

/**
 * @brief 米每二次方秒转重力加速度
 * @param accel 米每二次方秒值
 * @return 重力加速度值
 */
constexpr Gravity to_gravity(Mps2 accel)
{
    return {accel.mps2 / GRAVITY};
}
}    // namespace unimux::core
