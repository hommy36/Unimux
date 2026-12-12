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
 * @file math.hpp
 * @brief 提供角度归约、限幅、插值、死区与容差等标量工具。
 * @date 2026-12-06
 * @details 算法内部一律用 float 计算,单位类型只在边界换算。
 */
#pragma once
#include "unimux/core/units.hpp"
#include <cmath>
#include <limits>

namespace unimux::algorithm
{
using core::PI;

/// 判断接近零用的阈值,只服务 is_near_zero
inline constexpr float ZERO_TOLERANCE = 1e-6f;

/// 归一化前的最小模长阈值,小于它的输入被视作没有方向,返回 NaN
inline constexpr float NORMALIZE_TOLERANCE = 1e-6f;

/// wrap_pi 在负 pi 边界上的吸附阈值
inline constexpr float ANGLE_TOLERANCE = 1e-6f;

/**
 * @brief 把角度归一化到 (-pi, pi]
 * @param rad 角度,单位弧度
 * @return 归一化后的角度;输入非有限时返回 NaN
 * @note 落在负 pi 边界上的值被吸到正 pi,保证区间左开右闭。
 */
inline float wrap_pi(float rad)
{
    if (!std::isfinite(rad))
    {
        return std::numeric_limits<float>::quiet_NaN();
    }
    if (rad > -PI + ANGLE_TOLERANCE && rad <= PI)
    {
        return rad;
    }
    const float wrapped = std::remainder(rad, 2.0f * PI);    // [-pi, pi]
    return (wrapped <= -PI + ANGLE_TOLERANCE) ? PI : wrapped;
}

/**
 * @brief 求从 from 转到 to 的最短角差
 * @param from 起始角度,单位弧度
 * @param to 目标角度,单位弧度
 * @return 角差,落在 (-pi, pi]
 */
inline float angle_diff(float from, float to)
{
    return wrap_pi(to - from);
}

/**
 * @brief 把值限制到闭区间
 * @param value 原值
 * @param low 下界
 * @param high 上界
 * @return 限制后的值
 */
constexpr float clamp(float value, float low, float high)
{
    return value < low ? low : (value > high ? high : value);
}

/**
 * @brief 线性插值
 * @param a t 为 0 时的值
 * @param b t 为 1 时的值
 * @param t 插值参数
 * @return 插值结果
 * @note 转发标准库实现。
 */
constexpr float lerp(float a, float b, float t)
{
    return std::lerp(a, b, t);
}

/**
 * @brief 由值反算插值参数
 * @param a 区间起点
 * @param b 区间终点
 * @param value 当前值
 * @return value 等于 a 时为 0,等于 b 时为 1;a 与 b 相等时返回 0
 */
constexpr float inverse_lerp(float a, float b, float value)
{
    if (a == b)
    {
        return 0.0f;
    }
    return (value - a) / (b - a);
}

/**
 * @brief 对绝对值小于半宽的值归零
 * @param value 原值
 * @param half_width 死区半宽
 * @return 归零或原值
 * @note 用于消除摇杆与传感器的死区抖动。
 */
constexpr float deadzone(float value, float half_width)
{
    return (value > -half_width && value < half_width) ? 0.0f : value;
}

/**
 * @brief 判断值是否近似零
 * @param value 待判断的值
 * @return true 表示绝对值小于 ZERO_TOLERANCE
 */
constexpr bool is_near_zero(float value)
{
    return value > -ZERO_TOLERANCE && value < ZERO_TOLERANCE;
}
}    // namespace unimux::algorithm
