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
 */

/**
 * @namespace unimux::algorithm
 * @brief 纯计算层:输入数值,输出数值。
 * @details 不读时钟、不访问设备、不做内存分配,只依赖 unimux::core。
 *          内部一律用 float 计算,单位类型只在边界换算;
 *          数值失败返回 NaN 而不是错误码,调用方在边界用 is_finite() 检查一次
 *          (轨迹生成例外:返回 PlanStatus,因为一个 NaN 无法区分参数错误与物理上不可行)。
 */
#pragma once
#include "unimux/core/units.hpp"
#include <cmath>
#include <limits>

// 通用数学工具。算法内部一律使用 float,单位类型只在边界换算。
namespace unimux::algorithm
{
using core::PI;

// 判断"接近零"用的阈值,只服务 is_near_zero。
inline constexpr float ZERO_TOLERANCE = 1e-6f;

// 归一化前的最小模长阈值。小于它的输入被视作没有方向,返回 NaN。
inline constexpr float NORMALIZE_TOLERANCE = 1e-6f;

// wrap_pi 在 -pi 边界上的吸附阈值
inline constexpr float ANGLE_TOLERANCE = 1e-6f;

// 归一化到 (-pi, pi]
inline float wrap_pi(float rad)
{
    if (!std::isfinite(rad))
    {
        return std::numeric_limits<float>::quiet_NaN();
    }
    if (rad > -PI && rad <= PI)
    {
        return rad;
    }
    const float wrapped = std::remainder(rad, 2.0f * PI);    // [-pi, pi]
    return (wrapped <= -PI + ANGLE_TOLERANCE) ? PI : wrapped;
}

// 从 from 转到 to 的最短角差,结果在 (-pi, pi]。
inline float angle_diff(float from, float to)
{
    return wrap_pi(to - from);
}

// 限制值在 [low, high] 范围内
constexpr float clamp(float value, float low, float high)
{
    return value < low ? low : (value > high ? high : value);
}

// 线性插值。转发标准实现
constexpr float lerp(float a, float b, float t)
{
    return std::lerp(a, b, t);
}

// 由值反算插值参数:value == a 时得 0,value == b 时得 1。
constexpr float inverse_lerp(float a, float b, float value)
{
    if (a == b)
    {
        return 0.0f;
    }
    return (value - a) / (b - a);
}

// 绝对值小于 half_width 时归零,用于消除摇杆与传感器的死区抖动。
constexpr float deadzone(float value, float half_width)
{
    return (value > -half_width && value < half_width) ? 0.0f : value;
}

// 判断值是否近似零
constexpr bool is_near_zero(float value)
{
    return value > -ZERO_TOLERANCE && value < ZERO_TOLERANCE;
}
}    // namespace unimux::algorithm
