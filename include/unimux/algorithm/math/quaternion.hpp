/**
================================================================================

          ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
          ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
          ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
          ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
          ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
           ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
last update: 2026-12-06
================================================================================
 * @brief unimux 库文件:include/unimux/algorithm/math/quaternion.hpp
================================================================================
 */
#pragma once
#include "unimux/core/assert.hpp"
#include "unimux/algorithm/math/math.hpp"
#include "unimux/algorithm/math/vec3.hpp"
#include <cmath>
#include <limits>

// 右手系四元数,旋转顺序 Rz(yaw) * Ry(pitch) * Rx(roll)。
namespace unimux::algorithm
{
struct EulerZYX
{
    float yaw_rad{0.0f};
    float pitch_rad{0.0f};
    float roll_rad{0.0f};
};

struct Quaternion
{
    float w{1.0f};
    float x{0.0f};
    float y{0.0f};
    float z{0.0f};

    constexpr Quaternion operator*(const Quaternion &other) const
    {
        return {w * other.w - x * other.x - y * other.y - z * other.z,
                w * other.x + x * other.w + y * other.z - z * other.y,
                w * other.y - x * other.z + y * other.w + z * other.x,
                w * other.z + x * other.y - y * other.x + z * other.w};
    }

    constexpr Quaternion conjugate() const
    {
        return {w, -x, -y, -z};
    }

    constexpr float norm_squared() const
    {
        return w * w + x * x + y * y + z * z;
    }

    // 模长。用 hypot 串联避免平方和溢出。
    float norm() const
    {
        return std::hypot(std::hypot(w, x), std::hypot(y, z));
    }

    // 归一化。先按最大分量缩放,避免平方和溢出或下溢。
    // 模长为零、接近零或含非有限分量时返回各分量为 NaN 的四元数。
    Quaternion normalized() const
    {
        const float NaN = std::numeric_limits<float>::quiet_NaN();
        if (!is_finite())
        {
            return {NaN, NaN, NaN, NaN};
        }
        const float scale = std::fmax(std::fmax(std::fabs(w), std::fabs(x)),
                                      std::fmax(std::fabs(y), std::fabs(z)));
        if (!(scale > NORMALIZE_TOLERANCE))
        {
            return {NaN, NaN, NaN, NaN};
        }
        const Quaternion scaled{w / scale, x / scale, y / scale, z / scale};
        const float length = std::sqrt(scaled.norm_squared());
        return {scaled.w / length, scaled.x / length, scaled.y / length, scaled.z / length};
    }

    // 按单位四元数旋转向量。调用前先归一化。
    Vec3 rotate(Vec3 v) const
    {
        UNIMUX_ASSERT(std::fabs(norm_squared() - 1.0f) < 1e-2f);
        const Vec3 axis{x, y, z};
        const Vec3 twice_cross = axis.cross(v) * 2.0f;
        return v + twice_cross * w + axis.cross(twice_cross);
    }

    bool is_finite() const
    {
        return std::isfinite(w) && std::isfinite(x) && std::isfinite(y) && std::isfinite(z);
    }
};

// Exp(φ):旋转向量到四元数。角度极小时返回单位四元数。
inline Quaternion exp_map(Vec3 phi)
{
    const float angle = phi.length();
    if (angle < 1.0e-8f)
    {
        return Quaternion{};
    }
    const float half = 0.5f * angle;
    const float scale = std::sin(half) / angle;
    return Quaternion{std::cos(half), phi.x * scale, phi.y * scale, phi.z * scale};
}

// 欧拉角转四元数。输入含 NaN 时结果各分量为 NaN。
inline Quaternion euler_to_quat(EulerZYX euler)
{
    const float half_yaw = 0.5f * euler.yaw_rad;
    const float half_pitch = 0.5f * euler.pitch_rad;
    const float half_roll = 0.5f * euler.roll_rad;

    const float cy = std::cos(half_yaw);      // cy = cos(yaw/2)
    const float sy = std::sin(half_yaw);      // sy = sin(yaw/2)
    const float cp = std::cos(half_pitch);    // cp = cos(pitch/2)
    const float sp = std::sin(half_pitch);    // sp = sin(pitch/2)
    const float cr = std::cos(half_roll);     // cr = cos(roll/2)
    const float sr = std::sin(half_roll);     // sr = sin(roll/2)

    Quaternion result;
    result.w = cr * cp * cy + sr * sp * sy;    // w = cos(yaw/2) * cos(pitch/2) * cos(roll/2)
    result.x = sr * cp * cy - cr * sp * sy;    // x = sin(yaw/2) * cos(pitch/2) * sin(roll/2)
    result.y = cr * sp * cy + sr * cp * sy;    // y = cos(yaw/2) * sin(pitch/2) * cos(roll/2)
    result.z = cr * cp * sy - sr * sp * cy;    // z = cos(yaw/2) * cos(pitch/2) * sin(roll/2)
    return result.normalized();
}

// 四元数转欧拉角,内部先归一化。
// pitch 接近 ±pi/2 时存在万向节锁:yaw 与 roll 只以差值出现,此时约定 roll = 0,
// 用剩余的组合角表示 yaw,保证转换前后是同一个旋转。
inline EulerZYX quat_to_euler(Quaternion quaternion)
{
    const Quaternion unit = quaternion.normalized();
    EulerZYX euler;

    const float sin_pitch = clamp(2.0f * (unit.w * unit.y - unit.z * unit.x), -1.0f, 1.0f);
    euler.pitch_rad = std::asin(sin_pitch);

    if (sin_pitch >= 1.0f - 1e-6f)
    {
        // pitch = +pi/2:yaw - roll 是唯一可辨识的组合
        euler.yaw_rad = -2.0f * std::atan2(unit.x, unit.w);
        euler.roll_rad = 0.0f;
        return euler;
    }
    if (sin_pitch <= -1.0f + 1e-6f)
    {
        // pitch = -pi/2:此时组合为 yaw + roll
        euler.yaw_rad = 2.0f * std::atan2(unit.x, unit.w);
        euler.roll_rad = 0.0f;
        return euler;
    }

    // yaw   = atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))
    euler.yaw_rad = std::atan2(2.0f * (unit.w * unit.z + unit.x * unit.y),
                               1.0f - 2.0f * (unit.y * unit.y + unit.z * unit.z));
    // roll  = atan2(2 * (w*x + y*z), 1 - 2 * (x*x + y*y))
    euler.roll_rad = std::atan2(2.0f * (unit.w * unit.x + unit.y * unit.z),
                                1.0f - 2.0f * (unit.x * unit.x + unit.y * unit.y));
    return euler;
}
}    // namespace unimux::algorithm
