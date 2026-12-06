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
 * @brief unimux 库文件:include/unimux/algorithm/math/vec3.hpp
================================================================================
 */
#pragma once
#include "unimux/core/assert.hpp"
#include "unimux/algorithm/math/math.hpp"
#include <cmath>
#include <limits>

namespace unimux::algorithm
{
struct Vec3
{
    float x{0.0f};
    float y{0.0f};
    float z{0.0f};

    // 向量加法
    constexpr Vec3 operator+(const Vec3 &other) const
    {
        return {x + other.x, y + other.y, z + other.z};
    }

    // 向量减法
    constexpr Vec3 operator-(const Vec3 &other) const
    {
        return {x - other.x, y - other.y, z - other.z};
    }

    // 向量取反
    constexpr Vec3 operator-() const
    {
        return {-x, -y, -z};
    }

    // 向量缩放
    constexpr Vec3 operator*(float scale) const
    {
        return {x * scale, y * scale, z * scale};
    }

    // 向量除法。只拒绝精确的零,小除数合法。
    constexpr Vec3 operator/(float divisor) const
    {
        UNIMUX_ASSERT(divisor != 0.0f);
        return {x / divisor, y / divisor, z / divisor};
    }

    // 向量自增
    constexpr Vec3 &operator+=(const Vec3 &other)
    {
        x += other.x;
        y += other.y;
        z += other.z;
        return *this;
    }

    // 向量自减
    constexpr Vec3 &operator-=(const Vec3 &other)
    {
        x -= other.x;
        y -= other.y;
        z -= other.z;
        return *this;
    }

    // 向量点乘
    constexpr float dot(const Vec3 &other) const
    {
        return x * other.x + y * other.y + z * other.z;
    }

    // 向量叉乘
    constexpr Vec3 cross(const Vec3 &other) const
    {
        return {y * other.z - z * other.y,
                z * other.x - x * other.z,
                x * other.y - y * other.x};
    }

    // 向量模长平方
    constexpr float length_squared() const
    {
        return dot(*this);
    }

    // 向量模长。hypot 避免平方和溢出,1e20f 也能得到正确结果。
    float length() const
    {
        return std::hypot(x, y, z);
    }

    // 向量归一化。先按最大分量缩放,避免平方和溢出或下溢。
    // 输入为零、接近零或非有限时返回各分量为 NaN 的向量。
    Vec3 normalized() const
    {
        const float NaN = std::numeric_limits<float>::quiet_NaN();
        if (!is_finite())
        {
            return {NaN, NaN, NaN};
        }
        const float scale = std::fmax(std::fmax(std::fabs(x), std::fabs(y)), std::fabs(z));
        if (!(scale > NORMALIZE_TOLERANCE))
        {
            return {NaN, NaN, NaN};
        }
        const Vec3 scaled{x / scale, y / scale, z / scale};
        return scaled / std::sqrt(scaled.length_squared());
    }

    bool is_finite() const
    {
        return std::isfinite(x) && std::isfinite(y) && std::isfinite(z);
    }
};
}    // namespace unimux::algorithm
