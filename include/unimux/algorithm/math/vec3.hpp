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
 * @file vec3.hpp
 * @brief 提供三维向量运算。
 * @date 2026-12-06
 * @details 分量用裸 float,不做单位区分:调用方在边界完成单位换算。
 *          模长与归一化都做了溢出保护,极大或极小的输入也能得到正确结果。
 */
#pragma once
#include "unimux/core/assert.hpp"
#include "unimux/algorithm/math/math.hpp"
#include <cmath>
#include <limits>

namespace unimux::algorithm
{
/**
 * @brief 三维向量
 */
struct Vec3
{
    float x{0.0f};    ///< x 分量
    float y{0.0f};    ///< y 分量
    float z{0.0f};    ///< z 分量

    /**
     * @brief 向量加法
     * @param other 另一个向量
     * @return 逐分量相加的结果
     */
    constexpr Vec3 operator+(const Vec3 &other) const
    {
        return {x + other.x, y + other.y, z + other.z};
    }

    /**
     * @brief 向量减法
     * @param other 另一个向量
     * @return 逐分量相减的结果
     */
    constexpr Vec3 operator-(const Vec3 &other) const
    {
        return {x - other.x, y - other.y, z - other.z};
    }

    /**
     * @brief 向量取反
     * @return 三个分量都取相反数的结果
     */
    constexpr Vec3 operator-() const
    {
        return {-x, -y, -z};
    }

    /**
     * @brief 向量缩放
     * @param scale 缩放系数
     * @return 缩放后的向量
     */
    constexpr Vec3 operator*(float scale) const
    {
        return {x * scale, y * scale, z * scale};
    }

    /**
     * @brief 向量除法
     * @param divisor 除数
     * @return 逐分量相除的结果
     * @note 只拒绝精确的零,小除数合法。
     */
    constexpr Vec3 operator/(float divisor) const
    {
        UNIMUX_ASSERT(divisor != 0.0f);
        return {x / divisor, y / divisor, z / divisor};
    }

    /**
     * @brief 就地累加
     * @param other 另一个向量
     * @return 自身的引用
     */
    constexpr Vec3 &operator+=(const Vec3 &other)
    {
        x += other.x;
        y += other.y;
        z += other.z;
        return *this;
    }

    /**
     * @brief 就地累减
     * @param other 另一个向量
     * @return 自身的引用
     */
    constexpr Vec3 &operator-=(const Vec3 &other)
    {
        x -= other.x;
        y -= other.y;
        z -= other.z;
        return *this;
    }

    /**
     * @brief 点乘
     * @param other 另一个向量
     * @return 内积
     */
    constexpr float dot(const Vec3 &other) const
    {
        return x * other.x + y * other.y + z * other.z;
    }

    /**
     * @brief 叉乘
     * @param other 另一个向量
     * @return 叉积向量
     */
    constexpr Vec3 cross(const Vec3 &other) const
    {
        return {y * other.z - z * other.y,
                z * other.x - x * other.z,
                x * other.y - y * other.x};
    }

    /**
     * @brief 模长平方
     * @return 各分量平方和
     */
    constexpr float length_squared() const
    {
        return dot(*this);
    }

    /**
     * @brief 模长
     * @return 欧几里得范数
     * @note 用 hypot 避免平方和溢出,分量到 1e20 也能得到正确结果。
     */
    float length() const
    {
        return std::hypot(x, y, z);
    }

    /**
     * @brief 归一化
     * @return 单位向量;输入为零、接近零或非有限时各分量为 NaN
     * @note 先按最大分量缩放,避免平方和溢出或下溢。
     */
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

    /**
     * @brief 判断三个分量是否都是有限值
     * @return true 表示有限
     */
    bool is_finite() const
    {
        return std::isfinite(x) && std::isfinite(y) && std::isfinite(z);
    }
};
}    // namespace unimux::algorithm
