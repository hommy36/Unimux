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
 * @file mahony.hpp
 * @brief 提供 Mahony 非线性互补姿态观测器。
 * @date 2026-12-06
 * @details 六轴用重力叉积误差,九轴再叠加磁力计叉积误差。误差等于测量方向叉乘预测方向,
 *          小角度下等于机体系姿态误差,比例项直接修正角速度,积分项估计陀螺零偏。
 * @note 三个 update 重载对应三种门控结果:只积分、加速度修正、加速度加磁修正。
 *       门控判断在调用方,这里只处理拿到的量测。
 */
#pragma once
#include "unimux/algorithm/math/math.hpp"
#include "unimux/algorithm/math/quaternion.hpp"
#include "unimux/algorithm/math/vec3.hpp"
#include "unimux/core/assert.hpp"

#include <cmath>

namespace unimux::algorithm
{
/**
 * @brief Mahony 观测器的配置
 */
struct MahonyParams
{
    float kp{0.5f};                              ///< 比例增益,单位 1/s,决定倾斜收敛速度
    float ki{0.05f};                             ///< 积分增益,单位 1/s²,决定零偏收敛速度;置 0 关闭零偏估计
    Vec3 gravity_direction{0.0f, 0.0f, 1.0f};    ///< 导航系重力方向
    Vec3 mag_direction{1.0f, 0.0f, 0.0f};        ///< 导航系磁场方向,含倾角
};

/**
 * @brief Mahony 姿态观测器
 */
struct Mahony
{
    /**
     * @brief 用配置、初始姿态与初始零偏构造
     * @param params 配置
     * @param initial_attitude 初始姿态,内部会归一化
     * @param initial_bias 初始陀螺零偏
     */
    Mahony(const MahonyParams &params = {},
           Quaternion initial_attitude = {},
           Vec3 initial_bias = {})
        : params_{params}
    {
        UNIMUX_ASSERT(std::isfinite(params_.kp) && params_.kp >= 0.0f);
        UNIMUX_ASSERT(std::isfinite(params_.ki) && params_.ki >= 0.0f);

        gravity_direction_ = params_.gravity_direction.normalized();
        mag_direction_ = params_.mag_direction.normalized();
        UNIMUX_ASSERT(gravity_direction_.is_finite());
        UNIMUX_ASSERT(mag_direction_.is_finite());

        reset(initial_attitude, initial_bias);
    }

    /**
     * @brief 只积分陀螺,不做任何修正
     * @param gyro_rads 机体系角速度,单位 rad/s
     * @param dt 步长
     * @return true 表示已更新;输入非法时返回 false 且姿态不变
     */
    bool update(const Vec3 &gyro_rads, float dt)
    {
        return update_impl(gyro_rads, nullptr, nullptr, dt);
    }

    /**
     * @brief 陀螺加重力修正
     * @param gyro_rads 机体系角速度,单位 rad/s
     * @param accel_mps2 机体系加速度,单位 m/s²
     * @param dt 步长
     * @return true 表示已更新;输入非法或加速度模长过小时返回 false
     */
    bool update(const Vec3 &gyro_rads, const Vec3 &accel_mps2, float dt)
    {
        return update_impl(gyro_rads, &accel_mps2, nullptr, dt);
    }

    /**
     * @brief 陀螺加重力加磁力计修正
     * @param gyro_rads 机体系角速度,单位 rad/s
     * @param accel_mps2 机体系加速度,单位 m/s²
     * @param mag 机体系磁场,任意单位,内部只取方向
     * @param dt 步长
     * @return true 表示已更新;输入非法或任一量测模长过小时返回 false
     */
    bool update(const Vec3 &gyro_rads, const Vec3 &accel_mps2,
                const Vec3 &mag, float dt)
    {
        return update_impl(gyro_rads, &accel_mps2, &mag, dt);
    }

    /**
     * @brief 重置姿态与零偏
     * @param attitude 新姿态,内部会归一化
     * @param bias 新零偏
     */
    void reset(Quaternion attitude, Vec3 bias = {})
    {
        const Quaternion unit = attitude.normalized();
        UNIMUX_ASSERT(unit.is_finite());
        UNIMUX_ASSERT(bias.is_finite());
        q_ = unit;
        b_ = bias;
    }

    Quaternion q_;    ///< 机体系到导航系的姿态
    Vec3 b_;          ///< 陀螺零偏估计,单位 rad/s

private:
    /**
     * @brief 三个重载共用的更新实现
     * @param gyro_rads 角速度
     * @param accel_mps2 加速度,可为空表示不做重力修正
     * @param mag 磁场,可为空表示不做磁修正
     * @param dt 步长
     * @return true 表示已更新
     * @note dt 非有限或非正时这一拍不更新姿态,返回 false 由调用方处理。
     */
    bool update_impl(const Vec3 &gyro_rads, const Vec3 *accel_mps2,
                     const Vec3 *mag, float dt)
    {
        // dt 非法(非有限或非正)时这一拍不更新姿态,返回 false 由调用方处理。
        if (!(std::isfinite(dt) && dt > 0.0f))
        {
            return false;
        }

        if (!gyro_rads.is_finite())
        {
            return false;
        }
        if (accel_mps2 != nullptr && !accel_mps2->is_finite())
        {
            return false;
        }
        if (mag != nullptr && !mag->is_finite())
        {
            return false;
        }

        // ω = ωm - b
        Vec3 omega = gyro_rads - b_;
        Vec3 bias_next = b_;

        if (accel_mps2 != nullptr)
        {
            const float accel_norm = accel_mps2->length();
            if (!(accel_norm > 1.0e-6f))
            {
                return false;
            }

            // â = a / |a|,ĝb = q⁻¹ ⊗ g_nav
            const Vec3 accel = *accel_mps2 / accel_norm;
            const Vec3 gravity_body = q_.conjugate().rotate(gravity_direction_);

            // e = â × ĝb
            Vec3 error = accel.cross(gravity_body);

            if (mag != nullptr)
            {
                const float mag_norm = mag->length();
                if (!(mag_norm > 1.0e-6f))
                {
                    return false;
                }

                // 将磁向量投影到与 gravity_direction_ 正交的水平面,只修正绕重力轴的航向,
                // 避免地磁倾角或垂直磁场干扰污染横滚/俯仰角。
                const Vec3 mag_nav = q_.rotate(*mag / mag_norm);
                const Vec3 m_h = mag_nav - gravity_direction_ * mag_nav.dot(gravity_direction_);
                const Vec3 r_h =
                    mag_direction_ - gravity_direction_ * mag_direction_.dot(gravity_direction_);
                const float m_h_len = m_h.length();
                const float r_h_len = r_h.length();
                if (m_h_len > 1.0e-6f && r_h_len > 1.0e-6f)
                {
                    const Vec3 m_h_unit = m_h / m_h_len;
                    const Vec3 r_h_unit = r_h / r_h_len;
                    const float yaw_sin = gravity_direction_.dot(m_h_unit.cross(r_h_unit));
                    error = error + gravity_body * yaw_sin;
                }
            }

            // ω = ωm - b + kp·e
            omega = omega + error * params_.kp;

            // ḃ = -ki·e
            bias_next = bias_next - error * (params_.ki * dt);
        }

        // q⁺ = normalize(q ⊗ Exp(ω·dt))
        const Quaternion q_next = (q_ * exp_map(omega * dt)).normalized();
        if (!q_next.is_finite() || !bias_next.is_finite())
        {
            return false;
        }

        q_ = q_next;
        b_ = bias_next;
        return true;
    }

    MahonyParams params_;                              ///< 配置副本
    Vec3 gravity_direction_{0.0f, 0.0f, 1.0f};         ///< 归一化后的导航系重力方向
    Vec3 mag_direction_{1.0f, 0.0f, 0.0f};             ///< 归一化后的导航系磁场方向
};
}    // namespace unimux::algorithm
