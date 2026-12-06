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
 * @brief unimux 库文件:include/unimux/algorithm/estimation/observer/mahony.hpp
================================================================================
 */
#pragma once
#include "unimux/algorithm/math/math.hpp"
#include "unimux/algorithm/math/quaternion.hpp"
#include "unimux/algorithm/math/vec3.hpp"
#include "unimux/core/assert.hpp"

#include <cmath>

// Mahony 非线性互补姿态观测器。
// 六轴:重力叉积误差;九轴:再叠加磁力计叉积误差。
// 误差 e = 测量方向 × 预测方向,小角度下等于机体系姿态误差 δθ,
// 比例项直接修正角速度,积分项估计陀螺零偏。
//
// 三个 update 重载对应三种门控结果:只积分、加速度修正、加速度+磁修正。
// 门控判断在调用方,这里只处理拿到的量测。
namespace unimux::algorithm
{
struct MahonyParams
{
    float kp{0.5f};                              // 比例增益,1/s,决定倾斜收敛速度
    float ki{0.05f};                             // 积分增益,1/s²,决定零偏收敛速度;置 0 关闭零偏估计
    Vec3 gravity_direction{0.0f, 0.0f, 1.0f};    // 导航系重力方向
    Vec3 mag_direction{1.0f, 0.0f, 0.0f};        // 导航系磁场方向,含倾角
};

struct Mahony
{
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

    // 只积分陀螺,不做任何修正
    bool update(const Vec3 &gyro_rads, float dt)
    {
        return update_impl(gyro_rads, nullptr, nullptr, dt);
    }

    // 陀螺 + 重力修正
    bool update(const Vec3 &gyro_rads, const Vec3 &accel_mps2, float dt)
    {
        return update_impl(gyro_rads, &accel_mps2, nullptr, dt);
    }

    // 陀螺 + 重力 + 磁力计修正
    bool update(const Vec3 &gyro_rads, const Vec3 &accel_mps2,
                const Vec3 &mag, float dt)
    {
        return update_impl(gyro_rads, &accel_mps2, &mag, dt);
    }

    void reset(Quaternion attitude, Vec3 bias = {})
    {
        const Quaternion unit = attitude.normalized();
        UNIMUX_ASSERT(unit.is_finite());
        UNIMUX_ASSERT(bias.is_finite());
        q_ = unit;
        b_ = bias;
    }

    Quaternion q_;    // 机体系到导航系
    Vec3 b_;          // 陀螺零偏估计,rad/s

private:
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

                // m̂b = q⁻¹ ⊗ m_nav,e += m̂ × m̂b
                const Vec3 mag_body = *mag / mag_norm;
                const Vec3 mag_predicted = q_.conjugate().rotate(mag_direction_);
                error = error + mag_body.cross(mag_predicted);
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

    MahonyParams params_;
    Vec3 gravity_direction_{0.0f, 0.0f, 1.0f};
    Vec3 mag_direction_{1.0f, 0.0f, 0.0f};
};
}    // namespace unimux::algorithm
