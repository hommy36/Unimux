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
 * @file attitude_eskf.hpp
 * @brief 提供姿态误差状态卡尔曼滤波,6 维误差,Z 零偏可关。
 * @date 2026-12-06
 */
#pragma once

#include "unimux/algorithm/math/math.hpp"
#include "unimux/algorithm/math/matrix.hpp"
#include "unimux/algorithm/math/quaternion.hpp"
#include "unimux/algorithm/math/vec3.hpp"
#include "unimux/core/assert.hpp"

#include <cmath>
#include <cstddef>

// 姿态误差状态 Kalman 滤波器。
// 成员沿用标准记号,注释里给出每一步的公式:
//   q_ 名义姿态   b_ 陀螺零偏   P_ 误差状态协方差
// 误差状态 6 维:姿态误差 3 + 陀螺零偏误差 3。
// is_z_bias_estimated = false 时第 6 维方差恒为 0,Z 零偏只由 set_z_gyro_bias 提供,
// 滤波器退化为 5 维 + 可选磁航向。
namespace unimux::algorithm
{
/**
 * @brief 姿态误差状态滤波器的配置
 * @note 噪声密度与随机游走按连续时间给定,内部会乘 dt 或 sqrt(dt) 离散化。
 */
struct AttitudeESKFParams
{
    float gyro_noise_density{5.0e-4f};           ///< 陀螺噪声密度,单位 (rad/s)/sqrt(Hz)
    float gyro_bias_random_walk{1.0e-5f};        ///< 零偏随机游走,单位 rad/s^2/sqrt(Hz)
    float accel_direction_noise_rad{0.03f};      ///< 归一化重力方向的测量标准差,约 1.72 度
    float mag_heading_noise_rad{0.087f};         ///< 磁航向的测量标准差,约 5 度
    float initial_tilt_std_rad{0.035f};          ///< 初始横滚与俯仰标准差,约 2 度
    float initial_yaw_std_rad{0.02f};            ///< 初始偏航标准差,约 1.15 度
    float initial_gyro_bias_std_rads{0.001f};    ///< 初始零偏标准差,单位 rad/s
    float gravity{9.80665f};                     ///< 当地重力加速度,单位 m/s^2
    Vec3 gravity_direction{0.0f, 0.0f, 1.0f};    ///< 导航系单位重力方向
    Vec3 mag_direction{1.0f, 0.0f, 0.0f};        ///< 导航系磁场水平方向
    bool is_z_bias_estimated{false};             ///< 是否在线估计 Z 零偏;关闭时该维方差恒为 0
};

/**
 * @brief 姿态误差状态 Kalman 滤波器
 * @details 误差状态 6 维:姿态误差 3 加陀螺零偏误差 3。
 *          is_z_bias_estimated 为 false 时第 6 维方差恒为 0,Z 零偏只由 set_z_gyro_bias 提供,
 *          滤波器退化为 5 维加可选磁航向。
 */
struct AttitudeESKF
{
    static constexpr std::size_t ERROR_DIM = 6U;         ///< 误差状态维数:姿态误差 3 加零偏误差 3
    using ErrorVector = Matrix<ERROR_DIM, 1>;            ///< 误差状态向量
    using ErrorMatrix = Matrix<ERROR_DIM, ERROR_DIM>;    ///< 误差状态的方阵,用作协方差与转移矩阵
    using MeasureVector = Matrix<3, 1>;                  ///< 加速度量测向量
    using MeasureMatrix = Matrix<3, 3>;                  ///< 加速度量测的方阵,用作噪声协方差
    using ObservationMatrix = Matrix<3, ERROR_DIM>;      ///< 观测矩阵

    /// 初始姿态与初始零偏;is_z_bias_estimated = false 时 bz 由 set_z_gyro_bias 单独维护。
    AttitudeESKF(const AttitudeESKFParams &params, const Quaternion &initial_attitude,
                 Vec3 initial_gyro_bias = Vec3{})
        : q_{initial_attitude.normalized()},
          b_{initial_gyro_bias},
          params_{params}
    {
        UNIMUX_ASSERT(params_.gyro_noise_density > 0.0f);
        UNIMUX_ASSERT(params_.gyro_bias_random_walk > 0.0f);
        UNIMUX_ASSERT(params_.accel_direction_noise_rad > 0.0f);
        UNIMUX_ASSERT(params_.mag_heading_noise_rad > 0.0f);
        UNIMUX_ASSERT(params_.gravity > 0.0f);
        const float g_len = params_.gravity_direction.length();
        UNIMUX_ASSERT(std::isfinite(g_len) && g_len > 1.0e-6f);
        params_.gravity_direction = params_.gravity_direction * (1.0f / g_len);
        reset_covariance();
    }

    /// 陀螺预测。失败(含 dt 非正或非有限)时姿态、零偏和协方差都不变。
    bool predict(const Vec3 &gyro_rads, float dt)
    {
        if (!std::isfinite(dt) || !(dt > 0.0f) || !gyro_rads.is_finite())
        {
            return false;
        }

        // ω = ωm - b
        const Vec3 w = gyro_rads - b_;

        // q⁻ = q ⊗ Exp(ω dt)
        const Quaternion q_next = (q_ * exp_map(w * dt)).normalized();
        if (!q_next.is_finite())
        {
            return false;
        }

        // P⁻ = Φ P Φᵀ + Q
        const ErrorMatrix Phi = state_transition(w, dt);
        const ErrorMatrix P_next = Phi * P_ * Phi.T() + process_noise(dt);
        if (!P_next.is_finite())
        {
            return false;
        }

        q_ = q_next;
        P_ = symmetrized(P_next);
        return true;
    }

    /// 加速度方向修正。只观测倾斜,不观测绕重力轴的旋转。
    /// 加速度非有限或模长无效时返回 false,状态不变。
    bool correct_accel(const Vec3 &accel_mps2)
    {
        if (!accel_mps2.is_finite())
        {
            return false;
        }

        const float accel_norm = accel_mps2.length();
        if (!(accel_norm > 1.0e-6f))
        {
            return false;
        }

        // â = a / |a|
        const Vec3 a_hat = accel_mps2 * (1.0f / accel_norm);
        // ĝ = q⁻¹ ⊗ g_nav,机体系下的预测重力方向
        const Vec3 g_hat = q_.conjugate().rotate(params_.gravity_direction);

        // y = â - ĝ
        MeasureVector y;
        y(0, 0) = a_hat.x - g_hat.x;
        y(1, 0) = a_hat.y - g_hat.y;
        y(2, 0) = a_hat.z - g_hat.z;

        // H = [ĝ]×,零偏三列全零
        const ObservationMatrix H = observation(g_hat);
        // R = σacc² I
        const MeasureMatrix R =
            MeasureMatrix::I() *
            (params_.accel_direction_noise_rad * params_.accel_direction_noise_rad);

        // S = H P Hᵀ + R
        const MeasureMatrix S = H * P_ * H.T() + R;
        const MeasureMatrix S_inv = S.inverse();
        if (!S_inv.is_finite())
        {
            return false;
        }

        // K = P Hᵀ S⁻¹
        Matrix<ERROR_DIM, 3> K = P_ * H.T() * S_inv;

        // 加速度只能观测倾斜,把姿态增益投影到重力切平面:
        // Kθ ← T Kθ,  T = I - ĝ ĝᵀ
        const Matrix<3, 3> T = tangent_projection(g_hat);
        Matrix<3, 3> K_theta;
        for (std::size_t row = 0; row < 3U; ++row)
        {
            for (std::size_t column = 0; column < 3U; ++column)
            {
                float sum = 0.0f;
                for (std::size_t k = 0; k < 3U; ++k)
                {
                    sum += T(row, k) * K(k, column);
                }
                K_theta(row, column) = sum;
            }
        }
        for (std::size_t row = 0; row < 3U; ++row)
        {
            for (std::size_t column = 0; column < 3U; ++column)
            {
                K(row, column) = K_theta(row, column);
            }
        }

        // δx = K y
        const ErrorVector dx = K * y;
        if (!dx.is_finite())
        {
            return false;
        }

        // δθ = dx[0..2],δb = dx[3..5]
        const Vec3 dtheta{dx(0, 0), dx(1, 0), dx(2, 0)};
        const float dz = params_.is_z_bias_estimated ? dx(5, 0) : 0.0f;

        // q⁺ = q ⊗ Exp(δθ)
        const Quaternion q_next = (q_ * exp_map(dtheta)).normalized();
        // b⁺ = b + δb
        const Vec3 b_next{b_.x + dx(3, 0), b_.y + dx(4, 0), b_.z + dz};
        if (!q_next.is_finite() || !b_next.is_finite())
        {
            return false;
        }

        // P⁺ = (I - K H) P (I - K H)ᵀ + K R Kᵀ    Joseph 形式
        const ErrorMatrix I_KH = ErrorMatrix::I() - K * H;
        ErrorMatrix P_next = I_KH * P_ * I_KH.T() + K * R * K.T();

        // 误差注入后的重置:P⁺ = G P⁺ Gᵀ,  G = I - ½[δθ]×
        const ErrorMatrix G = reset_jacobian(dtheta);
        P_next = G * P_next * G.T();
        if (!P_next.is_finite())
        {
            return false;
        }

        q_ = q_next;
        b_ = b_next;
        P_ = symmetrized(P_next);
        return true;
    }

    /// 磁力计航向修正。只修绕重力轴的航向,不参与倾斜。
    /// 磁向量需在机体系且已做硬磁/软磁校准;干扰门控由调用方负责。
    /// 磁向量非有限或模长无效时返回 false,状态不变。
    bool correct_mag(const Vec3 &mag)
    {
        if (!mag.is_finite())
        {
            return false;
        }

        const float mag_norm = mag.length();
        if (!(mag_norm > 1.0e-6f))
        {
            return false;
        }

        // m_nav = q ⊗ m_body,投影到与 gravity_direction 正交的水平面,
        // 按绕 gravity_direction 右手定则算有符号航向角残差,统一兼容 ENU 与 NED。
        const Vec3 u = params_.gravity_direction;
        const Vec3 m_nav = q_.rotate(mag * (1.0f / mag_norm));
        const Vec3 m_h = m_nav - u * m_nav.dot(u);
        const Vec3 r_h = params_.mag_direction - u * params_.mag_direction.dot(u);
        if (!(m_h.length() > 1.0e-6f) || !(r_h.length() > 1.0e-6f))
        {
            return false;
        }

        // 航向残差 y = signed angle(r_h -> m_h) around u
        const float y = std::atan2(u.dot(r_h.cross(m_h)), r_h.dot(m_h));
        if (!std::isfinite(y))
        {
            return false;
        }

        // H = [-ĝᵀ, 0, 0, 0]:航向残差对 δθ 的雅可比。
        // 绕导航重力轴 u 的微小旋转转到机体系即 ĝ 方向,与 ENU/NED 一致。
        const Vec3 g_hat = q_.conjugate().rotate(u);
        Matrix<1, ERROR_DIM> H;
        H(0, 0) = -g_hat.x;
        H(0, 1) = -g_hat.y;
        H(0, 2) = -g_hat.z;

        // R = σmag²,标量
        const float R = params_.mag_heading_noise_rad * params_.mag_heading_noise_rad;

        // S = H P Hᵀ + R
        float S = R;
        for (std::size_t i = 0; i < ERROR_DIM; ++i)
        {
            for (std::size_t j = 0; j < ERROR_DIM; ++j)
            {
                S += H(0, i) * P_(i, j) * H(0, j);
            }
        }
        if (!(S > 0.0f) || !std::isfinite(S))
        {
            return false;
        }

        // K = P Hᵀ / S
        ErrorVector K;
        for (std::size_t i = 0; i < ERROR_DIM; ++i)
        {
            float sum = 0.0f;
            for (std::size_t j = 0; j < ERROR_DIM; ++j)
            {
                sum += P_(i, j) * H(0, j);
            }
            K(i, 0) = sum / S;
        }
        // 将姿态增益投影到 ĝ 方向,确保存在倾角-偏航互协方差时磁力计也不会污染俯仰和横滚
        const float k_proj = K(0, 0) * g_hat.x + K(1, 0) * g_hat.y + K(2, 0) * g_hat.z;
        K(0, 0) = k_proj * g_hat.x;
        K(1, 0) = k_proj * g_hat.y;
        K(2, 0) = k_proj * g_hat.z;

        // δx = K y
        const ErrorVector dx = K * y;
        if (!dx.is_finite())
        {
            return false;
        }

        const Vec3 dtheta{dx(0, 0), dx(1, 0), dx(2, 0)};
        const float dz = params_.is_z_bias_estimated ? dx(5, 0) : 0.0f;

        // q⁺ = q ⊗ Exp(δθ)
        const Quaternion q_next = (q_ * exp_map(dtheta)).normalized();
        const Vec3 b_next{b_.x + dx(3, 0), b_.y + dx(4, 0), b_.z + dz};
        if (!q_next.is_finite() || !b_next.is_finite())
        {
            return false;
        }

        // P⁺ = (I - K H) P (I - K H)ᵀ + K R Kᵀ
        const ErrorMatrix I_KH = ErrorMatrix::I() - K * H;
        ErrorMatrix P_next = I_KH * P_ * I_KH.T() + K * K.T() * R;

        // P⁺ = G P⁺ Gᵀ,  G = I - ½[δθ]×
        const ErrorMatrix G = reset_jacobian(dtheta);
        P_next = G * P_next * G.T();
        if (!P_next.is_finite())
        {
            return false;
        }

        q_ = q_next;
        b_ = b_next;
        P_ = symmetrized(P_next);
        return true;
    }

    /// 同步外部 ZARU 或标定得到的 Z 轴零偏。
    /// is_z_bias_estimated = true 时作为初值,之后会被磁航向修正。
    void set_z_gyro_bias(float bias_rads)
    {
        UNIMUX_ASSERT(std::isfinite(bias_rads));
        b_.z = bias_rads;
    }

    /**
     * @brief 按配置的初始标准差重建协方差
     * @note 关闭 Z 零偏估计时第 6 维对角元置 0,不让它获得方差。
     */
    void reset_covariance()
    {
        // P₀ = diag(σtilt², σtilt², σyaw², σbg², σbg², σbg²)
        P_ = ErrorMatrix{};
        const float tilt = params_.initial_tilt_std_rad * params_.initial_tilt_std_rad;
        const float yaw = params_.initial_yaw_std_rad * params_.initial_yaw_std_rad;
        const float bias =
            params_.initial_gyro_bias_std_rads * params_.initial_gyro_bias_std_rads;
        P_(0, 0) = tilt;
        P_(1, 1) = tilt;
        P_(2, 2) = yaw;
        P_(3, 3) = bias;
        P_(4, 4) = bias;
        P_(5, 5) = params_.is_z_bias_estimated ? bias : 0.0f;
    }

    Quaternion q_;     ///< 名义姿态,机体系到导航系
    Vec3 b_;           ///< 陀螺零偏,单位 rad/s
    ErrorMatrix P_;    ///< 误差状态协方差

private:
    static Matrix<3, 3> skew(Vec3 vector)
    {
        return Matrix<3, 3>{{0.0f, -vector.z, vector.y,
                             vector.z, 0.0f, -vector.x,
                             -vector.y, vector.x, 0.0f}};
    }

    // Φ = [[I - [ω]× dt, -dt I], [0, I]]
    ErrorMatrix state_transition(Vec3 w, float dt) const
    {
        ErrorMatrix Phi = ErrorMatrix::I();
        const Matrix<3, 3> W = skew(w);
        for (std::size_t row = 0; row < 3U; ++row)
        {
            for (std::size_t column = 0; column < 3U; ++column)
            {
                Phi(row, column) -= W(row, column) * dt;
            }
        }
        Phi(0, 3) = -dt;
        Phi(1, 4) = -dt;
        Phi(2, 5) = -dt;
        return Phi;
    }

    // Q = diag(σg² dt ×3, σb² dt ×3)
    // is_z_bias_estimated = false 时最后一维保持 0,不让 bz 获得方差
    ErrorMatrix process_noise(float dt) const
    {
        ErrorMatrix Q;
        const float gyro_variance =
            params_.gyro_noise_density * params_.gyro_noise_density * dt;
        const float bias_variance =
            params_.gyro_bias_random_walk * params_.gyro_bias_random_walk * dt;
        for (std::size_t axis = 0; axis < 3U; ++axis)
        {
            Q(axis, axis) = gyro_variance;
        }
        for (std::size_t axis = 3U; axis < ERROR_DIM; ++axis)
        {
            Q(axis, axis) = bias_variance;
        }
        if (!params_.is_z_bias_estimated)
        {
            Q(5, 5) = 0.0f;
        }
        return Q;
    }

    // H = [[0, -ĝz, ĝy], [ĝz, 0, -ĝx], [-ĝy, ĝx, 0]],后三列(零偏)为零
    static ObservationMatrix observation(Vec3 g_hat)
    {
        ObservationMatrix H;
        H(0, 1) = -g_hat.z;
        H(0, 2) = g_hat.y;
        H(1, 0) = g_hat.z;
        H(1, 2) = -g_hat.x;
        H(2, 0) = -g_hat.y;
        H(2, 1) = g_hat.x;
        return H;
    }

    // T = I - ĝ ĝᵀ
    static Matrix<3, 3> tangent_projection(Vec3 g_hat)
    {
        const float components[3] = {g_hat.x, g_hat.y, g_hat.z};
        Matrix<3, 3> T = Matrix<3, 3>::I();
        for (std::size_t row = 0; row < 3U; ++row)
        {
            for (std::size_t column = 0; column < 3U; ++column)
            {
                T(row, column) -= components[row] * components[column];
            }
        }
        return T;
    }

    // G = I - ½[δθ]×
    static ErrorMatrix reset_jacobian(Vec3 dtheta)
    {
        ErrorMatrix G = ErrorMatrix::I();
        const Matrix<3, 3> dTheta = skew(dtheta);
        for (std::size_t row = 0; row < 3U; ++row)
        {
            for (std::size_t column = 0; column < 3U; ++column)
            {
                G(row, column) -= 0.5f * dTheta(row, column);
            }
        }
        return G;
    }

    static ErrorMatrix symmetrized(const ErrorMatrix &matrix)
    {
        return (matrix + matrix.transposed()) * 0.5f;
    }

    AttitudeESKFParams params_;
};
}    // namespace unimux::algorithm
