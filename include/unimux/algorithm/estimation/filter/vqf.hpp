// SPDX-FileCopyrightText: 2021 Daniel Laidig <laidig@control.tu-berlin.de>
//
// SPDX-License-Identifier: MIT
//
// 移植自 VQF 2.1.2:https://github.com/dlaidig/vqf (vqf/cpp/vqf.hpp + vqf.cpp)
// 算法与常量保持上游一致;本库改动:
//   1) 合并为单头文件,去掉离线/调试接口(updateBatch、getState/setState、getCoeffs/getParams 等)
//   2) 采样率构造时固定,update_* 不再带 dt
//   3) vqf_real_t 固定为 float;Butterworth 低通的系数与状态仍用 double
//   4) 输入非有限时返回 false 且不改状态
//   5) assert 换成 UNIMUX_ASSERT,只用于构造参数
// 许可原文见 Algorithm/VQF_LICENSE_MIT.txt。

/**
 * @file vqf.hpp
 * @brief 提供 VQF 姿态滤波器:同时维护 6D 与 9D 两套姿态。
 * @date 2026-12-06
 * @details 内部包含静止检测、静止与运动两种陀螺零偏估计、磁干扰检测与拒绝。
 *          状态机与上游一致:gyrQuat 是陀螺积分四元数,accQuat 是倾角修正四元数,
 *          delta 是磁航向差;6D 姿态为 accQuat 与 gyrQuat 之积,9D 再绕 z 轴转 delta。
 * @note 本文件移植自 VQF 2.1.2,算法与常量保持上游一致,改动见文件头的移植说明。
 */
#pragma once

#include "unimux/algorithm/math/math.hpp"
#include "unimux/algorithm/math/quaternion.hpp"
#include "unimux/algorithm/math/vec3.hpp"
#include "unimux/core/assert.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>

// VQF:Versatile Quaternion-based Filter,IMU 姿态估计。
// 同时维护 6D(陀螺+加速度)和 9D(再叠加磁力计)两套姿态,
// 内部包含静止检测、静止/运动陀螺零偏估计、磁干扰检测与拒绝。
//
// 状态机与上游一致:
//   gyrQuat  陀螺积分四元数(随体坐标系)
//   accQuat  倾角修正四元数
//   delta    磁航向差
// 6D = accQuat ⊗ gyrQuat,9D = 绕 z 再转 delta。
namespace unimux::algorithm
{
// 上游的浮点数据类型别名。本库固定单精度。
using vqf_real_t = float;

// 上游 VQFParams。字段名与官方保持一致,便于逐项对照。
struct VQFParams
{
    float tauAcc{3.0f};    // 加速度低通时间常数,s
    float tauMag{9.0f};    // 磁航向修正时间常数,s

#ifndef VQF_NO_MOTION_BIAS_ESTIMATION
    bool motionBiasEstEnabled{true};    // 运动阶段零偏估计
#endif
    bool restBiasEstEnabled{true};         // 静止检测与静止阶段零偏估计
    bool magDistRejectionEnabled{true};    // 磁干扰检测与拒绝

    float biasSigmaInit{0.5f};           // 初始零偏标准差,°/s
    float biasForgettingTime{100.0f};    // 零偏方差增长时间,s
    float biasClip{2.0f};                // 零偏估计与量测残差限幅,°/s
#ifndef VQF_NO_MOTION_BIAS_ESTIMATION
    float biasSigmaMotion{0.1f};                    // 运动零偏收敛标准差,°/s
    float biasVerticalForgettingFactor{0.0001f};    // 不可观竖直方向遗忘因子
#endif
    float biasSigmaRest{0.03f};    // 静止零偏收敛标准差,°/s

    float restMinT{1.5f};         // 静止判定所需持续时间,s
    float restFilterTau{0.5f};    // 静止检测低通时间常数,s
    float restThGyr{2.0f};        // 静止角速度偏差阈值,°/s
    float restThAcc{0.5f};        // 静止加速度偏差阈值,m/s²

    float magCurrentTau{0.05f};           // 当前磁模长/倾角低通时间常数,s;<=0 关闭
    float magRefTau{20.0f};               // 磁参考调整时间常数,s
    float magNormTh{0.1f};                // 磁模长相对阈值
    float magDipTh{10.0f};                // 磁倾角阈值,°
    float magNewTime{20.0f};              // 接受新磁场所需时间,s
    float magNewFirstTime{5.0f};          // 首次建立参考所需时间,s
    float magNewMinGyr{20.0f};            // 计入新磁场时间的最小角速度,°/s
    float magMinUndisturbedTime{0.5f};    // 恢复无干扰所需时间,s
    float magMaxRejectionTime{60.0f};     // 完全拒绝磁修正的最长时间,s
    float magRejectionFactor{2.0f};       // 长时间干扰下的修正减速倍数
};

// 上游 VQFState。数组布局与含义保持原样。
struct VQFState
{
    float gyrQuat[4];    // 角速度捷联积分四元数
    float accQuat[4];    // 倾角修正四元数
    float delta;         // 磁航向差,rad
    bool restDetected;
    bool magDistDetected;

    float lastAccLp[3];              // 惯性系下低通后的加速度
    double accLpState[3 * 2];        // 加速度低通滤波器状态
    float lastAccCorrAngularRate;    // 上一拍倾角修正角速率,rad/s

    float kMagInit;                  // 初始快速收敛增益
    float lastMagDisAngle;           // 上一拍航向偏差,rad
    float lastMagCorrAngularRate;    // 上一拍航向修正角速率,rad/s

    float bias[3];    // 陀螺零偏估计,rad/s
#ifndef VQF_NO_MOTION_BIAS_ESTIMATION
    float biasP[9];    // 零偏协方差,行主序,单位 (0.01 °/s)²
#else
    float biasP;
#endif

#ifndef VQF_NO_MOTION_BIAS_ESTIMATION
    double motionBiasEstRLpState[9 * 2];       // 旋转矩阵低通状态
    double motionBiasEstBiasLpState[2 * 2];    // R·b̂ 低通状态
#endif

    float restLastSquaredDeviations[2];    // 静止检测的陀螺/加速度平方偏差
    float restT;                           // 连续满足阈值的时间,s
    float restLastGyrLp[3];                // 静止检测陀螺参考
    double restGyrLpState[3 * 2];
    float restLastAccLp[3];    // 静止检测加速度参考
    double restAccLpState[3 * 2];

    float magRefNorm;          // 已接受磁场的模长;-1 表示尚未建立
    float magRefDip;           // 已接受磁场的倾角,rad
    float magUndisturbedT;     // 连续无干扰时间,s
    float magRejectT;          // 已拒绝时间,s
    float magCandidateNorm;    // 候选磁场模长
    float magCandidateDip;     // 候选磁场倾角,rad
    float magCandidateT;       // 候选磁场持续时间,s
    float magNormDip[2];       // 当前磁模长与倾角
    double magNormDipLpState[2 * 2];
};

// 上游 VQFCoefficients。只依赖参数和采样率,构造时算一次。
struct VQFCoefficients
{
    float gyrTs;
    float accTs;
    float magTs;

    double accLpB[3];    // 加速度低通分子系数
    double accLpA[2];    // 加速度低通分母系数,a0 = 1

    float kMag;    // 航向修正一阶增益

    float biasP0;    // 初始零偏方差
    float biasV;     // 零偏系统噪声方差
#ifndef VQF_NO_MOTION_BIAS_ESTIMATION
    float biasMotionW;      // 运动零偏量测噪声
    float biasVerticalW;    // 竖直方向量测噪声
#endif
    float biasRestW;    // 静止零偏量测噪声

    double restGyrLpB[3];
    double restGyrLpA[2];
    double restAccLpB[3];
    double restAccLpA[2];

    float kMagRef;    // 磁参考调整增益
    double magNormDipLpB[3];
    double magNormDipLpA[2];
};

struct VQF
{
    // 所有传感器同一采样率
    explicit VQF(float sample_ts, const VQFParams &params = {})
        : VQF(sample_ts, sample_ts, sample_ts, params)
    {
    }

    // 陀螺、加速度、磁力计各自采样率。三者都必须有限且 > 0。
    VQF(float gyr_ts, float acc_ts, float mag_ts, const VQFParams &params = {})
        : params_{params}
    {
        UNIMUX_ASSERT(std::isfinite(gyr_ts) && gyr_ts > 0.0f);
        UNIMUX_ASSERT(std::isfinite(acc_ts) && acc_ts > 0.0f);
        UNIMUX_ASSERT(std::isfinite(mag_ts) && mag_ts > 0.0f);
        validate_params(params_);

        coeffs_.gyrTs = gyr_ts;
        coeffs_.accTs = acc_ts;
        coeffs_.magTs = mag_ts;

        setup();
    }

    // 陀螺更新:静止检测 + 零偏扣除 + 捷联积分。输入非有限返回 false。
    bool update_gyro(const Vec3 &gyr_rads)
    {
        if (!gyr_rads.is_finite())
        {
            return false;
        }

        const float gyr[3] = {gyr_rads.x, gyr_rads.y, gyr_rads.z};

        // 静止检测:陀螺低通参考与当前值的偏差
        if (params_.restBiasEstEnabled || params_.magDistRejectionEnabled)
        {
            filter_vec(gyr, 3, params_.restFilterTau, coeffs_.gyrTs, coeffs_.restGyrLpB,
                       coeffs_.restGyrLpA, state_.restGyrLpState, state_.restLastGyrLp);

            state_.restLastSquaredDeviations[0] =
                square(gyr[0] - state_.restLastGyrLp[0]) +
                square(gyr[1] - state_.restLastGyrLp[1]) +
                square(gyr[2] - state_.restLastGyrLp[2]);

            const float bias_clip = params_.biasClip * vqf_real_t(PI_VALUE / 180.0);
            if (state_.restLastSquaredDeviations[0] >=
                    square(params_.restThGyr * vqf_real_t(PI_VALUE / 180.0)) ||
                std::fabs(state_.restLastGyrLp[0]) > bias_clip ||
                std::fabs(state_.restLastGyrLp[1]) > bias_clip ||
                std::fabs(state_.restLastGyrLp[2]) > bias_clip)
            {
                state_.restT = 0.0f;
                state_.restDetected = false;
            }
        }

        // ω = ωm - b
        const float gyr_no_bias[3] = {gyr[0] - state_.bias[0], gyr[1] - state_.bias[1],
                                      gyr[2] - state_.bias[2]};

        // q⁺ = q ⊗ Exp(ω Ts)
        const float gyr_norm = norm(gyr_no_bias, 3);
        const float angle = gyr_norm * coeffs_.gyrTs;
        if (gyr_norm > EPSILON)
        {
            const float c = std::cos(angle / 2.0f);
            const float s = std::sin(angle / 2.0f) / gyr_norm;
            const float gyr_step_quat[4] = {c, s * gyr_no_bias[0], s * gyr_no_bias[1],
                                            s * gyr_no_bias[2]};
            quat_multiply(state_.gyrQuat, gyr_step_quat, state_.gyrQuat);
            normalize(state_.gyrQuat, 4);
        }

        return true;
    }

    // 加速度更新:静止检测 + 倾角修正 + 零偏估计。输入非有限返回 false。
    // [0 0 0] 按上游约定忽略,状态不变。
    bool update_accel(const Vec3 &acc_mps2)
    {
        if (!acc_mps2.is_finite())
        {
            return false;
        }

        const float acc[3] = {acc_mps2.x, acc_mps2.y, acc_mps2.z};

        // 忽略 [0 0 0] 样本
        if (acc[0] == 0.0f && acc[1] == 0.0f && acc[2] == 0.0f)
        {
            return true;
        }

        // 静止检测:加速度低通参考与当前值的偏差
        if (params_.restBiasEstEnabled)
        {
            filter_vec(acc, 3, params_.restFilterTau, coeffs_.accTs, coeffs_.restAccLpB,
                       coeffs_.restAccLpA, state_.restAccLpState, state_.restLastAccLp);

            state_.restLastSquaredDeviations[1] =
                square(acc[0] - state_.restLastAccLp[0]) +
                square(acc[1] - state_.restLastAccLp[1]) +
                square(acc[2] - state_.restLastAccLp[2]);

            if (state_.restLastSquaredDeviations[1] >= square(params_.restThAcc))
            {
                state_.restT = 0.0f;
                state_.restDetected = false;
            }
            else
            {
                state_.restT += coeffs_.accTs;
                if (state_.restT >= params_.restMinT)
                {
                    state_.restDetected = true;
                }
            }
        }

        // 先在惯性系里低通,再转到 6D 地球系归一化
        float acc_earth[3];
        quat_rotate(state_.gyrQuat, acc, acc_earth);
        filter_vec(acc_earth, 3, params_.tauAcc, coeffs_.accTs, coeffs_.accLpB,
                   coeffs_.accLpA, state_.accLpState, state_.lastAccLp);

        quat_rotate(state_.accQuat, state_.lastAccLp, acc_earth);
        normalize(acc_earth, 3);

        // 倾角修正四元数:把 acc_earth 转到 +z;对 acc_earth[2] 钳位防 1 ULP 误差产生 NaN
        const float acc_z = clamp(acc_earth[2], -1.0f, 1.0f);
        float acc_corr_quat[4];
        const float q_w = std::sqrt((acc_z + 1.0f) / 2.0f);
        if (q_w > vqf_real_t(1e-6))
        {
            acc_corr_quat[0] = q_w;
            acc_corr_quat[1] = vqf_real_t(0.5) * acc_earth[1] / q_w;
            acc_corr_quat[2] = vqf_real_t(-0.5) * acc_earth[0] / q_w;
            acc_corr_quat[3] = 0.0f;
        }
        else
        {
            // acc 接近 [0 0 -1],修正量接近 180°,避开数值问题
            acc_corr_quat[0] = 0.0f;
            acc_corr_quat[1] = 1.0f;
            acc_corr_quat[2] = 0.0f;
            acc_corr_quat[3] = 0.0f;
        }
        quat_multiply(acc_corr_quat, state_.accQuat, state_.accQuat);
        normalize(state_.accQuat, 4);

        state_.lastAccCorrAngularRate = std::acos(acc_z) / coeffs_.accTs;

        // 零偏估计
#ifndef VQF_NO_MOTION_BIAS_ESTIMATION
        if (params_.motionBiasEstEnabled || params_.restBiasEstEnabled)
        {
            const float bias_clip = params_.biasClip * vqf_real_t(PI_VALUE / 180.0);

            float acc_gyr_quat[4];
            float R[9];
            float bias_lp[2];

            // 6D 姿态对应的旋转矩阵
            quat_6d_to_array(acc_gyr_quat);
            R[0] = 1.0f - 2.0f * square(acc_gyr_quat[2]) - 2.0f * square(acc_gyr_quat[3]);
            R[1] = 2.0f * (acc_gyr_quat[2] * acc_gyr_quat[1] - acc_gyr_quat[0] * acc_gyr_quat[3]);
            R[2] = 2.0f * (acc_gyr_quat[0] * acc_gyr_quat[2] + acc_gyr_quat[3] * acc_gyr_quat[1]);
            R[3] = 2.0f * (acc_gyr_quat[0] * acc_gyr_quat[3] + acc_gyr_quat[2] * acc_gyr_quat[1]);
            R[4] = 1.0f - 2.0f * square(acc_gyr_quat[1]) - 2.0f * square(acc_gyr_quat[3]);
            R[5] = 2.0f * (acc_gyr_quat[2] * acc_gyr_quat[3] - acc_gyr_quat[1] * acc_gyr_quat[0]);
            R[6] = 2.0f * (acc_gyr_quat[3] * acc_gyr_quat[1] - acc_gyr_quat[0] * acc_gyr_quat[2]);
            R[7] = 2.0f * (acc_gyr_quat[0] * acc_gyr_quat[1] + acc_gyr_quat[3] * acc_gyr_quat[2]);
            R[8] = 1.0f - 2.0f * square(acc_gyr_quat[1]) - 2.0f * square(acc_gyr_quat[2]);

            // R·b̂ 的 x、y 分量(z 不可观,不需要)
            bias_lp[0] = R[0] * state_.bias[0] + R[1] * state_.bias[1] + R[2] * state_.bias[2];
            bias_lp[1] = R[3] * state_.bias[0] + R[4] * state_.bias[1] + R[5] * state_.bias[2];

            filter_vec(R, 9, params_.tauAcc, coeffs_.accTs, coeffs_.accLpB, coeffs_.accLpA,
                       state_.motionBiasEstRLpState, R);
            filter_vec(bias_lp, 2, params_.tauAcc, coeffs_.accTs, coeffs_.accLpB,
                       coeffs_.accLpA, state_.motionBiasEstBiasLpState, bias_lp);

            float w[3];
            float e[3];
            if (state_.restDetected && params_.restBiasEstEnabled)
            {
                // 静止更新:直接用静止检测的陀螺低通
                e[0] = state_.restLastGyrLp[0] - state_.bias[0];
                e[1] = state_.restLastGyrLp[1] - state_.bias[1];
                e[2] = state_.restLastGyrLp[2] - state_.bias[2];
                matrix3_set_to_scaled_identity(1.0f, R);
                std::fill(w, w + 3, coeffs_.biasRestW);
            }
            else if (params_.motionBiasEstEnabled)
            {
                // 运动更新:只观测倾斜,竖直方向用人工零量测
                e[0] = -acc_earth[1] / coeffs_.accTs + bias_lp[0] - R[0] * state_.bias[0] -
                       R[1] * state_.bias[1] - R[2] * state_.bias[2];
                e[1] = acc_earth[0] / coeffs_.accTs + bias_lp[1] - R[3] * state_.bias[0] -
                       R[4] * state_.bias[1] - R[5] * state_.bias[2];
                e[2] = -R[6] * state_.bias[0] - R[7] * state_.bias[1] - R[8] * state_.bias[2];
                w[0] = coeffs_.biasMotionW;
                w[1] = coeffs_.biasMotionW;
                w[2] = coeffs_.biasVerticalW;
            }
            else
            {
                std::fill(w, w + 3, -1.0f);    // 关闭更新
            }

            // 步骤 1:P = P + V(没有量测时也增长)
            if (state_.biasP[0] < coeffs_.biasP0)
            {
                state_.biasP[0] += coeffs_.biasV;
            }
            if (state_.biasP[4] < coeffs_.biasP0)
            {
                state_.biasP[4] += coeffs_.biasV;
            }
            if (state_.biasP[8] < coeffs_.biasP0)
            {
                state_.biasP[8] += coeffs_.biasV;
            }

            if (w[0] >= 0.0f)
            {
                clip(e, 3, -bias_clip, bias_clip);

                // 步骤 2:K = P Rᵀ (W + R P Rᵀ)⁻¹
                float K[9];
                matrix3_multiply_tps_second(state_.biasP, R, K);
                matrix3_multiply(R, K, K);
                K[0] += w[0];
                K[4] += w[1];
                K[8] += w[2];
                matrix3_inv(K, K);
                matrix3_multiply_tps_first(R, K, K);
                matrix3_multiply(state_.biasP, K, K);

                // 步骤 3:b = b + K e
                state_.bias[0] += K[0] * e[0] + K[1] * e[1] + K[2] * e[2];
                state_.bias[1] += K[3] * e[0] + K[4] * e[1] + K[5] * e[2];
                state_.bias[2] += K[6] * e[0] + K[7] * e[1] + K[8] * e[2];

                // 步骤 4:P = P - K R P
                matrix3_multiply(K, R, K);
                matrix3_multiply(K, state_.biasP, K);
                for (std::size_t i = 0; i < 9; i++)
                {
                    state_.biasP[i] -= K[i];
                }

                clip(state_.bias, 3, -bias_clip, bias_clip);
            }
        }
#else
        // 只开静止零偏估计时的标量简化版
        if (params_.restBiasEstEnabled)
        {
            const float bias_clip = params_.biasClip * vqf_real_t(PI_VALUE / 180.0);
            if (state_.biasP < coeffs_.biasP0)
            {
                state_.biasP += coeffs_.biasV;
            }
            if (state_.restDetected)
            {
                float e[3];
                e[0] = state_.restLastGyrLp[0] - state_.bias[0];
                e[1] = state_.restLastGyrLp[1] - state_.bias[1];
                e[2] = state_.restLastGyrLp[2] - state_.bias[2];
                clip(e, 3, -bias_clip, bias_clip);

                const float denom = coeffs_.biasRestW + state_.biasP;
                const float k = denom > 0.0f ? (state_.biasP / denom) : 0.0f;
                state_.bias[0] += k * e[0];
                state_.bias[1] += k * e[1];
                state_.bias[2] += k * e[2];
                state_.biasP -= k * state_.biasP;
                clip(state_.bias, 3, -bias_clip, bias_clip);
            }
        }
#endif

        return true;
    }

    // 磁力计更新:磁干扰检测/拒绝 + 航向修正。输入非有限返回 false。
    // [0 0 0] 按上游约定忽略,状态不变。
    bool update_mag(const Vec3 &mag)
    {
        if (!mag.is_finite())
        {
            return false;
        }

        const float mag_body[3] = {mag.x, mag.y, mag.z};

        // 忽略 [0 0 0] 样本
        if (mag_body[0] == 0.0f && mag_body[1] == 0.0f && mag_body[2] == 0.0f)
        {
            return true;
        }

        // 把磁场转到 6D 地球系
        float mag_earth[3];
        float acc_gyr_quat[4];
        quat_6d_to_array(acc_gyr_quat);
        quat_rotate(acc_gyr_quat, mag_body, mag_earth);

        // 模长过小时方向和倾角都没有意义,按忽略处理,避免除零污染magRef
        const float mag_norm = norm(mag_earth, 3);
        if (!(mag_norm > 1.0e-6f))
        {
            return true;
        }

        if (params_.magDistRejectionEnabled)
        {
            state_.magNormDip[0] = mag_norm;
            state_.magNormDip[1] = -std::asin(clamp(mag_earth[2] / state_.magNormDip[0], -1.0f, 1.0f));

            if (params_.magCurrentTau > 0.0f)
            {
                filter_vec(state_.magNormDip, 2, params_.magCurrentTau, coeffs_.magTs,
                           coeffs_.magNormDipLpB, coeffs_.magNormDipLpA,
                           state_.magNormDipLpState, state_.magNormDip);
            }

            // 干扰检测:模长与倾角都接近参考
            if (std::fabs(state_.magNormDip[0] - state_.magRefNorm) <
                    params_.magNormTh * state_.magRefNorm &&
                std::fabs(state_.magNormDip[1] - state_.magRefDip) <
                    params_.magDipTh * vqf_real_t(PI_VALUE / 180.0))
            {
                state_.magUndisturbedT += coeffs_.magTs;
                if (state_.magUndisturbedT >= params_.magMinUndisturbedTime)
                {
                    state_.magDistDetected = false;
                    state_.magRefNorm +=
                        coeffs_.kMagRef * (state_.magNormDip[0] - state_.magRefNorm);
                    state_.magRefDip +=
                        coeffs_.kMagRef * (state_.magNormDip[1] - state_.magRefDip);
                }
            }
            else
            {
                state_.magUndisturbedT = 0.0f;
                state_.magDistDetected = true;
            }

            // 新磁场接受:需要足够运动才计时
            if (std::fabs(state_.magNormDip[0] - state_.magCandidateNorm) <
                    params_.magNormTh * state_.magCandidateNorm &&
                std::fabs(state_.magNormDip[1] - state_.magCandidateDip) <
                    params_.magDipTh * vqf_real_t(PI_VALUE / 180.0))
            {
                if (norm(state_.restLastGyrLp, 3) >=
                    params_.magNewMinGyr * vqf_real_t(PI_VALUE / 180.0))
                {
                    state_.magCandidateT += coeffs_.magTs;
                }
                state_.magCandidateNorm +=
                    coeffs_.kMagRef * (state_.magNormDip[0] - state_.magCandidateNorm);
                state_.magCandidateDip +=
                    coeffs_.kMagRef * (state_.magNormDip[1] - state_.magCandidateDip);

                if (state_.magDistDetected &&
                    (state_.magCandidateT >= params_.magNewTime ||
                     (state_.magRefNorm == 0.0f &&
                      state_.magCandidateT >= params_.magNewFirstTime)))
                {
                    state_.magRefNorm = state_.magCandidateNorm;
                    state_.magRefDip = state_.magCandidateDip;
                    state_.magDistDetected = false;
                    state_.magUndisturbedT = params_.magMinUndisturbedTime;
                }
            }
            else
            {
                state_.magCandidateT = 0.0f;
                state_.magCandidateNorm = state_.magNormDip[0];
                state_.magCandidateDip = state_.magNormDip[1];
            }
        }

        // 航向偏差 δ̂ - δ,归一到 (-π, π]
        state_.lastMagDisAngle = std::atan2(mag_earth[0], mag_earth[1]) - state_.delta;
        if (state_.lastMagDisAngle > vqf_real_t(PI_VALUE))
        {
            state_.lastMagDisAngle -= vqf_real_t(2.0 * PI_VALUE);
        }
        else if (state_.lastMagDisAngle < vqf_real_t(-PI_VALUE))
        {
            state_.lastMagDisAngle += vqf_real_t(2.0 * PI_VALUE);
        }

        float k = coeffs_.kMag;

        if (params_.magDistRejectionEnabled)
        {
            if (state_.magDistDetected)
            {
                if (state_.magRejectT <= params_.magMaxRejectionTime)
                {
                    state_.magRejectT += coeffs_.magTs;
                    k = 0.0f;
                }
                else
                {
                    k /= params_.magRejectionFactor;
                }
            }
            else
            {
                state_.magRejectT = (std::max)(state_.magRejectT - params_.magRejectionFactor * coeffs_.magTs, 0.0f);
            }
        }

        // 初始快速收敛:前 tauMag 秒内增益至少为 1/N
        if (state_.kMagInit != 0.0f)
        {
            if (k < state_.kMagInit)
            {
                k = state_.kMagInit;
            }
            state_.kMagInit = state_.kMagInit / (state_.kMagInit + 1.0f);
            if (state_.kMagInit * params_.tauMag < coeffs_.magTs)
            {
                state_.kMagInit = 0.0f;
            }
        }

        // δ⁺ = δ + k (δ̂ - δ)
        state_.delta += k * state_.lastMagDisAngle;
        state_.lastMagCorrAngularRate = k * state_.lastMagDisAngle / coeffs_.magTs;

        if (state_.delta > vqf_real_t(PI_VALUE))
        {
            state_.delta -= vqf_real_t(2.0 * PI_VALUE);
        }
        else if (state_.delta < vqf_real_t(-PI_VALUE))
        {
            state_.delta += vqf_real_t(2.0 * PI_VALUE);
        }

        return true;
    }

    // 6D 姿态:倾角修正 ⊗ 陀螺积分
    Quaternion quat_6d() const
    {
        float out[4];
        quat_multiply(state_.accQuat, state_.gyrQuat, out);
        return Quaternion{out[0], out[1], out[2], out[3]};
    }

    // 9D 姿态:6D 再叠加磁航向差
    Quaternion quat_9d() const
    {
        float out[4];
        quat_multiply(state_.accQuat, state_.gyrQuat, out);
        quat_apply_delta(out, state_.delta, out);
        return Quaternion{out[0], out[1], out[2], out[3]};
    }

    Vec3 bias() const
    {
        return Vec3{state_.bias[0], state_.bias[1], state_.bias[2]};
    }

    bool rest_detected() const
    {
        return state_.restDetected;
    }

    bool mag_dist_detected() const
    {
        return state_.magDistDetected;
    }

    // 状态回到构造时的初始值。参数与系数不变。
    void reset()
    {
        reset_state();
    }

    // 外部写入零偏估计与不确定度。sigma > 0 时把协方差重置为 σ²I。
    void set_bias_estimate(const Vec3 &bias, float sigma)
    {
        UNIMUX_ASSERT(bias.is_finite());
        UNIMUX_ASSERT(std::isfinite(sigma) && sigma >= 0.0f);

        state_.bias[0] = bias.x;
        state_.bias[1] = bias.y;
        state_.bias[2] = bias.z;

        if (sigma > 0.0f)
        {
            const float p = square(sigma * vqf_real_t(180.0 * 100.0 / PI_VALUE));
#ifndef VQF_NO_MOTION_BIAS_ESTIMATION
            matrix3_set_to_scaled_identity(p, state_.biasP);
#else
            state_.biasP = p;
#endif
        }
    }

private:
    static constexpr float EPSILON = std::numeric_limits<float>::epsilon();
    static constexpr double PI_VALUE = 3.14159265358979323846264338327950288;
    static constexpr double SQRT2_VALUE = 1.41421356237309504880168872420969808;

    static constexpr float square(float x)
    {
        return x * x;
    }

    static void validate_params(const VQFParams &params)
    {
        UNIMUX_ASSERT(std::isfinite(params.tauAcc) && params.tauAcc > 0.0f);
        UNIMUX_ASSERT(std::isfinite(params.tauMag) && params.tauMag > 0.0f);
        UNIMUX_ASSERT(std::isfinite(params.biasSigmaInit) && params.biasSigmaInit >= 0.0f);
        UNIMUX_ASSERT(std::isfinite(params.biasForgettingTime) &&
                      params.biasForgettingTime > 0.0f);
        UNIMUX_ASSERT(std::isfinite(params.biasClip) && params.biasClip > 0.0f);
#ifndef VQF_NO_MOTION_BIAS_ESTIMATION
        UNIMUX_ASSERT(std::isfinite(params.biasSigmaMotion) &&
                      params.biasSigmaMotion >= 0.0f);
        UNIMUX_ASSERT(std::isfinite(params.biasVerticalForgettingFactor) &&
                      params.biasVerticalForgettingFactor >= 0.0f);
#endif
        UNIMUX_ASSERT(std::isfinite(params.biasSigmaRest) && params.biasSigmaRest >= 0.0f);
        UNIMUX_ASSERT(std::isfinite(params.restMinT) && params.restMinT >= 0.0f);
        UNIMUX_ASSERT(std::isfinite(params.restFilterTau) && params.restFilterTau > 0.0f);
        UNIMUX_ASSERT(std::isfinite(params.restThGyr) && params.restThGyr >= 0.0f);
        UNIMUX_ASSERT(std::isfinite(params.restThAcc) && params.restThAcc >= 0.0f);
        // magCurrentTau <= 0 是上游支持的关闭方式,但仍须有限
        UNIMUX_ASSERT(std::isfinite(params.magCurrentTau));
        UNIMUX_ASSERT(std::isfinite(params.magRefTau) && params.magRefTau > 0.0f);
        UNIMUX_ASSERT(std::isfinite(params.magNormTh) && params.magNormTh >= 0.0f);
        UNIMUX_ASSERT(std::isfinite(params.magDipTh) && params.magDipTh >= 0.0f);
        UNIMUX_ASSERT(std::isfinite(params.magNewTime) && params.magNewTime >= 0.0f);
        UNIMUX_ASSERT(std::isfinite(params.magNewFirstTime) && params.magNewFirstTime >= 0.0f);
        UNIMUX_ASSERT(std::isfinite(params.magNewMinGyr) && params.magNewMinGyr >= 0.0f);
        UNIMUX_ASSERT(std::isfinite(params.magMinUndisturbedTime) &&
                      params.magMinUndisturbedTime >= 0.0f);
        UNIMUX_ASSERT(std::isfinite(params.magMaxRejectionTime) &&
                      params.magMaxRejectionTime >= 0.0f);
        UNIMUX_ASSERT(std::isfinite(params.magRejectionFactor) &&
                      params.magRejectionFactor > 0.0f);
    }

    void setup()
    {
        UNIMUX_ASSERT(coeffs_.gyrTs > 0.0f);
        UNIMUX_ASSERT(coeffs_.accTs > 0.0f);
        UNIMUX_ASSERT(coeffs_.magTs > 0.0f);

        filter_coeffs(params_.tauAcc, coeffs_.accTs, coeffs_.accLpB, coeffs_.accLpA);
        coeffs_.kMag = gain_from_tau(params_.tauMag, coeffs_.magTs);

        coeffs_.biasP0 = square(params_.biasSigmaInit * vqf_real_t(100.0));
        // 系统噪声让方差在 biasForgettingTime 内从 0 涨到 (0.1 °/s)²
        coeffs_.biasV =
            square(0.1f * 100.0f) * coeffs_.accTs / params_.biasForgettingTime;

#ifndef VQF_NO_MOTION_BIAS_ESTIMATION
        const float p_motion = square(params_.biasSigmaMotion * vqf_real_t(100.0));
        coeffs_.biasMotionW = square(p_motion) / coeffs_.biasV + p_motion;
        coeffs_.biasVerticalW =
            coeffs_.biasMotionW /
            (std::max)(params_.biasVerticalForgettingFactor, vqf_real_t(1e-10));
#endif

        const float p_rest = square(params_.biasSigmaRest * vqf_real_t(100.0));
        coeffs_.biasRestW = square(p_rest) / coeffs_.biasV + p_rest;

        filter_coeffs(params_.restFilterTau, coeffs_.gyrTs, coeffs_.restGyrLpB,
                      coeffs_.restGyrLpA);
        filter_coeffs(params_.restFilterTau, coeffs_.accTs, coeffs_.restAccLpB,
                      coeffs_.restAccLpA);

        coeffs_.kMagRef = gain_from_tau(params_.magRefTau, coeffs_.magTs);
        if (params_.magCurrentTau > 0.0f)
        {
            filter_coeffs(params_.magCurrentTau, coeffs_.magTs, coeffs_.magNormDipLpB,
                          coeffs_.magNormDipLpA);
        }
        else
        {
            std::fill(coeffs_.magNormDipLpB, coeffs_.magNormDipLpB + 3,
                      std::numeric_limits<double>::quiet_NaN());
            std::fill(coeffs_.magNormDipLpA, coeffs_.magNormDipLpA + 2,
                      std::numeric_limits<double>::quiet_NaN());
        }

        reset_state();
    }

    void reset_state()
    {
        quat_set_to_identity(state_.gyrQuat);
        quat_set_to_identity(state_.accQuat);
        state_.delta = 0.0f;

        state_.restDetected = false;
        state_.magDistDetected = true;

        std::fill(state_.lastAccLp, state_.lastAccLp + 3, 0.0f);
        std::fill(state_.accLpState, state_.accLpState + 3 * 2,
                  std::numeric_limits<double>::quiet_NaN());
        state_.lastAccCorrAngularRate = 0.0f;

        state_.kMagInit = 1.0f;
        state_.lastMagDisAngle = 0.0f;
        state_.lastMagCorrAngularRate = 0.0f;

        std::fill(state_.bias, state_.bias + 3, 0.0f);
#ifndef VQF_NO_MOTION_BIAS_ESTIMATION
        matrix3_set_to_scaled_identity(coeffs_.biasP0, state_.biasP);
#else
        state_.biasP = coeffs_.biasP0;
#endif

#ifndef VQF_NO_MOTION_BIAS_ESTIMATION
        std::fill(state_.motionBiasEstRLpState, state_.motionBiasEstRLpState + 9 * 2,
                  std::numeric_limits<double>::quiet_NaN());
        std::fill(state_.motionBiasEstBiasLpState,
                  state_.motionBiasEstBiasLpState + 2 * 2,
                  std::numeric_limits<double>::quiet_NaN());
#endif

        std::fill(state_.restLastSquaredDeviations, state_.restLastSquaredDeviations + 2,
                  0.0f);
        state_.restT = 0.0f;
        std::fill(state_.restLastGyrLp, state_.restLastGyrLp + 3, 0.0f);
        std::fill(state_.restGyrLpState, state_.restGyrLpState + 3 * 2,
                  std::numeric_limits<double>::quiet_NaN());
        std::fill(state_.restLastAccLp, state_.restLastAccLp + 3, 0.0f);
        std::fill(state_.restAccLpState, state_.restAccLpState + 3 * 2,
                  std::numeric_limits<double>::quiet_NaN());

        state_.magRefNorm = 0.0f;
        state_.magRefDip = 0.0f;
        state_.magUndisturbedT = 0.0f;
        state_.magRejectT = params_.magMaxRejectionTime;
        state_.magCandidateNorm = -1.0f;
        state_.magCandidateDip = 0.0f;
        state_.magCandidateT = 0.0f;
        std::fill(state_.magNormDip, state_.magNormDip + 2, 0.0f);
        std::fill(state_.magNormDipLpState, state_.magNormDipLpState + 2 * 2,
                  std::numeric_limits<double>::quiet_NaN());
    }

    void quat_6d_to_array(float out[4]) const
    {
        quat_multiply(state_.accQuat, state_.gyrQuat, out);
    }

    static void quat_multiply(const float q1[4], const float q2[4], float out[4])
    {
        const float w = q1[0] * q2[0] - q1[1] * q2[1] - q1[2] * q2[2] - q1[3] * q2[3];
        const float x = q1[0] * q2[1] + q1[1] * q2[0] + q1[2] * q2[3] - q1[3] * q2[2];
        const float y = q1[0] * q2[2] - q1[1] * q2[3] + q1[2] * q2[0] + q1[3] * q2[1];
        const float z = q1[0] * q2[3] + q1[1] * q2[2] - q1[2] * q2[1] + q1[3] * q2[0];
        out[0] = w;
        out[1] = x;
        out[2] = y;
        out[3] = z;
    }

    static void quat_set_to_identity(float out[4])
    {
        out[0] = 1.0f;
        out[1] = 0.0f;
        out[2] = 0.0f;
        out[3] = 0.0f;
    }

    static void quat_apply_delta(float q[4], float delta, float out[4])
    {
        // out = [cos(δ/2), 0, 0, sin(δ/2)] ⊗ q
        const float c = std::cos(delta / 2.0f);
        const float s = std::sin(delta / 2.0f);
        const float w = c * q[0] - s * q[3];
        const float x = c * q[1] - s * q[2];
        const float y = c * q[2] + s * q[1];
        const float z = c * q[3] + s * q[0];
        out[0] = w;
        out[1] = x;
        out[2] = y;
        out[3] = z;
    }

    static void quat_rotate(const float q[4], const float v[3], float out[3])
    {
        const float x = (1.0f - 2.0f * q[2] * q[2] - 2.0f * q[3] * q[3]) * v[0] +
                        2.0f * v[1] * (q[2] * q[1] - q[0] * q[3]) +
                        2.0f * v[2] * (q[0] * q[2] + q[3] * q[1]);
        const float y = 2.0f * v[0] * (q[0] * q[3] + q[2] * q[1]) +
                        v[1] * (1.0f - 2.0f * q[1] * q[1] - 2.0f * q[3] * q[3]) +
                        2.0f * v[2] * (q[2] * q[3] - q[1] * q[0]);
        const float z = 2.0f * v[0] * (q[3] * q[1] - q[0] * q[2]) +
                        2.0f * v[1] * (q[0] * q[1] + q[3] * q[2]) +
                        v[2] * (1.0f - 2.0f * q[1] * q[1] - 2.0f * q[2] * q[2]);
        out[0] = x;
        out[1] = y;
        out[2] = z;
    }

    static float norm(const float vec[], std::size_t n)
    {
        float s = 0.0f;
        for (std::size_t i = 0; i < n; i++)
        {
            s += vec[i] * vec[i];
        }
        return std::sqrt(s);
    }

    static void normalize(float vec[], std::size_t n)
    {
        const float length = norm(vec, n);
        if (length < EPSILON)
        {
            return;
        }
        for (std::size_t i = 0; i < n; i++)
        {
            vec[i] /= length;
        }
    }

    static void clip(float vec[], std::size_t n, float low, float high)
    {
        for (std::size_t i = 0; i < n; i++)
        {
            if (vec[i] < low)
            {
                vec[i] = low;
            }
            else if (vec[i] > high)
            {
                vec[i] = high;
            }
        }
    }

    // k = 1 - exp(-Ts/τ);τ < 0 关闭(0),τ = 0 直通(1)
    static float gain_from_tau(float tau, float ts)
    {
        UNIMUX_ASSERT(ts > 0.0f);
        if (tau < 0.0f)
        {
            return 0.0f;
        }
        if (tau == 0.0f)
        {
            return 1.0f;
        }
        return 1.0f - std::exp(-ts / tau);
    }

    // 二阶 Butterworth 低通系数。τ < Ts/2 时直通,避免接近奈奎斯特失稳。
    static void filter_coeffs(float tau, float ts, double out_b[3], double out_a[2])
    {
        UNIMUX_ASSERT(tau > 0.0f);
        UNIMUX_ASSERT(ts > 0.0f);

        if (tau < ts / 2.0f)
        {
            out_b[0] = 1.0;
            out_b[1] = 0.0;
            out_b[2] = 0.0;
            out_a[0] = 0.0;
            out_a[1] = 0.0;
            return;
        }

        // 基于 https://stackoverflow.com/a/52764064
        const double fc = (SQRT2_VALUE / (2.0 * PI_VALUE)) / double(tau);
        const double c = std::tan(PI_VALUE * fc * double(ts));
        const double d = c * c + std::sqrt(2.0) * c + 1.0;
        const double b0 = c * c / d;
        out_b[0] = b0;
        out_b[1] = 2.0 * b0;
        out_b[2] = b0;
        // a0 = 1
        out_a[0] = 2.0 * (c * c - 1.0) / d;
        out_a[1] = (1.0 - std::sqrt(2.0) * c + c * c) / d;
    }

    static void filter_initial_state(float x0, const double b[3], const double a[2],
                                     double out[2])
    {
        // 稳态初值:等价于 scipy.signal.lfilter_zi
        out[0] = double(x0) * (1.0 - b[0]);
        out[1] = double(x0) * (b[2] - a[1]);
    }

    static float filter_step(float x, const double b[3], const double a[2], double state[2])
    {
        const double y = b[0] * double(x) + state[0];
        state[0] = b[1] * double(x) - a[0] * y + state[1];
        state[1] = b[2] * double(x) - a[1] * y;
        return static_cast<float>(y);
    }

    // 向量低通。前 τ 秒用均值初始化,之后切换为有理传递函数。
    static void filter_vec(const float x[], std::size_t n, float tau, float ts,
                           const double b[3], const double a[2], double state[],
                           float out[])
    {
        UNIMUX_ASSERT(n >= 2);

        if (std::isnan(state[0]))
        {
            if (std::isnan(state[1]))
            {
                state[1] = 0.0;
                for (std::size_t i = 0; i < n; i++)
                {
                    state[2 + i] = 0.0;
                }
            }
            state[1]++;
            for (std::size_t i = 0; i < n; i++)
            {
                state[2 + i] += double(x[i]);
                out[i] = static_cast<float>(state[2 + i] / state[1]);
            }
            if (float(state[1]) * ts >= tau)
            {
                for (std::size_t i = 0; i < n; i++)
                {
                    filter_initial_state(out[i], b, a, state + 2 * i);
                }
            }
            return;
        }

        for (std::size_t i = 0; i < n; i++)
        {
            out[i] = filter_step(x[i], b, a, state + 2 * i);
        }
    }

#ifndef VQF_NO_MOTION_BIAS_ESTIMATION
    static void matrix3_set_to_scaled_identity(float scale, float out[9])
    {
        out[0] = scale;
        out[1] = 0.0f;
        out[2] = 0.0f;
        out[3] = 0.0f;
        out[4] = scale;
        out[5] = 0.0f;
        out[6] = 0.0f;
        out[7] = 0.0f;
        out[8] = scale;
    }

    static void matrix3_multiply(const float in1[9], const float in2[9], float out[9])
    {
        float tmp[9];
        tmp[0] = in1[0] * in2[0] + in1[1] * in2[3] + in1[2] * in2[6];
        tmp[1] = in1[0] * in2[1] + in1[1] * in2[4] + in1[2] * in2[7];
        tmp[2] = in1[0] * in2[2] + in1[1] * in2[5] + in1[2] * in2[8];
        tmp[3] = in1[3] * in2[0] + in1[4] * in2[3] + in1[5] * in2[6];
        tmp[4] = in1[3] * in2[1] + in1[4] * in2[4] + in1[5] * in2[7];
        tmp[5] = in1[3] * in2[2] + in1[4] * in2[5] + in1[5] * in2[8];
        tmp[6] = in1[6] * in2[0] + in1[7] * in2[3] + in1[8] * in2[6];
        tmp[7] = in1[6] * in2[1] + in1[7] * in2[4] + in1[8] * in2[7];
        tmp[8] = in1[6] * in2[2] + in1[7] * in2[5] + in1[8] * in2[8];
        std::copy(tmp, tmp + 9, out);
    }

    static void matrix3_multiply_tps_first(const float in1[9], const float in2[9],
                                           float out[9])
    {
        float tmp[9];
        tmp[0] = in1[0] * in2[0] + in1[3] * in2[3] + in1[6] * in2[6];
        tmp[1] = in1[0] * in2[1] + in1[3] * in2[4] + in1[6] * in2[7];
        tmp[2] = in1[0] * in2[2] + in1[3] * in2[5] + in1[6] * in2[8];
        tmp[3] = in1[1] * in2[0] + in1[4] * in2[3] + in1[7] * in2[6];
        tmp[4] = in1[1] * in2[1] + in1[4] * in2[4] + in1[7] * in2[7];
        tmp[5] = in1[1] * in2[2] + in1[4] * in2[5] + in1[7] * in2[8];
        tmp[6] = in1[2] * in2[0] + in1[5] * in2[3] + in1[8] * in2[6];
        tmp[7] = in1[2] * in2[1] + in1[5] * in2[4] + in1[8] * in2[7];
        tmp[8] = in1[2] * in2[2] + in1[5] * in2[5] + in1[8] * in2[8];
        std::copy(tmp, tmp + 9, out);
    }

    static void matrix3_multiply_tps_second(const float in1[9], const float in2[9],
                                            float out[9])
    {
        float tmp[9];
        tmp[0] = in1[0] * in2[0] + in1[1] * in2[1] + in1[2] * in2[2];
        tmp[1] = in1[0] * in2[3] + in1[1] * in2[4] + in1[2] * in2[5];
        tmp[2] = in1[0] * in2[6] + in1[1] * in2[7] + in1[2] * in2[8];
        tmp[3] = in1[3] * in2[0] + in1[4] * in2[1] + in1[5] * in2[2];
        tmp[4] = in1[3] * in2[3] + in1[4] * in2[4] + in1[5] * in2[5];
        tmp[5] = in1[3] * in2[6] + in1[4] * in2[7] + in1[5] * in2[8];
        tmp[6] = in1[6] * in2[0] + in1[7] * in2[1] + in1[8] * in2[2];
        tmp[7] = in1[6] * in2[3] + in1[7] * in2[4] + in1[8] * in2[5];
        tmp[8] = in1[6] * in2[6] + in1[7] * in2[7] + in1[8] * in2[8];
        std::copy(tmp, tmp + 9, out);
    }

    static bool matrix3_inv(const float in[9], float out[9])
    {
        // in = [a b c; d e f; g h i]
        // 先逐项升为 double 再相乘,防止大协方差/权重(1e11..1e17)在单精度相乘时先溢出或丢精
        const double m0 = static_cast<double>(in[0]);
        const double m1 = static_cast<double>(in[1]);
        const double m2 = static_cast<double>(in[2]);
        const double m3 = static_cast<double>(in[3]);
        const double m4 = static_cast<double>(in[4]);
        const double m5 = static_cast<double>(in[5]);
        const double m6 = static_cast<double>(in[6]);
        const double m7 = static_cast<double>(in[7]);
        const double m8 = static_cast<double>(in[8]);

        const double A = m4 * m8 - m5 * m7;
        const double D = m2 * m7 - m1 * m8;
        const double G = m1 * m5 - m2 * m4;
        const double B = m5 * m6 - m3 * m8;
        const double E = m0 * m8 - m2 * m6;
        const double H = m2 * m3 - m0 * m5;
        const double C = m3 * m7 - m4 * m6;
        const double F = m1 * m6 - m0 * m7;
        const double I = m0 * m4 - m1 * m3;

        const double det = m0 * A + m1 * B + m2 * C;
        if (det >= -double(EPSILON) && det <= double(EPSILON))
        {
            std::fill(out, out + 9, 0.0f);
            return false;
        }

        // out = [A D G; B E H; C F I]/det
        out[0] = static_cast<float>(A / det);
        out[1] = static_cast<float>(D / det);
        out[2] = static_cast<float>(G / det);
        out[3] = static_cast<float>(B / det);
        out[4] = static_cast<float>(E / det);
        out[5] = static_cast<float>(H / det);
        out[6] = static_cast<float>(C / det);
        out[7] = static_cast<float>(F / det);
        out[8] = static_cast<float>(I / det);

        return true;
    }
#endif

    VQFParams params_;
    VQFState state_;
    VQFCoefficients coeffs_;
};
}    // namespace unimux::algorithm
