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
 * @file kalman.hpp
 * @brief 提供线性 Kalman 滤波,用 Joseph 形式更新协方差。
 * @date 2026-12-06
 * @details 状态与量测维度在编译期确定,成员沿用卡尔曼的标准记号:
 *          x 是状态,P 是协方差,A 是状态转移,B 是控制矩阵,
 *          H 是观测矩阵,Q 是过程噪声,R 是量测噪声。
 * @note 协方差更新用 Joseph 形式而不是简化式:两项都半正定,
 *       结果不会朝失去正定的方向漂移。
 */
#pragma once

#include "unimux/algorithm/math/matrix.hpp"

#include <cstddef>
#include <type_traits>

namespace unimux::algorithm
{
namespace detail
{
/**
 * @brief 控制维度为零时的占位类型
 * @note 避免实例化零维矩阵。
 */
struct NoInput
{
};
}    // namespace detail

/**
 * @brief 线性 Kalman 滤波器
 * @tparam StateDim 状态维度
 * @tparam MeasureDim 量测维度
 * @tparam ControlDim 控制维度,0 表示没有控制输入
 */
template <std::size_t StateDim, std::size_t MeasureDim, std::size_t ControlDim = 0U>
struct KalmanFilter
{
    static_assert(StateDim > 0U, "状态维度必须大于 0");
    static_assert(MeasureDim > 0U, "量测维度必须大于 0");

    using StateVector = Matrix<StateDim, 1>;                   ///< 状态向量的列向量形态
    using StateMatrix = Matrix<StateDim, StateDim>;            ///< 方阵,用作协方差与状态转移
    using MeasureVector = Matrix<MeasureDim, 1>;               ///< 量测向量的列向量形态
    using MeasureMatrix = Matrix<MeasureDim, MeasureDim>;      ///< 量测空间的方阵,用作噪声协方差
    using GainMatrix = Matrix<StateDim, MeasureDim>;           ///< 卡尔曼增益
    using ObservationMatrix = Matrix<MeasureDim, StateDim>;    ///< 观测矩阵
    /// 输入向量;控制维度为 0 时是占位类型
    using InputVector =
        std::conditional_t<(ControlDim > 0U), Matrix<ControlDim, 1>, detail::NoInput>;
    /// 输入矩阵;控制维度为 0 时是占位类型
    using InputMatrix =
        std::conditional_t<(ControlDim > 0U), Matrix<StateDim, ControlDim>, detail::NoInput>;

    /**
     * @brief 用初始状态与初始协方差构造
     * @param initial_state 初始状态
     * @param initial_covariance 初始协方差
     * @note 初始协方差应当对称半正定,构造时不检查。
     *       A 默认单位阵,B、H、Q、R 默认零阵,调用方按模型填写。
     */
    KalmanFilter(const StateVector &initial_state, const StateMatrix &initial_covariance)
        : x_{initial_state}, P_{initial_covariance}, A_{StateMatrix::I()}
    {
    }

    /**
     * @brief 预测一步,状态与协方差同时推进
     * @return true 表示成功;中间量非有限时返回 false,状态与协方差都不变
     */
    bool predict()
    {
        // x⁻ = A x
        const StateVector next_state = A_ * x_;
        // P⁻ = A P Aᵀ + Q
        const StateMatrix next_covariance = A_ * P_ * A_.T() + Q_;
        if (!next_state.is_finite() || !next_covariance.is_finite())
        {
            return false;
        }
        x_ = next_state;
        P_ = symmetrized(next_covariance);
        return true;
    }

    /**
     * @brief 只传播协方差,不动状态
     * @return true 表示成功;中间量非有限时返回 false
     * @note 供扩展 Kalman 滤波使用:调用方先做非线性状态传播,再调用本函数。
     */
    bool predict_covariance()
    {
        // P⁻ = A P Aᵀ + Q
        const StateMatrix next_covariance = A_ * P_ * A_.T() + Q_;
        if (!next_covariance.is_finite())
        {
            return false;
        }
        P_ = symmetrized(next_covariance);
        return true;
    }

    /**
     * @brief 带已知输入的预测
     * @param u 控制输入
     * @return true 表示成功;输入或中间量非有限时返回 false
     * @note 仅在控制维度大于 0 时可用。
     */
    bool predict(const InputVector &u)
        requires(ControlDim > 0U)
    {
        if (!u.is_finite())
        {
            return false;
        }
        // x⁻ = A x + B u
        const StateVector next_state = A_ * x_ + B_ * u;
        // P⁻ = A P Aᵀ + Q
        const StateMatrix next_covariance = A_ * P_ * A_.T() + Q_;
        if (!next_state.is_finite() || !next_covariance.is_finite())
        {
            return false;
        }
        x_ = next_state;
        P_ = symmetrized(next_covariance);
        return true;
    }

    /**
     * @brief 用量测校正状态
     * @param z 量测向量
     * @return true 表示成功;量测非有限、新息协方差非正定或中间量非有限时返回 false,
     *         状态不变
     */
    bool correct(const MeasureVector &z)
    {
        if (!z.is_finite())
        {
            return false;
        }

        // S = H P Hᵀ + R
        const MeasureMatrix S = H_ * P_ * H_.T() + R_;

        // K = P Hᵀ S⁻¹
        // 解 S Kᵀ = (P Hᵀ)ᵀ = H P,不显式求逆
        const Matrix<MeasureDim, StateDim> K_transposed = solve_spd(S, H_ * P_);
        if (!K_transposed.is_finite())
        {
            return false;
        }
        const GainMatrix K = K_transposed.T();

        // y = z - H x⁻
        const MeasureVector y = z - H_ * x_;
        // x⁺ = x⁻ + K y
        const StateVector next_state = x_ + K * y;

        // P⁺ = (I - K H) P (I - K H)ᵀ + K R Kᵀ
        // Joseph 形式:两项都是半正定,结果不会朝失去正定的方向漂移
        const StateMatrix I_KH = StateMatrix::I() - K * H_;
        const StateMatrix next_covariance =
            I_KH * P_ * I_KH.T() + K * R_ * K.T();

        if (!next_state.is_finite() || !next_covariance.is_finite())
        {
            return false;
        }
        x_ = next_state;
        P_ = symmetrized(next_covariance);
        return true;
    }

    StateVector x_;          ///< 当前状态
    StateMatrix P_;          ///< 当前协方差
    StateMatrix A_;          ///< 状态转移矩阵
    StateMatrix Q_;          ///< 过程噪声协方差
    ObservationMatrix H_;    ///< 观测矩阵
    MeasureMatrix R_;        ///< 量测噪声协方差
    InputMatrix B_;          ///< 控制矩阵,控制维度为 0 时不使用

private:
    /**
     * @brief 强制矩阵对称
     * @param matrix 待处理的矩阵
     * @return 与转置的平均
     * @note Joseph 形式的结果在浮点下两个三角仍可能有极小差异,最后强制对称。
     */
    static StateMatrix symmetrized(const StateMatrix &matrix)
    {
        return (matrix + matrix.transposed()) * 0.5f;
    }
};
}    // namespace unimux::algorithm
