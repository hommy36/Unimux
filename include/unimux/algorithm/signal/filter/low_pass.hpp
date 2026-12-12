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
 * @file low_pass.hpp
 * @brief 提供一阶、巴特沃斯二阶与切比雪夫二阶低通滤波。
 * @date 2026-12-06
 * @details 一阶按 dt 精确计算系数,可在变步长下使用;
 *          二阶采用固定采样率接口:DF-II 的内部状态依赖系数,
 *          按 dt 重算系数后沿用旧状态会让输出跳变。
 * @note 二阶滤波器的采样率变化必须走显式配置接口,并按上一拍输出重建稳态。
 */
#pragma once
#include "unimux/algorithm/signal/filter/biquad.hpp"
#include "unimux/algorithm/math/math.hpp"
#include "unimux/core/assert.hpp"
#include <cmath>

namespace unimux::algorithm
{
/**
 * @brief 一阶低通
 * @details 系数按 dt 精确计算,支持变步长。
 */
struct FirstOrderLowPass
{
    /**
     * @brief 用截止频率与初值构造
     * @param cutoff_hz 截止频率,单位赫兹
     * @param initial 初始输出值
     */
    FirstOrderLowPass(float cutoff_hz, float initial = 0.0f)
        : value_{initial}, cutoff_hz_{cutoff_hz}
    {
        UNIMUX_ASSERT(std::isfinite(cutoff_hz) && cutoff_hz > 0.0f);
        UNIMUX_ASSERT(std::isfinite(initial));
    }

    /**
     * @brief 推进一个样本
     * @param input 输入值
     * @param dt 距上一样本的时长,必须为正
     * @return 滤波后的输出
     * @note 非有限输入原样返回且不改状态,让上层看到异常值。
     *       dt 非法时这一拍不推进,返回上一拍输出;时间源有效性由调用方判断。
     */
    float update(float input, float dt)
    {
        if (!(std::isfinite(dt) && dt > 0.0f))
        {
            return value_;
        }
        if (!std::isfinite(input))
        {
            return input;
        }

        const float next = value_ + coefficient(dt) * (input - value_);
        if (!std::isfinite(next))
        {
            // 有限输入也可能在中间运算溢出,按当前输入复位,避免状态永久污染
            value_ = input;
            return input;
        }

        value_ = next;
        return value_;
    }

    /**
     * @brief 修改截止频率
     * @param cutoff_hz 新截止频率,单位赫兹
     * @note 缓存的系数随之失效,下一次 update 重算;状态保留,输出连续。
     */
    void set_cutoff(float cutoff_hz)
    {
        UNIMUX_ASSERT(std::isfinite(cutoff_hz) && cutoff_hz > 0.0f);
        cutoff_hz_ = cutoff_hz;
        has_alpha_ = false;
    }

    /**
     * @brief 复位到指定值
     * @param new_value 新的输出值
     * @note 稳态下立刻等于该值,不产生阶跃。
     */
    void reset(float new_value)
    {
        UNIMUX_ASSERT(std::isfinite(new_value));
        value_ = new_value;
    }

    float value_;    ///< 当前输出,公开便于检查

private:
    /**
     * @brief 计算并缓存本拍的平滑系数
     * @param dt 步长
     * @return 系数,范围 0 到 1
     * @note 精确系数为 -expm1(-2·pi·fc·dt),比 dt/(rc+dt) 更接近模拟原型。
     *       用 expm1 而不是 1-exp:后者在 x 很小时会因相消舍入成 0。
     *       步长变化超过千分之一才重算,避免每拍都调超越函数。
     */
    float coefficient(float dt)
    {
        if (!has_alpha_ || std::fabs(dt - last_dt_) > 0.001f * last_dt_)
        {
            alpha_ = -std::expm1(-2.0f * PI * cutoff_hz_ * dt);
            last_dt_ = dt;
            has_alpha_ = true;
        }
        return alpha_;
    }

    float cutoff_hz_;             ///< 截止频率,单位赫兹
    float alpha_{0.0f};           ///< 缓存的平滑系数
    float last_dt_{0.0f};         ///< 上一次算系数用的步长
    bool has_alpha_{false};       ///< 系数是否已缓存
};

/**
 * @brief 二阶巴特沃斯低通
 * @details 双线性变换并预畸变,通带最大平坦,直流增益为 1。
 */
struct ButterworthLowPass
{
    /**
     * @brief 按采样率、截止频率与初值构造
     * @param sample_rate_hz 采样率,单位赫兹
     * @param cutoff_hz 截止频率,单位赫兹
     * @param initial 初始输出值
     */
    ButterworthLowPass(float sample_rate_hz, float cutoff_hz, float initial = 0.0f)
        : sample_rate_hz_{sample_rate_hz}, cutoff_hz_{cutoff_hz}
    {
        UNIMUX_ASSERT(std::isfinite(sample_rate_hz) && sample_rate_hz > 0.0f);
        UNIMUX_ASSERT(std::isfinite(cutoff_hz) && cutoff_hz > 0.0f);
        UNIMUX_ASSERT(std::isfinite(initial));
        validate(cutoff_hz, sample_rate_hz);
        configure();
        reset(initial);
    }

    /**
     * @brief 推进一个样本
     * @param input 输入值
     * @return 滤波后的输出;非有限输入原样返回
     */
    float update(float input)
    {
        if (!std::isfinite(input))
        {
            return input;
        }
        last_output_ = biquad_.update(input);
        return last_output_;
    }

    /**
     * @brief 复位到指定值
     * @param value 新的输出值
     */
    void reset(float value)
    {
        UNIMUX_ASSERT(std::isfinite(value));
        biquad_.reset(value);
        last_output_ = value;
    }

    /**
     * @brief 重新配置采样率与截止频率
     * @param sample_rate_hz 采样率,单位赫兹
     * @param cutoff_hz 截止频率,单位赫兹
     * @note 按上一拍输出重建稳态,输出连续,但会有过渡过程。
     */
    void set_parameters(float sample_rate_hz, float cutoff_hz)
    {
        UNIMUX_ASSERT(std::isfinite(sample_rate_hz) && sample_rate_hz > 0.0f);
        UNIMUX_ASSERT(std::isfinite(cutoff_hz) && cutoff_hz > 0.0f);
        validate(cutoff_hz, sample_rate_hz);
        sample_rate_hz_ = sample_rate_hz;
        cutoff_hz_ = cutoff_hz;
        configure();
        reset(last_output_);
    }

    /**
     * @brief 只改采样率
     * @param sample_rate_hz 新采样率,单位赫兹
     */
    void set_sample_rate(float sample_rate_hz)
    {
        set_parameters(sample_rate_hz, cutoff_hz_);
    }

    /**
     * @brief 只改截止频率
     * @param cutoff_hz 新截止频率,单位赫兹
     */
    void set_cutoff(float cutoff_hz)
    {
        set_parameters(sample_rate_hz_, cutoff_hz);
    }

private:
    /**
     * @brief 校验截止频率与采样率的关系
     * @param cutoff_hz 截止频率
     * @param sample_rate_hz 采样率
     * @note 截止频率必须低于奈奎斯特,且不低于频率比下限。
     */
    static void validate(float cutoff_hz, float sample_rate_hz)
    {
        UNIMUX_ASSERT(cutoff_hz * 2.0f < sample_rate_hz);
        UNIMUX_ASSERT(cutoff_hz >= sample_rate_hz * BIQUAD_MIN_FREQUENCY_RATIO);
    }

    /**
     * @brief 按当前参数重算二阶节系数
     */
    void configure()
    {
        constexpr double kPi = 3.14159265358979323846;
        constexpr double kSqrt2 = 1.41421356237309504880;
        const double k = std::tan(kPi * static_cast<double>(cutoff_hz_) /
                                  static_cast<double>(sample_rate_hz_));
        const double denominator = 1.0 + kSqrt2 * k + k * k;
        const double b0 = k * k / denominator;

        biquad_.set_coefficients(static_cast<float>(b0), static_cast<float>(2.0 * b0),
                                 static_cast<float>(b0),
                                 static_cast<float>(2.0 * (k * k - 1.0) / denominator),
                                 static_cast<float>((1.0 - kSqrt2 * k + k * k) / denominator));
    }

    float sample_rate_hz_;        ///< 采样率,单位赫兹
    float cutoff_hz_;             ///< 截止频率,单位赫兹
    Biquad biquad_;               ///< 承载滤波的二阶节
    float last_output_{0.0f};     ///< 上一次输出
};

/**
 * @brief 二阶切比雪夫 I 型低通
 * @details 通带有等波纹,过渡带比同阶巴特沃斯更陡。
 */
struct ChebyshevLowPass
{
    /**
     * @brief 按采样率、截止频率、通带波纹与初值构造
     * @param sample_rate_hz 采样率,单位赫兹
     * @param cutoff_hz 截止频率,单位赫兹
     * @param ripple_db 通带波纹,单位分贝,常用 0.5 或 1.0
     * @param initial 初始输出值
     */
    ChebyshevLowPass(float sample_rate_hz, float cutoff_hz, float ripple_db,
                     float initial = 0.0f)
        : sample_rate_hz_{sample_rate_hz}, cutoff_hz_{cutoff_hz}, ripple_db_{ripple_db}
    {
        UNIMUX_ASSERT(std::isfinite(sample_rate_hz) && sample_rate_hz > 0.0f);
        UNIMUX_ASSERT(std::isfinite(cutoff_hz) && cutoff_hz > 0.0f);
        UNIMUX_ASSERT(std::isfinite(ripple_db) && ripple_db > 0.0f);
        UNIMUX_ASSERT(std::isfinite(initial));
        validate(cutoff_hz, sample_rate_hz);
        configure();
        reset(initial);
    }

    /**
     * @brief 推进一个样本
     * @param input 输入值
     * @return 滤波后的输出;非有限输入原样返回
     */
    float update(float input)
    {
        if (!std::isfinite(input))
        {
            return input;
        }
        last_output_ = biquad_.update(input);
        return last_output_;
    }

    /**
     * @brief 复位到指定值
     * @param value 新的输出值
     */
    void reset(float value)
    {
        UNIMUX_ASSERT(std::isfinite(value));
        biquad_.reset(value);
        last_output_ = value;
    }

    /**
     * @brief 重新配置全部参数
     * @param sample_rate_hz 采样率,单位赫兹
     * @param cutoff_hz 截止频率,单位赫兹
     * @param ripple_db 通带波纹,单位分贝
     * @note 按上一拍输出重建稳态,输出连续,但会有过渡过程。
     */
    void set_parameters(float sample_rate_hz, float cutoff_hz, float ripple_db)
    {
        UNIMUX_ASSERT(std::isfinite(sample_rate_hz) && sample_rate_hz > 0.0f);
        UNIMUX_ASSERT(std::isfinite(cutoff_hz) && cutoff_hz > 0.0f);
        UNIMUX_ASSERT(std::isfinite(ripple_db) && ripple_db > 0.0f);
        validate(cutoff_hz, sample_rate_hz);
        sample_rate_hz_ = sample_rate_hz;
        cutoff_hz_ = cutoff_hz;
        ripple_db_ = ripple_db;
        configure();
        reset(last_output_);
    }

private:
    /**
     * @brief 校验截止频率与采样率的关系
     * @param cutoff_hz 截止频率
     * @param sample_rate_hz 采样率
     * @note 截止频率必须低于奈奎斯特,且不低于频率比下限。
     */
    static void validate(float cutoff_hz, float sample_rate_hz)
    {
        UNIMUX_ASSERT(cutoff_hz * 2.0f < sample_rate_hz);
        UNIMUX_ASSERT(cutoff_hz >= sample_rate_hz * BIQUAD_MIN_FREQUENCY_RATIO);
    }

    /**
     * @brief 按当前参数重算二阶节系数
     * @note 由通带波纹反算品质因数,再按预畸变的截止频率展开。
     */
    void configure()
    {
        constexpr double kPi = 3.14159265358979323846;
        const double k = std::tan(kPi * static_cast<double>(cutoff_hz_) /
                                  static_cast<double>(sample_rate_hz_));
        const double epsilon =
            std::sqrt(std::pow(10.0, static_cast<double>(ripple_db_) / 10.0) - 1.0);
        const double phi = 0.5 * std::asinh(1.0 / epsilon);
        const double sinh_phi = std::sinh(phi);
        // 二阶 Chebyshev I 型归一化原型的极点半径 omega0 = sqrt((1 + 2*sinh^2(phi)) / 2),
        // 必须乘到预畸变频率 k 上,才能把通带波纹边界精确落在 cutoff_hz_ 处。
        const double omega0 = std::sqrt(0.5 * (1.0 + 2.0 * sinh_phi * sinh_phi));
        const double k_eff = k * omega0;
        const double q = std::sqrt(1.0 + 2.0 * sinh_phi * sinh_phi) / (2.0 * sinh_phi);
        const double denominator = 1.0 + k_eff / q + k_eff * k_eff;
        const double b0 = (k_eff * k_eff) / denominator;

        biquad_.set_coefficients(static_cast<float>(b0), static_cast<float>(2.0 * b0),
                                 static_cast<float>(b0),
                                 static_cast<float>(2.0 * (k_eff * k_eff - 1.0) / denominator),
                                 static_cast<float>((1.0 - k_eff / q + k_eff * k_eff) / denominator));
    }

    float sample_rate_hz_;        ///< 采样率,单位赫兹
    float cutoff_hz_;             ///< 截止频率,单位赫兹
    float ripple_db_;             ///< 通带波纹,单位分贝
    Biquad biquad_;               ///< 承载滤波的二阶节
    float last_output_{0.0f};     ///< 上一次输出
};
}    // namespace unimux::algorithm
