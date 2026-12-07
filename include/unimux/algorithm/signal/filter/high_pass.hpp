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
 * @file high_pass.hpp
 * @brief 提供一阶与巴特沃斯二阶高通滤波。
 * @date 2026-12-06
 * @details 一阶用于去掉直流,按 dt 精确计算极点;
 *          二阶采用固定采样率接口,通带最大平坦,直流增益为 0,奈奎斯特处增益为 1。
 * @note 二阶滤波器直流被阻断,稳态输出恒为 0,因此没有初始输出参数。
 */
#pragma once
#include "unimux/algorithm/signal/filter/biquad.hpp"
#include "unimux/algorithm/math/math.hpp"
#include "unimux/core/assert.hpp"
#include <cmath>

namespace unimux::algorithm
{
/**
 * @brief 一阶高通
 */
struct FirstOrderHighPass
{
    /**
     * @brief 用截止频率与输入基线构造
     * @param cutoff_hz 截止频率,单位赫兹
     * @param initial 第一帧的输入历史;输出从 0 开始
     */
    FirstOrderHighPass(float cutoff_hz, float initial = 0.0f)
        : last_input_{initial}, cutoff_hz_{cutoff_hz}
    {
        UNIMUX_ASSERT(std::isfinite(cutoff_hz) && cutoff_hz > 0.0f);
        UNIMUX_ASSERT(std::isfinite(initial));
    }

    /**
     * @brief 推进一个样本
     * @param input 输入值
     * @param dt 距上一样本的时长,必须为正
     * @return 滤波后的输出
     * @note 非有限输入原样返回且不改状态。dt 非法时这一拍不推进,
     *       返回上一拍输出;时间源有效性由调用方判断。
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

        const float alpha = pole(dt);
        // 先算输入差分:恒定输入时 delta 精确为 0,只剩状态衰减。
        // 若写成 value_ + input - last_input_,小值会被大基线的 ULP 吃掉。
        const float delta = input - last_input_;
        const float next = alpha * (value_ + delta);
        last_input_ = input;

        if (!std::isfinite(next))
        {
            // 差分溢出时回到"当前输入为新基线"的初始状态,输出 0
            value_ = 0.0f;
            return 0.0f;
        }

        value_ = next;
        return value_;
    }

    /**
     * @brief 修改截止频率
     * @param cutoff_hz 新截止频率,单位赫兹
     * @note 缓存的极点随之失效,下一次 update 重算;状态保留。
     */
    void set_cutoff(float cutoff_hz)
    {
        UNIMUX_ASSERT(std::isfinite(cutoff_hz) && cutoff_hz > 0.0f);
        cutoff_hz_ = cutoff_hz;
        has_alpha_ = false;
    }

    /**
     * @brief 复位到输入恒为给定值的初始时刻
     * @param new_value 新的输入基线
     * @note 输出归零,输入历史记为 new_value。
     */
    void reset(float new_value)
    {
        UNIMUX_ASSERT(std::isfinite(new_value));
        value_ = 0.0f;
        last_input_ = new_value;
    }

    float value_{0.0f};    ///< 当前输出
    float last_input_;     ///< 上一拍的输入,用于求差分

private:
    /**
     * @brief 计算并缓存本拍的极点
     * @param dt 步长
     * @return 极点,即 exp(-2·pi·fc·dt)
     * @note 步长变化超过千分之一才重算。
     */
    float pole(float dt)
    {
        if (!has_alpha_ || std::fabs(dt - last_dt_) > 0.001f * last_dt_)
        {
            alpha_ = std::exp(-2.0f * PI * cutoff_hz_ * dt);
            last_dt_ = dt;
            has_alpha_ = true;
        }
        return alpha_;
    }

    float cutoff_hz_;          ///< 截止频率,单位赫兹
    float alpha_{0.0f};        ///< 缓存的极点
    float last_dt_{0.0f};      ///< 上一次算极点用的步长
    bool has_alpha_{false};    ///< 极点是否已缓存
};

/**
 * @brief 二阶巴特沃斯高通
 * @details 固定采样率接口,通带最大平坦。
 */
struct ButterworthHighPass
{
    /**
     * @brief 按采样率与截止频率构造
     * @param sample_rate_hz 采样率,单位赫兹
     * @param cutoff_hz 截止频率,单位赫兹
     */
    ButterworthHighPass(float sample_rate_hz, float cutoff_hz)
        : sample_rate_hz_{sample_rate_hz}, cutoff_hz_{cutoff_hz}
    {
        UNIMUX_ASSERT(std::isfinite(sample_rate_hz) && sample_rate_hz > 0.0f);
        UNIMUX_ASSERT(std::isfinite(cutoff_hz) && cutoff_hz > 0.0f);
        validate(cutoff_hz, sample_rate_hz);
        configure();
        reset();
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
     * @brief 清空内部状态
     * @note 稳态输出为 0,复位只清状态。
     */
    void reset()
    {
        biquad_.reset(0.0f);
        last_output_ = 0.0f;
    }

    /**
     * @brief 重新配置采样率与截止频率
     * @param sample_rate_hz 采样率,单位赫兹
     * @param cutoff_hz 截止频率,单位赫兹
     * @note 重配会清空内部状态。
     */
    void set_parameters(float sample_rate_hz, float cutoff_hz)
    {
        UNIMUX_ASSERT(std::isfinite(sample_rate_hz) && sample_rate_hz > 0.0f);
        UNIMUX_ASSERT(std::isfinite(cutoff_hz) && cutoff_hz > 0.0f);
        validate(cutoff_hz, sample_rate_hz);
        sample_rate_hz_ = sample_rate_hz;
        cutoff_hz_ = cutoff_hz;
        configure();
        reset();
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
        const double b0 = 1.0 / denominator;

        biquad_.set_coefficients(static_cast<float>(b0), static_cast<float>(-2.0 * b0),
                                 static_cast<float>(b0),
                                 static_cast<float>(2.0 * (k * k - 1.0) / denominator),
                                 static_cast<float>((1.0 - kSqrt2 * k + k * k) / denominator));
    }

    float sample_rate_hz_;        ///< 采样率,单位赫兹
    float cutoff_hz_;             ///< 截止频率,单位赫兹
    Biquad biquad_;               ///< 承载滤波的二阶节
    float last_output_{0.0f};     ///< 上一次输出
};
}    // namespace unimux::algorithm
