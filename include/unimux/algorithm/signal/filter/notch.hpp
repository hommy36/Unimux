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
 * @file notch.hpp
 * @brief 提供二阶陷波滤波。
 * @date 2026-12-06
 * @details 采用 DF-II Transposed 结构,Q 越高凹口越窄。
 *          系数在构造时按采样率算一次,update 不再接收 dt。
 * @note 陷波器依赖跨样本的振荡历史,轻微的采样间隔抖动如果触发系数重算和稳态重建,
 *       会把这段历史冲掉,凹口基本失效。采样率或中心频率变化必须走显式的配置接口。
 * @note 用转置结构而不是普通 DF-II:普通 DF-II 的稳态状态是 value / (1 + a1 + a2),
 *       低频时 1 + a1 + a2 约为 omega 的平方,内部状态会放大到 1/omega² 量级,
 *       输出再由几个大数相消得到,精度丢失严重。转置结构的状态是输出量级。
 */
#pragma once
#include "unimux/algorithm/math/math.hpp"
#include "unimux/core/assert.hpp"
#include <cmath>

namespace unimux::algorithm
{
/**
 * @brief 二阶陷波滤波
 */
struct Notch
{
    /// 中心频率与采样率之比的下限;低于它时 float 系数无法准确表示极点
    /// @note 构造和重配都会在下限处触发断言。1e-3 对应 1 kHz 采样时最低 1 Hz。
    static constexpr float MIN_FREQUENCY_RATIO = 1.0e-3f;

    /**
     * @brief 按采样率、中心频率与品质因数构造
     * @param sample_rate_hz 采样率,单位赫兹
     * @param center_hz 中心频率,单位赫兹
     * @param quality 品质因数,越高凹口越窄
     * @param initial 初始稳态输入,用于避免启动阶跃
     */
    Notch(float sample_rate_hz, float center_hz, float quality, float initial = 0.0f)
        : sample_rate_hz_{sample_rate_hz}, center_hz_{center_hz}, quality_{quality}
    {
        UNIMUX_ASSERT(std::isfinite(sample_rate_hz) && sample_rate_hz > 0.0f);
        UNIMUX_ASSERT(std::isfinite(center_hz) && center_hz > 0.0f);
        UNIMUX_ASSERT(std::isfinite(quality) && quality > 0.0f);
        UNIMUX_ASSERT(std::isfinite(initial));
        UNIMUX_ASSERT(center_hz * 2.0f < sample_rate_hz);
        UNIMUX_ASSERT(center_hz >= sample_rate_hz * MIN_FREQUENCY_RATIO);
        configure();
        reset(initial);
    }

    /**
     * @brief 推进一个样本
     * @param input 输入值
     * @return 滤波后的输出
     * @note 非有限输入原样返回且不改状态;状态发散时按当前输入复位,本样本直通。
     */
    float update(float input)
    {
        if (!std::isfinite(input))
        {
            return input;
        }

        // Direct Form II Transposed
        const float output = b0_ * input + s1_;
        const float next_s1 = b1_ * input - a1_ * output + s2_;
        const float next_s2 = b2_ * input - a2_ * output;

        if (!std::isfinite(output) || !std::isfinite(next_s1) || !std::isfinite(next_s2))
        {
            // 状态发散时按当前输入复位,本样本直通
            reset(input);
            return input;
        }

        s1_ = next_s1;
        s2_ = next_s2;
        last_output_ = output;
        return output;
    }

    /**
     * @brief 复位到输入恒为给定值的稳态
     * @param value 稳态输入
     * @note 避免启动阶跃。
     */
    void reset(float value)
    {
        UNIMUX_ASSERT(std::isfinite(value));
        s2_ = value * (b2_ - a2_);
        s1_ = value * (b1_ - a1_) + s2_;
        last_output_ = value;
    }

    /**
     * @brief 重新配置系数
     * @param sample_rate_hz 采样率,单位赫兹
     * @param center_hz 中心频率,单位赫兹
     * @param quality 品质因数
     * @note 系数换掉后按上一次输出重建稳态,输出连续,但会有过渡过程。
     */
    void set_parameters(float sample_rate_hz, float center_hz, float quality)
    {
        UNIMUX_ASSERT(std::isfinite(sample_rate_hz) && sample_rate_hz > 0.0f);
        UNIMUX_ASSERT(std::isfinite(center_hz) && center_hz > 0.0f);
        UNIMUX_ASSERT(std::isfinite(quality) && quality > 0.0f);
        UNIMUX_ASSERT(center_hz * 2.0f < sample_rate_hz);
        UNIMUX_ASSERT(center_hz >= sample_rate_hz * MIN_FREQUENCY_RATIO);

        sample_rate_hz_ = sample_rate_hz;
        center_hz_ = center_hz;
        quality_ = quality;
        configure();
        reset(last_output_);
    }

    /**
     * @brief 只改采样率
     * @param sample_rate_hz 新采样率,单位赫兹
     */
    void set_sample_rate(float sample_rate_hz)
    {
        set_parameters(sample_rate_hz, center_hz_, quality_);
    }

private:
    /**
     * @brief 按当前参数重算系数
     * @note 设计用 double 算法,避免低频时 1 - cos(omega) 在 float 下被舍入成 0。
     */
    void configure()
    {
        // 系数设计用 double,避免低频时 1 - cos(omega) 在 float 下被舍入成 0
        constexpr double kPi = 3.14159265358979323846;
        const double omega = 2.0 * kPi * static_cast<double>(center_hz_) /
                             static_cast<double>(sample_rate_hz_);
        const double alpha = std::sin(omega) / (2.0 * static_cast<double>(quality_));
        const double denominator = 1.0 + alpha;

        b0_ = static_cast<float>(1.0 / denominator);
        b1_ = static_cast<float>(-2.0 * std::cos(omega) / denominator);
        b2_ = b0_;
        a1_ = b1_;
        a2_ = static_cast<float>((1.0 - alpha) / denominator);
    }

    float sample_rate_hz_;    ///< 采样率,单位赫兹
    float center_hz_;         ///< 中心频率,单位赫兹
    float quality_;           ///< 品质因数
    float b0_{1.0f};          ///< 前馈系数 b0
    float b1_{0.0f};          ///< 前馈系数 b1
    float b2_{0.0f};          ///< 前馈系数 b2
    float a1_{0.0f};          ///< 反馈系数 a1
    float a2_{0.0f};          ///< 反馈系数 a2
    float s1_{0.0f};          ///< 转置结构状态 1
    float s2_{0.0f};          ///< 转置结构状态 2
    float last_output_{0.0f};    ///< 上一次输出,用于重配时重建稳态
};
}    // namespace unimux::algorithm
