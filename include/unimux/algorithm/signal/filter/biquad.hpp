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
 * @file biquad.hpp
 * @brief 提供通用二阶节,采用 DF-II Transposed 结构。
 * @date 2026-12-06
 * @details 系数为归一化形式,a0 固定为 1,传递函数为
 *          (b0 + b1·z^-1 + b2·z^-2) / (1 + a1·z^-1 + a2·z^-2)。
 * @note 用转置结构而不是普通 DF-II:普通 DF-II 的稳态状态是 value / (1 + a1 + a2),
 *       低频时 1 + a1 + a2 很小,状态被放大到它的倒数倍。低通的输出由几个大状态相加得到,
 *       高通的直流输出为 0 却由几个大数相消得到,残留无法衰减。
 *       转置结构的状态直接是输出量级,两者都不需要大数相消。
 */
#pragma once
#include "unimux/core/assert.hpp"
#include <cmath>

namespace unimux::algorithm
{
/// 二阶节设计类共用的频率比下限;低于它时 float 系数无法准确表示极点
inline constexpr float BIQUAD_MIN_FREQUENCY_RATIO = 1.0e-3f;

/**
 * @brief 通用二阶节
 */
struct Biquad
{
    /**
     * @brief 设置系数,保留状态
     * @param b0 前馈系数 b0
     * @param b1 前馈系数 b1
     * @param b2 前馈系数 b2
     * @param a1 反馈系数 a1
     * @param a2 反馈系数 a2
     * @note 状态保留,由调用方负责状态映射:DF-II 的内部状态依赖系数,
     *       换系数后沿用旧状态会跳变。上层滤波器都通过 reset() 重建稳态,
     *       不要直接调这个接口重配。
     */
    void set_coefficients(float b0, float b1, float b2, float a1, float a2)
    {
        UNIMUX_ASSERT(std::isfinite(b0) && std::isfinite(b1) && std::isfinite(b2));
        UNIMUX_ASSERT(std::isfinite(a1) && std::isfinite(a2));

        // 实系数二阶分母的稳定判据:两个极点都严格在单位圆内。
        //   1 + a1 + a2 > 0   (z = +1)
        //   1 - a1 + a2 > 0   (z = -1)
        //   1 - a2     > 0
        // 用 double 复算 float 系数的值。设计公式本身在 0 < f < fs/2 内稳定,
        // 但接近奈奎斯特时 float 舍入会把极点推到圆上,判据取等号,此时必须拒绝。
        const double d1 = 1.0 + static_cast<double>(a1) + static_cast<double>(a2);
        const double d2 = 1.0 - static_cast<double>(a1) + static_cast<double>(a2);
        const double d3 = 1.0 - static_cast<double>(a2);
        UNIMUX_ASSERT(d1 > 0.0);
        UNIMUX_ASSERT(d2 > 0.0);
        UNIMUX_ASSERT(d3 > 0.0);

        b0_ = b0;
        b1_ = b1;
        b2_ = b2;
        a1_ = a1;
        a2_ = a2;
    }

    /**
     * @brief 推进一个样本
     * @param input 输入值
     * @return 滤波后的输出
     * @note 非有限输入原样返回且不改状态;内部状态发散时用本次输入复位。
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
            reset(input);
            return input;
        }

        s1_ = next_s1;
        s2_ = next_s2;
        return output;
    }

    /**
     * @brief 把状态放到输入恒为给定值的稳态
     * @param value 稳态输入
     * @note 避免复位后的启动阶跃。稳态输出是 value 乘直流增益;高通这类直流增益为 0 的节,
     *       稳态输出为 0,状态仍在输出量级,不会出现 1/(1 + a1 + a2) 的放大。
     */
    void reset(float value)
    {
        UNIMUX_ASSERT(std::isfinite(value));
        const float numerator = b0_ + b1_ + b2_;
        const float denominator = 1.0f + a1_ + a2_;

        float steady_output = 0.0f;
        if (numerator != 0.0f && std::fabs(denominator) > MIN_DENOMINATOR)
        {
            steady_output = value * numerator / denominator;
        }
        if (!std::isfinite(steady_output))
        {
            steady_output = 0.0f;
        }

        reset_steady(value, steady_output);
    }

    /**
     * @brief 以已知的输入与稳态输出直接初始化滤波器状态
     * @param input 稳态输入值
     * @param steady_output 已知的稳态输出值(例如陷波器直流增益恒为 1,直接传 input 避免浮点消去误差)
     */
    void reset_steady(float input, float steady_output)
    {
        UNIMUX_ASSERT(std::isfinite(input));
        UNIMUX_ASSERT(std::isfinite(steady_output));
        s2_ = input * b2_ - a2_ * steady_output;
        s1_ = input * b1_ - a1_ * steady_output + s2_;
    }

private:
    float b0_{0.0f};    ///< 前馈系数 b0
    float b1_{0.0f};    ///< 前馈系数 b1
    float b2_{0.0f};    ///< 前馈系数 b2
    float a1_{0.0f};    ///< 反馈系数 a1
    float a2_{0.0f};    ///< 反馈系数 a2

    static constexpr float MIN_DENOMINATOR = 1.0e-12f;    ///< 直流增益计算的分母下限

    float s1_{0.0f};    ///< 转置结构状态 1
    float s2_{0.0f};    ///< 转置结构状态 2
};
}    // namespace unimux::algorithm
