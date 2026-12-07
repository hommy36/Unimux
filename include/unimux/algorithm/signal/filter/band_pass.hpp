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
 * @file band_pass.hpp
 * @brief 提供一阶与二阶带通滤波。
 * @date 2026-12-06
 * @details 一阶方案 BandPass 用一阶高通串一阶低通,直线代码,通带边缘最缓;
 *          二阶方案 SecondOrderBandPass 用单个二阶节,RBJ 形式,中心频率可控、形状标准。
 * @note 二阶方案把两个边界分别预畸变后在模拟域按中心频率与带宽展开,
 *       因此两处增益精确为 0.707,峰值增益为 1。只预畸变中心频率的常见写法
 *       无法保证数字域的 -3 dB 点仍落在给定的两个边界上,靠近奈奎斯特时偏差很大。
 */
#pragma once
#include "unimux/algorithm/signal/filter/biquad.hpp"
#include "unimux/algorithm/math/math.hpp"
#include "unimux/core/assert.hpp"
#include "unimux/algorithm/signal/filter/high_pass.hpp"
#include "unimux/algorithm/signal/filter/low_pass.hpp"

#include <cmath>

namespace unimux::algorithm
{
/**
 * @brief 一阶带通:一阶高通串一阶低通
 */
struct BandPass
{
    /**
     * @brief 用两个边界频率构造
     * @param low_hz 下限截止频率,单位赫兹
     * @param high_hz 上限截止频率,单位赫兹,必须大于低边界
     * @param initial 当前原始输入的基线,不是带通输出
     * @note 高通在恒定输入下的稳态输出是 0,所以第二级低通必须从 0 起步。
     */
    BandPass(float low_hz, float high_hz, float initial = 0.0f)
        : high_pass_{low_hz, initial}, low_pass_{high_hz, 0.0f}
    {
        UNIMUX_ASSERT(low_hz > 0.0f);
        UNIMUX_ASSERT(high_hz > low_hz);
    }

    /**
     * @brief 推进一个样本
     * @param input 输入值
     * @param dt 距上一样本的时长
     * @return 带通输出
     */
    float update(float input, float dt)
    {
        return low_pass_.update(high_pass_.update(input, dt), dt);
    }

    /**
     * @brief 复位两级滤波器的状态
     * @param new_value 新的输入基线;高通记住它,低通复位到 0
     */
    void reset(float new_value)
    {
        high_pass_.reset(new_value);
        low_pass_.reset(0.0f);
    }

private:
    FirstOrderHighPass high_pass_;    ///< 第一级一阶高通
    FirstOrderLowPass low_pass_;      ///< 第二级一阶低通
};

/**
 * @brief 二阶带通,固定采样率接口
 * @details low_hz 与 high_hz 就是数字域的两个 -3 dB 边界,
 *          直流稳态输出恒为 0,因此没有初始输出参数。
 */
struct SecondOrderBandPass
{
    /**
     * @brief 按采样率与两个边界构造
     * @param sample_rate_hz 采样率,单位赫兹
     * @param low_hz 下限截止频率,单位赫兹
     * @param high_hz 上限截止频率,单位赫兹,必须大于低边界
     */
    SecondOrderBandPass(float sample_rate_hz, float low_hz, float high_hz)
        : sample_rate_hz_{sample_rate_hz}, low_hz_{low_hz}, high_hz_{high_hz}
    {
        UNIMUX_ASSERT(std::isfinite(sample_rate_hz) && sample_rate_hz > 0.0f);
        UNIMUX_ASSERT(std::isfinite(low_hz) && low_hz > 0.0f);
        UNIMUX_ASSERT(std::isfinite(high_hz) && high_hz > low_hz);
        validate(low_hz, high_hz, sample_rate_hz);
        configure();
        reset();
    }

    /**
     * @brief 推进一个样本
     * @param input 输入值
     * @return 带通输出;非有限输入原样返回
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
     * @brief 重新配置采样率与两个边界
     * @param sample_rate_hz 采样率,单位赫兹
     * @param low_hz 下限截止频率,单位赫兹
     * @param high_hz 上限截止频率,单位赫兹
     * @note 重配会清空内部状态。
     */
    void set_parameters(float sample_rate_hz, float low_hz, float high_hz)
    {
        UNIMUX_ASSERT(std::isfinite(sample_rate_hz) && sample_rate_hz > 0.0f);
        UNIMUX_ASSERT(std::isfinite(low_hz) && low_hz > 0.0f);
        UNIMUX_ASSERT(std::isfinite(high_hz) && high_hz > low_hz);
        validate(low_hz, high_hz, sample_rate_hz);
        sample_rate_hz_ = sample_rate_hz;
        low_hz_ = low_hz;
        high_hz_ = high_hz;
        configure();
        reset();
    }

    /**
     * @brief 只改采样率
     * @param sample_rate_hz 新采样率,单位赫兹
     */
    void set_sample_rate(float sample_rate_hz)
    {
        set_parameters(sample_rate_hz, low_hz_, high_hz_);
    }

private:
    /**
     * @brief 校验边界与采样率的关系
     * @param low_hz 下限截止频率
     * @param high_hz 上限截止频率
     * @param sample_rate_hz 采样率
     * @note 上边界必须低于奈奎斯特,下边界不得低于频率比下限。
     */
    static void validate(float low_hz, float high_hz, float sample_rate_hz)
    {
        UNIMUX_ASSERT(high_hz * 2.0f < sample_rate_hz);
        UNIMUX_ASSERT(low_hz >= sample_rate_hz * BIQUAD_MIN_FREQUENCY_RATIO);
    }

    /**
     * @brief 按当前参数重算二阶节系数
     * @note 两个边界都做预畸变,再在模拟域里按中心频率与带宽展开。
     */
    void configure()
    {
        constexpr double kPi = 3.14159265358979323846;

        // 两个边界都做预畸变,再在模拟域里按中心频率与带宽展开。
        // 只预畸变中心频率的 RBJ 写法无法保证数字域的 -3 dB 点仍落在 low/high,
        // 靠近奈奎斯特时偏差很大:200~400 Hz / 1 kHz 时两处增益会变成 0.539 和 0.319。
        const double low = std::tan(kPi * static_cast<double>(low_hz_) /
                                    static_cast<double>(sample_rate_hz_));
        const double high = std::tan(kPi * static_cast<double>(high_hz_) /
                                     static_cast<double>(sample_rate_hz_));
        const double bandwidth = high - low;
        const double center_squared = low * high;
        const double denominator = 1.0 + bandwidth + center_squared;
        const double b0 = bandwidth / denominator;

        biquad_.set_coefficients(
            static_cast<float>(b0), 0.0f, static_cast<float>(-b0),
            static_cast<float>(2.0 * (center_squared - 1.0) / denominator),
            static_cast<float>((1.0 - bandwidth + center_squared) / denominator));
    }

    float sample_rate_hz_;        ///< 采样率,单位赫兹
    float low_hz_;                ///< 下限截止频率
    float high_hz_;               ///< 上限截止频率
    Biquad biquad_;               ///< 承载滤波的二阶节
    float last_output_{0.0f};     ///< 上一次输出
};
}    // namespace unimux::algorithm
