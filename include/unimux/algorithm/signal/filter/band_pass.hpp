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
 * @brief unimux 库文件:include/unimux/algorithm/signal/filter/band_pass.hpp
================================================================================
 */
#pragma once
#include "unimux/algorithm/signal/filter/biquad.hpp"
#include "unimux/algorithm/math/math.hpp"
#include "unimux/core/assert.hpp"
#include "unimux/algorithm/signal/filter/high_pass.hpp"
#include "unimux/algorithm/signal/filter/low_pass.hpp"

#include <cmath>

// 带通:
//   BandPass             一阶高通串一阶低通,直线代码,通带边缘最缓
//   SecondOrderBandPass  单个二阶节,RBJ 形式,中心频率可控、形状标准
namespace unimux::algorithm
{
struct BandPass
{
    // initial 表示当前原始输入的基线,不是带通输出。
    // 高通在恒定输入下的稳态输出是 0,所以第二级低通必须从 0 起步。
    BandPass(float low_hz, float high_hz, float initial = 0.0f)
        : high_pass_{low_hz, initial}, low_pass_{high_hz, 0.0f}
    {
        UNIMUX_ASSERT(low_hz > 0.0f);
        UNIMUX_ASSERT(high_hz > low_hz);
    }

    float update(float input, float dt)
    {
        return low_pass_.update(high_pass_.update(input, dt), dt);
    }

    // new_value 同样是输入基线:高通记住它,低通复位到 0
    void reset(float new_value)
    {
        high_pass_.reset(new_value);
        low_pass_.reset(0.0f);
    }

private:
    FirstOrderHighPass high_pass_;
    FirstOrderLowPass low_pass_;
};
// 二阶带通。固定采样率接口。low_hz / high_hz 就是数字域的两个 -3 dB 边界:
// 两个边界分别预畸变后在模拟域取 center = sqrt(low*high)、bandwidth = high - low,
// 因此两处增益精确为 0.707,峰值增益为 1(峰值频率略高于两边界在 Hz 上的几何中点)。
// 直流稳态输出恒为 0,没有初始输出参数。
struct SecondOrderBandPass
{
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

    float update(float input)
    {
        if (!std::isfinite(input))
        {
            return input;
        }
        last_output_ = biquad_.update(input);
        return last_output_;
    }

    // 稳态输出为 0,复位只清状态
    void reset()
    {
        biquad_.reset(0.0f);
        last_output_ = 0.0f;
    }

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

    void set_sample_rate(float sample_rate_hz)
    {
        set_parameters(sample_rate_hz, low_hz_, high_hz_);
    }

private:
    static void validate(float low_hz, float high_hz, float sample_rate_hz)
    {
        UNIMUX_ASSERT(high_hz * 2.0f < sample_rate_hz);
        UNIMUX_ASSERT(low_hz >= sample_rate_hz * BIQUAD_MIN_FREQUENCY_RATIO);
    }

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

    float sample_rate_hz_;
    float low_hz_;
    float high_hz_;
    Biquad biquad_;
    float last_output_{0.0f};
};
}    // namespace unimux::algorithm
