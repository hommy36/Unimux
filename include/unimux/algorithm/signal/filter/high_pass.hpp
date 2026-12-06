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
 * @brief unimux 库文件:include/unimux/algorithm/signal/filter/high_pass.hpp
================================================================================
 */
#pragma once
#include "unimux/algorithm/signal/filter/biquad.hpp"
#include "unimux/algorithm/math/math.hpp"
#include "unimux/core/assert.hpp"
#include <cmath>

// 高通滤波器集合:
//   FirstOrderHighPass  一阶,去掉直流
//   ButterworthHighPass 二阶,固定采样率,通带最大平坦
namespace unimux::algorithm
{
struct FirstOrderHighPass
{
    // initial 作为第一帧的输入历史,输出从 0 开始
    FirstOrderHighPass(float cutoff_hz, float initial = 0.0f)
        : last_input_{initial}, cutoff_hz_{cutoff_hz}
    {
        UNIMUX_ASSERT(std::isfinite(cutoff_hz) && cutoff_hz > 0.0f);
        UNIMUX_ASSERT(std::isfinite(initial));
    }

    // 非有限输入原样返回且不改状态
    // dt 非法(非有限或非正)时这一拍不推进,返回上一拍输出;时间源有效性由调用方判断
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

    // 修改截止频率。极点缓存随之失效,下一次 update 重算;状态保留。
    void set_cutoff(float cutoff_hz)
    {
        UNIMUX_ASSERT(std::isfinite(cutoff_hz) && cutoff_hz > 0.0f);
        cutoff_hz_ = cutoff_hz;
        has_alpha_ = false;
    }

    // 复位到"输入恒为 new_value 的初始时刻":输出 0,输入历史记为 new_value
    void reset(float new_value)
    {
        UNIMUX_ASSERT(std::isfinite(new_value));
        value_ = 0.0f;
        last_input_ = new_value;
    }

    float value_{0.0f};
    float last_input_;

private:
    // 极点位置 exp(-2*pi*fc*dt)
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

    float cutoff_hz_;
    float alpha_{0.0f};
    float last_dt_{0.0f};
    bool has_alpha_{false};
};

// 二阶巴特沃斯高通。固定采样率接口,直流增益为 0,奈奎斯特处增益为 1。
// 直流被阻断,稳态输出恒为 0,没有初始输出参数。
struct ButterworthHighPass
{
    ButterworthHighPass(float sample_rate_hz, float cutoff_hz)
        : sample_rate_hz_{sample_rate_hz}, cutoff_hz_{cutoff_hz}
    {
        UNIMUX_ASSERT(std::isfinite(sample_rate_hz) && sample_rate_hz > 0.0f);
        UNIMUX_ASSERT(std::isfinite(cutoff_hz) && cutoff_hz > 0.0f);
        validate(cutoff_hz, sample_rate_hz);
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

    void reset()
    {
        biquad_.reset(0.0f);
        last_output_ = 0.0f;
    }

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

    void set_sample_rate(float sample_rate_hz)
    {
        set_parameters(sample_rate_hz, cutoff_hz_);
    }

    void set_cutoff(float cutoff_hz)
    {
        set_parameters(sample_rate_hz_, cutoff_hz);
    }

private:
    static void validate(float cutoff_hz, float sample_rate_hz)
    {
        UNIMUX_ASSERT(cutoff_hz * 2.0f < sample_rate_hz);
        UNIMUX_ASSERT(cutoff_hz >= sample_rate_hz * BIQUAD_MIN_FREQUENCY_RATIO);
    }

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

    float sample_rate_hz_;
    float cutoff_hz_;
    Biquad biquad_;
    float last_output_{0.0f};
};
}    // namespace unimux::algorithm
