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
 * @brief unimux 库文件:include/unimux/algorithm/signal/filter/low_pass.hpp
================================================================================
 */
#pragma once
#include "unimux/algorithm/signal/filter/biquad.hpp"
#include "unimux/algorithm/math/math.hpp"
#include "unimux/core/assert.hpp"
#include <cmath>

// 低通滤波器集合:
//   FirstOrderLowPass  一阶,系数按 dt 精确计算
//   ButterworthLowPass 二阶,固定采样率,通带最大平坦
//   ChebyshevLowPass   二阶 I 型,固定采样率,通带有纹波
//
// 二阶滤波器采用固定采样率接口:DF-II 的内部状态依赖系数,按 dt 重算系数后
// 沿用旧状态会让输出跳变。采样率变化必须走显式配置,并按上一拍输出重建稳态。
namespace unimux::algorithm
{
struct FirstOrderLowPass
{
    FirstOrderLowPass(float cutoff_hz, float initial = 0.0f)
        : value_{initial}, cutoff_hz_{cutoff_hz}
    {
        UNIMUX_ASSERT(std::isfinite(cutoff_hz) && cutoff_hz > 0.0f);
        UNIMUX_ASSERT(std::isfinite(initial));
    }

    // 非有限输入原样返回且不改状态,让上层看到异常值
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

    // 修改截止频率。alpha 缓存随之失效,下一次 update 重算;状态保留,输出连续。
    void set_cutoff(float cutoff_hz)
    {
        UNIMUX_ASSERT(std::isfinite(cutoff_hz) && cutoff_hz > 0.0f);
        cutoff_hz_ = cutoff_hz;
        has_alpha_ = false;
    }

    // 复位到指定值。稳态下立刻等于该值,不产生阶跃。
    void reset(float new_value)
    {
        UNIMUX_ASSERT(std::isfinite(new_value));
        value_ = new_value;
    }

    float value_;    // 当前输出,公开便于检查

private:
    // 精确系数 -expm1(-2*pi*fc*dt),比 dt/(rc+dt) 更接近模拟原型。
    // 用 expm1 而不是 1 - exp:后者在 x 很小时会因相消舍入成 0。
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

    float cutoff_hz_;
    float alpha_{0.0f};
    float last_dt_{0.0f};
    bool has_alpha_{false};
};

// 二阶巴特沃斯低通。双线性变换预畸变,直流增益为 1。
struct ButterworthLowPass
{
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

    float update(float input)
    {
        if (!std::isfinite(input))
        {
            return input;
        }
        last_output_ = biquad_.update(input);
        return last_output_;
    }

    void reset(float value)
    {
        UNIMUX_ASSERT(std::isfinite(value));
        biquad_.reset(value);
        last_output_ = value;
    }

    // 显式重配。按上一拍输出重建稳态,输出连续但会有过渡过程。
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
        const double b0 = k * k / denominator;

        biquad_.set_coefficients(static_cast<float>(b0), static_cast<float>(2.0 * b0),
                                 static_cast<float>(b0),
                                 static_cast<float>(2.0 * (k * k - 1.0) / denominator),
                                 static_cast<float>((1.0 - kSqrt2 * k + k * k) / denominator));
    }

    float sample_rate_hz_;
    float cutoff_hz_;
    Biquad biquad_;
    float last_output_{0.0f};
};

// 二阶切比雪夫 I 型低通。ripple_db 是通带波纹,常用 0.5 或 1.0 dB。
struct ChebyshevLowPass
{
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

    float update(float input)
    {
        if (!std::isfinite(input))
        {
            return input;
        }
        last_output_ = biquad_.update(input);
        return last_output_;
    }

    void reset(float value)
    {
        UNIMUX_ASSERT(std::isfinite(value));
        biquad_.reset(value);
        last_output_ = value;
    }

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
    static void validate(float cutoff_hz, float sample_rate_hz)
    {
        UNIMUX_ASSERT(cutoff_hz * 2.0f < sample_rate_hz);
        UNIMUX_ASSERT(cutoff_hz >= sample_rate_hz * BIQUAD_MIN_FREQUENCY_RATIO);
    }

    void configure()
    {
        constexpr double kPi = 3.14159265358979323846;
        const double k = std::tan(kPi * static_cast<double>(cutoff_hz_) /
                                  static_cast<double>(sample_rate_hz_));
        const double epsilon =
            std::sqrt(std::pow(10.0, static_cast<double>(ripple_db_) / 10.0) - 1.0);
        const double phi = 0.5 * std::asinh(1.0 / epsilon);
        const double sinh_phi = std::sinh(phi);
        const double q = std::sqrt(1.0 + 2.0 * sinh_phi * sinh_phi) / (2.0 * sinh_phi);
        const double denominator = 1.0 + k / q + k * k;
        const double b0 = k * k / denominator;

        biquad_.set_coefficients(static_cast<float>(b0), static_cast<float>(2.0 * b0),
                                 static_cast<float>(b0),
                                 static_cast<float>(2.0 * (k * k - 1.0) / denominator),
                                 static_cast<float>((1.0 - k / q + k * k) / denominator));
    }

    float sample_rate_hz_;
    float cutoff_hz_;
    float ripple_db_;
    Biquad biquad_;
    float last_output_{0.0f};
};
}    // namespace unimux::algorithm
