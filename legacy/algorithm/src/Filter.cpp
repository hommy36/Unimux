#include "Filter.h"

#include <cmath>

namespace
{
constexpr float PI_F = 3.14159265358979323846f;
constexpr float SQRT_2_F = 1.41421356237309504880f;
constexpr float MIN_DENOMINATOR = 1.0e-12f;

// 两个频率均为有限正数,且截止频率低于奈奎斯特频率
bool Valid_Frequency(float cutoff_freq_hz, float sample_freq_hz)
{
    return std::isfinite(cutoff_freq_hz) &&
           std::isfinite(sample_freq_hz) &&
           cutoff_freq_hz > 0.0f &&
           sample_freq_hz > 0.0f &&
           cutoff_freq_hz < sample_freq_hz * 0.5f;
}
}

//========================== 一阶低通 ============================

bool FirstOrderLowPassFilter::init(float cutoff_freq_hz,
                                   float sample_freq_hz,
                                   float initial_value)
{
    // 先回到直通状态,全部参数校验通过后再置位 initialized_
    initialized_ = false;
    alpha_ = 0.0f;
    output_ = 0.0f;

    if (!Valid_Frequency(cutoff_freq_hz, sample_freq_hz) ||
        !std::isfinite(initial_value))
    {
        return false;
    }

    // 平滑系数 alpha = 1 - exp(-2*pi*fc/fs)
    alpha_ = 1.0f - std::exp(-2.0f * PI_F * cutoff_freq_hz / sample_freq_hz);
    if (!std::isfinite(alpha_) || alpha_ <= 0.0f || alpha_ >= 1.0f)
    {
        alpha_ = 0.0f;
        return false;
    }

    output_ = initial_value;
    initialized_ = true;
    return true;
}

// 未初始化或输入非有限时原样直通,让异常值继续流向调用方的有效性检查
float FirstOrderLowPassFilter::update(float input)
{
    if (!initialized_ || !std::isfinite(input))
    {
        return input;
    }

    output_ += alpha_ * (input - output_);
    return output_;
}

void FirstOrderLowPassFilter::reset(float initial_value)
{
    output_ = std::isfinite(initial_value) ? initial_value : 0.0f;
}

bool FirstOrderLowPassFilter::is_ready() const
{
    return initialized_;
}

float FirstOrderLowPassFilter::get_alpha() const
{
    return alpha_;
}

//========================== 双二阶基类 ============================

bool BiquadFilter::configure(float b0, float b1, float b2,
                                    float a1, float a2,
                                    float initial_value)
{
    invalidate();

    // 系数由 tan(pi*fc/fs) 生成且 fc < fs/2 已由 init 保证,此处只校验初值
    if (!std::isfinite(initial_value))
    {
        return false;
    }

    b0_ = b0;
    b1_ = b1;
    b2_ = b2;
    a1_ = a1;
    a2_ = a2;
    initialized_ = true;
    reset(initial_value);
    return true;
}

void BiquadFilter::invalidate()
{
    b0_ = 0.0f;
    b1_ = 0.0f;
    b2_ = 0.0f;
    a1_ = 0.0f;
    a2_ = 0.0f;
    w1_ = 0.0f;
    w2_ = 0.0f;
    initialized_ = false;
}

// Direct Form II,仅 w1_、w2_ 两个中间状态;状态发散时用本次输入复位
float BiquadFilter::update(float input)
{
    if (!initialized_ || !std::isfinite(input))
    {
        return input;
    }

    const float w = input - a1_ * w1_ - a2_ * w2_;
    const float output = b0_ * w + b1_ * w1_ + b2_ * w2_;

    if (!std::isfinite(w) || !std::isfinite(output))
    {
        reset(input);
        return input;
    }

    w2_ = w1_;
    w1_ = w;
    return output;
}

// 令两个历史状态处于恒定输入的稳态,避免复位后的启动阶跃
void BiquadFilter::reset(float initial_value)
{
    w1_ = 0.0f;
    w2_ = 0.0f;

    if (!initialized_ || !std::isfinite(initial_value) || initial_value == 0.0f)
    {
        return;
    }

    const float dc_denominator = 1.0f + a1_ + a2_;
    if (std::fabs(dc_denominator) > MIN_DENOMINATOR)
    {
        const float steady_state = initial_value / dc_denominator;
        if (std::isfinite(steady_state))
        {
            w1_ = steady_state;
            w2_ = steady_state;
        }
    }
}

bool BiquadFilter::is_ready() const
{
    return initialized_;
}

//========================== 巴特沃斯 / 切比雪夫 ============================

// 双线性变换预畸变 k = tan(pi*fc/fs),二阶阻尼比 sqrt(2)/2
bool ButterworthLowPassFilter::init(float cutoff_freq_hz,
                                    float sample_freq_hz,
                                    float initial_value)
{
    if (!Valid_Frequency(cutoff_freq_hz, sample_freq_hz))
    {
        invalidate();
        return false;
    }

    const float k = std::tan(PI_F * cutoff_freq_hz / sample_freq_hz);
    const float denominator = 1.0f + SQRT_2_F * k + k * k;

    if (!std::isfinite(k) || !std::isfinite(denominator) ||
        std::fabs(denominator) <= MIN_DENOMINATOR)
    {
        invalidate();
        return false;
    }

    // 归一化系数,直流增益为 1
    const float b0 = k * k / denominator;
    const float b1 = 2.0f * b0;
    const float b2 = b0;
    const float a1 = 2.0f * (k * k - 1.0f) / denominator;
    const float a2 = (1.0f - SQRT_2_F * k + k * k) / denominator;

    return configure(b0, b1, b2, a1, a2, initial_value);
}

// 由波纹反解 epsilon,极点位置由 asinh 得到等效 Q,再按双线性变换展开
bool ChebyshevLowPassFilter::init(float cutoff_freq_hz,
                                  float sample_freq_hz,
                                  float ripple_db,
                                  float initial_value)
{
    if (!Valid_Frequency(cutoff_freq_hz, sample_freq_hz) ||
        !std::isfinite(ripple_db) || ripple_db <= 0.0f)
    {
        invalidate();
        return false;
    }

    const float k = std::tan(PI_F * cutoff_freq_hz / sample_freq_hz);
    const float epsilon = std::sqrt(std::pow(10.0f, ripple_db / 10.0f) - 1.0f);

    if (!std::isfinite(k) || !std::isfinite(epsilon) || epsilon <= 0.0f)
    {
        invalidate();
        return false;
    }

    // I 型切比雪夫极点分布在椭圆上,虚部由 asinh 决定
    const float phi = 0.5f * std::asinh(1.0f / epsilon);
    const float sinh_phi = std::sinh(phi);
    const float q_denominator = 2.0f * sinh_phi;

    if (!std::isfinite(sinh_phi) ||
        std::fabs(q_denominator) <= MIN_DENOMINATOR)
    {
        invalidate();
        return false;
    }

    // 等效品质因数,波纹越大 Q 越高
    const float q = std::sqrt(1.0f + 2.0f * sinh_phi * sinh_phi) /
                    q_denominator;
    const float denominator = 1.0f + k / q + k * k;

    if (!std::isfinite(q) || q <= 0.0f ||
        !std::isfinite(denominator) ||
        std::fabs(denominator) <= MIN_DENOMINATOR)
    {
        invalidate();
        return false;
    }

    // 归一化系数,直流增益为 1
    const float b0 = k * k / denominator;
    const float b1 = 2.0f * b0;
    const float b2 = b0;
    const float a1 = 2.0f * (k * k - 1.0f) / denominator;
    const float a2 = (1.0f - k / q + k * k) / denominator;

    return configure(b0, b1, b2, a1, a2, initial_value);
}

//========================== 高通 ============================

// 双线性变换预畸变 k = tan(pi*fc/fs),与低通同分母,分子换成 (1 - z^-1)^2
bool ButterworthHighPassFilter::init(float cutoff_freq_hz,
                                     float sample_freq_hz)
{
    if (!Valid_Frequency(cutoff_freq_hz, sample_freq_hz))
    {
        invalidate();
        return false;
    }

    const float k = std::tan(PI_F * cutoff_freq_hz / sample_freq_hz);
    const float denominator = 1.0f + SQRT_2_F * k + k * k;

    if (!std::isfinite(k) || !std::isfinite(denominator) ||
        std::fabs(denominator) <= MIN_DENOMINATOR)
    {
        invalidate();
        return false;
    }

    // 归一化系数,奈奎斯特增益为 1
    const float b0 = 1.0f / denominator;
    const float b1 = -2.0f * b0;
    const float b2 = b0;
    const float a1 = 2.0f * (k * k - 1.0f) / denominator;
    const float a2 = (1.0f - SQRT_2_F * k + k * k) / denominator;

    return configure(b0, b1, b2, a1, a2, 0.0f);
}

//========================== 陷波 ============================

// 标准二阶数字陷波器,全部系数除以 a0 后 a0 固定为 1
bool NotchFilter::init(float notch_freq_hz, float sample_freq_hz,
                       float quality_factor, float initial_value)
{
    if (!Valid_Frequency(notch_freq_hz, sample_freq_hz) ||
        !std::isfinite(quality_factor) || quality_factor <= 0.0f)
    {
        invalidate();
        return false;
    }

    // 中心角频率与带宽系数
    const float omega = 2.0f * PI_F * notch_freq_hz / sample_freq_hz;
    const float sin_omega = std::sin(omega);
    const float cos_omega = std::cos(omega);
    const float alpha = sin_omega / (2.0f * quality_factor);
    const float a0 = 1.0f + alpha;

    if (!std::isfinite(sin_omega) || !std::isfinite(cos_omega) ||
        !std::isfinite(alpha) || !std::isfinite(a0) ||
        std::fabs(a0) <= MIN_DENOMINATOR)
    {
        invalidate();
        return false;
    }

    const float b0 = 1.0f / a0;
    const float b1 = -2.0f * cos_omega / a0;
    const float b2 = 1.0f / a0;
    const float a1 = -2.0f * cos_omega / a0;
    const float a2 = (1.0f - alpha) / a0;

    return configure(b0, b1, b2, a1, a2, initial_value);
}

//========================== 运行时统一入口 ============================

bool RuntimeFilter::init(Filter_Params_S params)
{
    // 先按关闭处理,只有对应滤波器初始化成功才换类型
    params_.type = FILTER_DISABLED;
    ready_ = false;

    bool ok = false;
    switch (params.type)
    {
    case FILTER_DISABLED:
        ok = true;      // 关闭滤波是合法配置,直接判为就绪
        break;

    case FILTER_LPF_FIRST_ORDER:
        ok = first_order_.init(params.freq_hz, params.sample_freq_hz);
        break;

    case FILTER_LPF_BUTTERWORTH:
        ok = butterworth_.init(params.freq_hz, params.sample_freq_hz);
        break;

    case FILTER_LPF_CHEBYSHEV:
        ok = chebyshev_.init(params.freq_hz, params.sample_freq_hz,
                             params.chebyshev_ripple_db);
        break;

    case FILTER_HPF_BUTTERWORTH:
        ok = highpass_.init(params.freq_hz, params.sample_freq_hz);
        break;

    case FILTER_NOTCH:
        ok = notch_.init(params.freq_hz, params.sample_freq_hz,
                         params.quality_factor);
        break;

    default:
        break;          // 未知类型保持直通
    }

    if (!ok)
        return false;

    params_ = params;
    ready_ = true;
    return true;
}

void RuntimeFilter::set_params(Filter_Params_S params)
{
    init(params);   // 等效重新初始化
}

float RuntimeFilter::update(float input)
{
    if (!is_enabled())
        return input;

    switch (params_.type)
    {
    case FILTER_LPF_FIRST_ORDER:
        return first_order_.update(input);

    case FILTER_LPF_BUTTERWORTH:
        return butterworth_.update(input);

    case FILTER_LPF_CHEBYSHEV:
        return chebyshev_.update(input);

    case FILTER_HPF_BUTTERWORTH:
        return highpass_.update(input);

    case FILTER_NOTCH:
        return notch_.update(input);

    case FILTER_DISABLED:
    default:
        return input;
    }
}

void RuntimeFilter::reset(float initial_value)
{
    if (!is_enabled())
        return;

    switch (params_.type)
    {
    case FILTER_LPF_FIRST_ORDER:
        first_order_.reset(initial_value);
        break;

    case FILTER_LPF_BUTTERWORTH:
        butterworth_.reset(initial_value);
        break;

    case FILTER_LPF_CHEBYSHEV:
        chebyshev_.reset(initial_value);
        break;

    case FILTER_HPF_BUTTERWORTH:
        highpass_.reset(initial_value);
        break;

    case FILTER_NOTCH:
        notch_.reset(initial_value);
        break;

    case FILTER_DISABLED:
    default:
        break;
    }
}

bool RuntimeFilter::is_ready() const
{
    return ready_;
}

bool RuntimeFilter::is_enabled() const
{
    return ready_ && params_.type != FILTER_DISABLED;
}

Filter_Params_S RuntimeFilter::get_params() const
{
    return params_;
}
