#ifndef FILTER_H
#define FILTER_H

#include <cstdint>

/*
 * 滤波器
 * 低通 (一阶 二阶巴特沃斯 二阶切比雪夫) 、陷波、高通;
 * 所有滤波器参数非法或初始化失败时 update() 直通,采样链路不中断。
 */

//========================== 滤波配置 ============================

typedef enum
{
    FILTER_DISABLED = 0,
    FILTER_LPF_FIRST_ORDER,     // 一阶低通
    FILTER_LPF_BUTTERWORTH,     // 二阶巴特沃斯低通
    FILTER_LPF_CHEBYSHEV,       // 二阶切比雪夫低通
    FILTER_HPF_BUTTERWORTH,     // 二阶巴特沃斯高通
    FILTER_NOTCH,               // 二阶陷波
} Filter_Type;

typedef struct Filter_Params
{
    uint8_t type = FILTER_DISABLED;   // Filter_Type
    float freq_hz = 0.0f;             // 截止频率(低通/高通)或中心频率(陷波),单位 Hz
    float sample_freq_hz = 0.0f;      // 采样频率,单位 Hz
    float quality_factor = 0.0f;      // 陷波品质因数 Q
    float chebyshev_ripple_db = 0.0f; // 切比雪夫通带波纹,单位 dB
} Filter_Params_S;

// 双二阶 IIR 基类, 直接2型;
class BiquadFilter
{
public:
    float update(float input);
    void reset(float initial_value = 0.0f);     // 复位到指定稳态值，避免启动阶跃

    bool is_ready() const;

protected:
    bool configure(float b0, float b1, float b2, float a1, float a2,
                   float initial_value);        // 由子类填入归一化系数
    void invalidate();                          // 清空系数与状态，回到未就绪

private:
    float b0_ = 0.0f;
    float b1_ = 0.0f;
    float b2_ = 0.0f;
    float a1_ = 0.0f;
    float a2_ = 0.0f;
    float w1_ = 0.0f;
    float w2_ = 0.0f;
    bool initialized_ = false;
};

//========================== 低通 ============================

// 一阶低通:系数 alpha = 1 - exp(-2*pi*fc/fs)
class FirstOrderLowPassFilter
{
public:
    bool init(float cutoff_freq_hz, float sample_freq_hz, float initial_value = 0.0f);

    float update(float input);                  // 输入一个样本，返回滤波结果
    void reset(float initial_value = 0.0f);     // 复位到指定稳态值

    bool is_ready() const;                      // 是否已成功初始化
    float get_alpha() const;

private:
    float alpha_ = 0.0f;
    float output_ = 0.0f;                       // 上一次输出，同时是滤波状态
    bool initialized_ = false;
};

// 二阶巴特沃斯低通:通带最大平坦,阻尼比 sqrt(2)/2
class ButterworthLowPassFilter : public BiquadFilter
{
public:
    bool init(float cutoff_freq_hz, float sample_freq_hz,
              float initial_value = 0.0f);
};

// 二阶切比雪夫 I 型低通:过渡带更陡, 但通带有波纹 ripple_db(常用起始值 0.5 或 1.0 dB)
class ChebyshevLowPassFilter : public BiquadFilter
{
public:
    bool init(float cutoff_freq_hz, float sample_freq_hz, float ripple_db,
              float initial_value = 0.0f);
};

//========================== 高通 ============================

// 二阶巴特沃斯高通:直流增益为 0(去零漂/重力分量用),奈奎斯特处增益为 1
class ButterworthHighPassFilter : public BiquadFilter
{
public:
    // initial_value 无意义:直流被阻断,稳态输出恒为 0,内部按 0 复位
    bool init(float cutoff_freq_hz, float sample_freq_hz);
};

//========================== 陷波 ============================

// 二阶 IIR 陷波:Q = 陷波中心频率 / -3 dB 阻带宽度,Q 越大陷波越窄
class NotchFilter : public BiquadFilter
{
public:
    bool init(float notch_freq_hz, float sample_freq_hz,
              float quality_factor, float initial_value = 0.0f);
};

//========================== 运行时统一入口 ============================

// 按 Filter_Params 选择滤波器;配置关闭或初始化失败时 update() 直通。
class RuntimeFilter
{
public:
    bool init(Filter_Params_S params);          // 初始化,非法参数返回 false 且保持直通
    void set_params(Filter_Params_S params);    // 运行时改配置(等效重新 init)

    float update(float input);
    void reset(float initial_value = 0.0f);

    bool is_ready() const;                      // 是否已成功初始化(含配置为关闭)
    bool is_enabled() const;                    // 是否真正启用滤波(就绪且非关闭)
    Filter_Params_S get_params() const;         // 当前生效的配置(持久化用)

private:
    Filter_Params_S params_;
    bool ready_ = false;

    FirstOrderLowPassFilter first_order_;
    ButterworthLowPassFilter butterworth_;
    ChebyshevLowPassFilter chebyshev_;
    ButterworthHighPassFilter highpass_;
    NotchFilter notch_;
};

#endif /* FILTER_H */
