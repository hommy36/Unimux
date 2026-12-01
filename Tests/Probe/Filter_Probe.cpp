// 四家姿态滤波器 vs 真值:四个内核(VQF / QuaternionEKF / 6D ESKF / Mahony)各构造两份,共 8 行。
// 每家的两份只差一个门控开关 —— 喂给 set_gate() 的 Accel_Gate_Params_S.enabled:
//   enabled=false 时 AccelGate::update() 恒返回 true,等于"不做门控",正好当对照。
// 门控本体(模长判据、迟滞、拒收统计)四家共用 Algorithm/AHRS/Inc/AccelGate.h 那一份,所以开关两档是同一口径。
// 真值 = 真实角速度双精度积分;零偏只加在测量上;加速度 = 体系重力 + 场景线性加速度。
//
// 编译说明:ESKF_6D 内核用到 <optional>,仓库自带的 MinGW 6.3 编不了,必须用 MSVC 2022。
//   cmake -S Tests/Probe -B build/Probe -G "Visual Studio 17 2022" -A x64
//   cmake --build build/Probe --config Release && build/Probe/Release/Filter_Probe.exe
// 源文件与 host 桩由 Tests/Probe/CMakeLists.txt 列出(四个后端的 .cpp + KalmanFilter/QuaternionMath + arm_math 桩)。
#include "AHRS_VQF.h"            // VQF 内核 + VQFParams(门控经 AccelGate 转发)

#include "AHRS_QuaternionEKF.h"  // QuaternionEKF 内核

#include "AHRS_6D_ESKF.h"        // ESKF_6D 内核 + Quaternion_F32(QuaternionMath.h)

#include "AccelGate.h"           // Accel_Gate_Params_S,四家共用那一份门控

#include "AHRS_Mahony.h"         // Mahony 内核 + Mahony_Params_S(门控经 AccelGate 转发)

#include <cmath>
#include <cstdint>
#include <cstdio>

namespace
{
constexpr double TS = 0.005;        // 200 Hz
constexpr double G = 9.80665;
constexpr double PI = 3.14159265358979323846;
constexpr double RAD2DEG = 180.0 / PI;

//========================== 四元数工具(全双精度) ==========================

void quat_mul(const double a[4], const double b[4], double out[4])
{
    out[0] = a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3];
    out[1] = a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2];
    out[2] = a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1];
    out[3] = a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0];
}

void quat_conj(const double q[4], double out[4])
{
    out[0] = q[0]; out[1] = -q[1]; out[2] = -q[2]; out[3] = -q[3];
}

void quat_normalize(double q[4])
{
    const double n = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    for (int i = 0; i < 4; i++) q[i] /= n;
}

void quat_rotate(const double q[4], const double v[3], double out[3])
{
    const double t[4] = {0.0, v[0], v[1], v[2]};
    double tmp[4], res[4], qc[4];
    quat_mul(q, t, tmp);
    quat_conj(q, qc);
    quat_mul(tmp, qc, res);
    out[0] = res[1]; out[1] = res[2]; out[2] = res[3];
}

void integrate_truth(double q[4], const double rate[3], double dt)
{
    const double w[4] = {0.0, rate[0], rate[1], rate[2]};
    double dq[4];
    quat_mul(q, w, dq);
    for (int i = 0; i < 4; i++) q[i] += 0.5 * dq[i] * dt;
    quat_normalize(q);
}

void gravity_body(const double q[4], const double linear[3], double out[3])
{
    const double g_earth[3] = {0.0, 0.0, G};
    double qc[4];
    quat_conj(q, qc);
    quat_rotate(qc, g_earth, out);
    out[0] += linear[0]; out[1] += linear[1]; out[2] += linear[2];
}

double total_error_deg(const double q_filter[4], const double q_truth[4])
{
    double dot = q_filter[0] * q_truth[0] + q_filter[1] * q_truth[1] +
                 q_filter[2] * q_truth[2] + q_filter[3] * q_truth[3];
    if (dot < 0.0) dot = -dot;
    if (dot > 1.0) dot = 1.0;
    return 2.0 * std::acos(dot) * RAD2DEG;
}

double inclination_error_deg(const double q_filter[4], const double q_truth[4])
{
    const double up_earth[3] = {0.0, 0.0, 1.0};
    double qf_c[4], qt_c[4], up_f[3], up_t[3];
    quat_conj(q_filter, qf_c);
    quat_conj(q_truth, qt_c);
    quat_rotate(qf_c, up_earth, up_f);
    quat_rotate(qt_c, up_earth, up_t);
    double dot = up_f[0] * up_t[0] + up_f[1] * up_t[1] + up_f[2] * up_t[2];
    if (dot > 1.0) dot = 1.0;
    if (dot < -1.0) dot = -1.0;
    return std::acos(dot) * RAD2DEG;
}

//========================== 场景 ==========================

enum class Mode
{
    MultiAxis,
    PureYaw,
    Static,
    Spin,
    Translate,
    RobotCycle,   // 机器人工况:静止/平动加速/旋转/间歇旋转 多次切换(周期 4 s)
    Lift,         // 纯竖直方向 ±3 m/s²(方向与重力一致,只有模长判据能察觉)
    Recovery,     // 自锁场景:2~12 s 持续横向 4 m/s²(门关+零偏漂移姿态),12 s 后恢复静止干净的 g
    Translate15,  // 世界系平动 1.5 m/s²:落在 12° 门限的横向阈值(2.08 m/s²)以内,用来验门控边界
    Translate10,  // 世界系平动 1.0 m/s²:更靠门内
};

void true_rate(Mode mode, double t, double out[3])
{
    switch (mode)
    {
    case Mode::MultiAxis:
        out[0] = 2.5 * std::sin(2.0 * PI * 0.4 * t);
        out[1] = 2.0 * std::cos(2.0 * PI * 0.3 * t);
        out[2] = 3.0 * std::sin(2.0 * PI * 0.2 * t);
        break;
    case Mode::PureYaw:
        out[0] = 0.0; out[1] = 0.0; out[2] = 1.0;
        break;
    case Mode::Spin:
        out[0] = 0.0; out[1] = 0.0; out[2] = 6.0;
        break;
    case Mode::RobotCycle:
    {
        const double tc = std::fmod(t, 4.0);
        out[0] = 0.0; out[1] = 0.0; out[2] = 0.0;
        if (tc >= 1.0 && tc < 2.0)      out[2] = 3.0;
        else if (tc >= 3.5)             out[2] = -4.0;
        break;
    }
    default:
        out[0] = 0.0; out[1] = 0.0; out[2] = 0.0;
        break;
    }
}

void linear_body(Mode mode, double t, const double q_true[4], double out[3])
{
    out[0] = 0.0; out[1] = 0.0; out[2] = 0.0;
    if (mode == Mode::Spin)
    {
        out[0] = -3.6;    // ω²r = 6²*0.1
    }
    else if ((mode == Mode::Translate || mode == Mode::Translate15 || mode == Mode::Translate10) && t < 2.0)
    {
        double amp = 3.0;
        if (mode == Mode::Translate15) amp = 1.5;
        if (mode == Mode::Translate10) amp = 1.0;

        const double a_world[3] = {amp, 0.0, 0.0};
        double qc[4];
        quat_conj(q_true, qc);
        quat_rotate(qc, a_world, out);
    }
    else if (mode == Mode::Recovery)
    {
        const double a_world[3] = {((t >= 2.0) && (t < 12.0)) ? 4.0 : 0.0, 0.0, 0.0};
        double qc[4];
        quat_conj(q_true, qc);
        quat_rotate(qc, a_world, out);
    }
    else if (mode == Mode::Lift)
    {
        out[2] = 3.0 * std::sin(2.0 * PI * 1.0 * t);   // 沿重力方向的加速度,体系/地球系同向
    }
    else if (mode == Mode::RobotCycle)
    {
        const double tc = std::fmod(t, 4.0);
        double a_world[3] = {0.0, 0.0, 0.0};
        if (tc >= 1.0 && tc < 2.0)        { a_world[0] = 2.0; a_world[1] = 1.5; }
        else if (tc >= 2.0 && tc < 2.5)   { a_world[0] = 2.0; }
        double qc[4];
        quat_conj(q_true, qc);
        quat_rotate(qc, a_world, out);
    }
}

//========================== 传感器噪声(ICM-45686 标称) ==========================

// 陀螺 3.8 mdps/√Hz → 6.63e-5 rad/s/√Hz,400 Hz 带宽 → RMS
constexpr double kGyroNoiseRms = 6.632e-5 * 20.0;     // rad/s (√400)
// 加速度 70 µg/√Hz → 6.87e-4 m/s²/√Hz,200 Hz 带宽 → RMS
constexpr double kAccelNoiseRms = 6.865e-4 * 14.142;   // m/s² (√200)
constexpr double kGyroLsb = 2000.0 * 0.017453292519943295 / 32768.0;   // ±2000 dps / 16 bit
constexpr double kAccelLsb = 16.0 * 9.80665 / 32768.0;                 // ±16 g / 16 bit

// 确定性高斯噪声(xorshift + Box-Muller),保证每次跑结果可复现
struct NoiseGen
{
    uint32_t state = 0x1234567u;

    float uniform()
    {
        state ^= state << 13;
        state ^= state >> 17;
        state ^= state << 5;
        return static_cast<float>(state >> 8) / 16777216.0f;   // [0,1)
    }

    float gauss()
    {
        const float u1 = (uniform() < 1.0e-7f) ? 1.0e-7f : uniform();
        const float u2 = uniform();
        return std::sqrt(-2.0f * std::log(u1)) * std::cos(6.28318530718f * u2);
    }
};


// ESKF_6D 的 ZARU(按主线 AHRS 的做法):静止窗内取陀螺 Z 均值,当 Z 零偏喂给内核
struct Zaru_Ref
{
    void update(ESKF_6D &eskf, const float gyro[3], const float accel[3], float dt_s)
    {
        gyro_z_sum_ += gyro[2];
        gyro_sq_sum_ += (gyro[0] * gyro[0]) + (gyro[1] * gyro[1]) + (gyro[2] * gyro[2]);
        accel_sum_[0] += accel[0]; accel_sum_[1] += accel[1]; accel_sum_[2] += accel[2];
        count_++;
        window_time_s_ += dt_s;
        if (window_time_s_ < 0.05f)
        {
            return;
        }
        const float inv_n = 1.0f / static_cast<float>(count_);
        const float gyro_z_mean = gyro_z_sum_ * inv_n;
        const float gyro_rms = std::sqrt(std::fmax(gyro_sq_sum_ * inv_n, 0.0f));
        float accel_dev = 0.0f;
        float accel_norm = 0.0f;
        for (int i = 0; i < 3; i++)
        {
            const float mean = accel_sum_[i] * inv_n;
            accel_dev += std::fabs(mean);
            accel_norm += mean * mean;
        }
        accel_norm = std::sqrt(accel_norm);
        const bool is_quiet = (std::fabs(gyro_z_mean) <= 0.01f) && (gyro_rms <= 0.02f) &&
                              (std::fabs(accel_norm - 9.80665f) / 9.80665f <= 0.02f);
        if (is_quiet)
        {
            rest_time_s_ += window_time_s_;
            if (rest_time_s_ >= 0.5f)
            {
                (void)eskf.set_external_z_gyro_bias(gyro_z_mean);
                write_count_++;
            }
        }
        else
        {
            rest_time_s_ = 0.0f;
        }
        gyro_z_sum_ = 0.0f; gyro_sq_sum_ = 0.0f; accel_sum_[0] = accel_sum_[1] = accel_sum_[2] = 0.0f;
        count_ = 0U; window_time_s_ = 0.0f;
    }
    uint32_t write_count_ = 0U;
private:
    float gyro_z_sum_ = 0.0f;
    float gyro_sq_sum_ = 0.0f;
    float accel_sum_[3] = {0.0f, 0.0f, 0.0f};
    float rest_time_s_ = 0.0f;
    float window_time_s_ = 0.0f;
    uint32_t count_ = 0U;
};

//========================== 滤波器组 ==========================

VQFParams default_vqf_params()
{
    VQFParams params;
    params.restFilterTau = 0.3f;
    params.restMinT = 0.2f;
    return params;
}

// 门限按"允许的横向加速度"给值:θ = atan(a_lat/g)。默认 12° 对应 2.08 m/s²,1 m/s² 对应 5.82°
Accel_Gate_Params_S gate_for_lateral(double lateral_mps2)
{
    Accel_Gate_Params_S params;
    params.limit_angle_rad = static_cast<float>(std::atan(lateral_mps2 / G));
    return params;
}

// 门控关档:只把 enabled 置 false,门限/重力沿用开档的值,两档的差别就只有这一个开关
Accel_Gate_Params_S gate_disabled(const Accel_Gate_Params_S &params)
{
    Accel_Gate_Params_S disabled = params;
    disabled.enabled = false;
    return disabled;
}

struct Metrics
{
    double incl_max = 0.0;
    double incl_fin = 0.0;
    double total_max = 0.0;
    double total_fin = 0.0;
    double bias_err = 0.0;
};

struct RunConfig
{
    VQFParams vqf_params = VQFParams();
    float mahony_kp = 0.5f;                // Mahony 比例增益(旧实现里硬编码 0.5)
    float mahony_ki = 0.05f;
    float ekf_accel_noise = 10000000.0f;   // 你的 QuaternionEKF:结构体默认 1e7,F4 原配置是 1000
    bool enable_noise = true;              // 是否注入 ICM-45686 标称噪声
    double accel_scale_error = 0.0;        // 加速度计刻度误差(1.0 = 100%)
    bool enable_zaru = false;              // 是否给 ESKF_6D 配 ZARU(主线 AHRS 里是有的)
    Accel_Gate_Params_S gate_params = Accel_Gate_Params_S();   // 门控参数(enabled=false 即门控关档,四家共用)
};

struct Filters
{
    explicit Filters(const RunConfig &cfg)
        : vqf_off(cfg.vqf_params, static_cast<vqf_real_t>(TS)),
          vqf_on(cfg.vqf_params, static_cast<vqf_real_t>(TS))
    {
        // 每家的两份共用同一套参数,只差喂进 set_gate 的 enabled
        vqf_off.set_gate(gate_disabled(cfg.gate_params));
        vqf_on.set_gate(cfg.gate_params);

        QuaternionEKF_Config_S ekf_cfg = {};
        ekf_cfg.accel_measure_noise = cfg.ekf_accel_noise;
        const float bias0[3] = {0.0f, 0.0f, 0.0f};
        const float quat0[4] = {1.0f, 0.0f, 0.0f, 0.0f};
        qekf_off.init(ekf_cfg, bias0, quat0);
        qekf_off.set_gate(gate_disabled(cfg.gate_params));
        qekf_on.init(ekf_cfg, bias0, quat0);
        qekf_on.set_gate(cfg.gate_params);

        Mahony_Params_S mahony_params;
        mahony_params.kp = cfg.mahony_kp;
        mahony_params.ki = cfg.mahony_ki;
        const float mahony_q0[4] = {1.0f, 0.0f, 0.0f, 0.0f};
        mahony_off.init(mahony_params, mahony_q0);
        mahony_off.set_gate(gate_disabled(cfg.gate_params));
        mahony_on.init(mahony_params, mahony_q0);
        mahony_on.set_gate(cfg.gate_params);
    }

    VQF vqf_off;                          // 门控关(AccelGate 恒返回 true,当对照)
    VQF vqf_on;
    QuaternionEKF qekf_off;
    QuaternionEKF qekf_on;
    ESKF_6D eskf_off;                     // 内核在 run() 里 init(需要 ESKF_Params_S),构造只备好对象
    ESKF_6D eskf_on;
    ESKF_Output_S eskf_off_output;
    ESKF_Output_S eskf_on_output;
    Mahony mahony_off;                    // 门控关(AccelGate 恒返回 true,当对照);内核在构造函数体里 init
    Mahony mahony_on;
    Metrics m_vqf_off;
    Metrics m_vqf_on;
    Metrics m_qekf_off;
    Metrics m_qekf_on;
    Metrics m_eskf_off;
    Metrics m_eskf_on;
    Metrics m_mahony_off;
    Metrics m_mahony_on;
};

void accumulate(Metrics &m, const double q_filter[4], const double q_truth[4])
{
    const double incl = inclination_error_deg(q_filter, q_truth);
    const double total = total_error_deg(q_filter, q_truth);
    if (incl > m.incl_max) m.incl_max = incl;
    if (total > m.total_max) m.total_max = total;
    m.incl_fin = incl;
    m.total_fin = total;
}

void print_row(const char *label, const Metrics &m, bool has_bias)
{
    std::printf("    %-22s 倾角 %6.2f/%6.2f  总 %6.2f/%6.2f", label, m.incl_max, m.incl_fin, m.total_max, m.total_fin);
    if (has_bias)
    {
        std::printf("  零偏 %.1e", m.bias_err);
    }
    std::printf("\n");
}

// 跑一个场景,8 行滤波器吃同一组数据
void run(Mode mode, uint32_t samples, const double bias[3], double linear_amp,
         double rest_s, double warmup_s, const char *name, const RunConfig &cfg = RunConfig())
{
    Filters fs(cfg);
    NoiseGen noise;
    Zaru_Ref zaru;
    double bias_walk[3] = {0.0, 0.0, 0.0};   // 陀螺零偏随机游走(ESKF_6D 内核参数默认 8e-6 (rad/s)/√Hz)

    // 6D ESKF:姿态给真值初值,零偏初值 0;两份共用同一套参数与门限,只差门控开关
    ESKF_Params_S eskf_params;
    eskf_params.dt_s = static_cast<float>(TS);
    const Quaternion_F32 q_init = {1.0f, 0.0f, 0.0f, 0.0f};
    const float eskf_bias0[3] = {0.0f, 0.0f, 0.0f};
    fs.eskf_off.init(eskf_params, q_init, eskf_bias0);
    fs.eskf_off.set_gate(gate_disabled(cfg.gate_params));
    fs.eskf_on.init(eskf_params, q_init, eskf_bias0);
    fs.eskf_on.set_gate(cfg.gate_params);

    double q_true[4] = {1.0, 0.0, 0.0, 0.0};

    uint32_t truth_rest_count = 0;
    uint32_t vqf_rest_count = 0;
    uint32_t eskf_gate_trust_count = 0;
    uint32_t observed_count = 0;

    for (uint32_t i = 0; i < samples; i++)
    {
        const double t = static_cast<double>(i) * TS;

        double rate[3];
        if (t < rest_s)
        {
            rate[0] = 0.0; rate[1] = 0.0; rate[2] = 0.0;
        }
        else
        {
            true_rate(mode, t, rate);
        }

        double gyro[3] = {rate[0] + bias[0], rate[1] + bias[1], rate[2] + bias[2]};
        if (cfg.enable_noise)
        {
            for (int i = 0; i < 3; i++)
            {
                bias_walk[i] += 8.0e-6 * std::sqrt(TS) * static_cast<double>(noise.gauss());
                gyro[i] += bias_walk[i];
            }
        }

        double linear[3];
        linear_body(mode, t, q_true, linear);
        if (linear_amp > 0.0)
        {
            linear[0] += linear_amp * std::sin(2.0 * PI * 1.0 * t);
            linear[1] += linear_amp * std::cos(2.0 * PI * 1.0 * t);
        }

        double acc[3];
        gravity_body(q_true, linear, acc);
        if (cfg.accel_scale_error != 0.0)
        {
            for (int i = 0; i < 3; i++)
            {
                acc[i] *= (1.0 + cfg.accel_scale_error);
            }
        }

        // 标称噪声(ICM-45686 数据手册):陀螺 3.8 mdps/√Hz、加速度 70 µg/√Hz,
        // ODR 1600 Hz、陀螺 LPF ODR/4(400 Hz)、加速度 LPF ODR/8(200 Hz) → 噪声 RMS;
        // 再按 ±2000 dps / ±16 g 的 16 位量化加量化噪声
        if (cfg.enable_noise)
        {
            for (int i = 0; i < 3; i++)
            {
                gyro[i] += kGyroNoiseRms * static_cast<double>(noise.gauss());
                acc[i] += kAccelNoiseRms * static_cast<double>(noise.gauss());
                gyro[i] = std::round(gyro[i] / kGyroLsb) * kGyroLsb;
                acc[i] = std::round(acc[i] / kAccelLsb) * kAccelLsb;
            }
        }

        const vqf_real_t gyro_v[3] = {static_cast<vqf_real_t>(gyro[0]), static_cast<vqf_real_t>(gyro[1]), static_cast<vqf_real_t>(gyro[2])};
        const vqf_real_t acc_v[3] = {static_cast<vqf_real_t>(acc[0]), static_cast<vqf_real_t>(acc[1]), static_cast<vqf_real_t>(acc[2])};
        const float gyro_f[3] = {static_cast<float>(gyro[0]), static_cast<float>(gyro[1]), static_cast<float>(gyro[2])};
        const float acc_f[3] = {static_cast<float>(acc[0]), static_cast<float>(acc[1]), static_cast<float>(acc[2])};

        fs.vqf_off.update(gyro_v, acc_v);

        fs.vqf_on.update(gyro_v, acc_v);

        fs.qekf_off.update(gyro_f, acc_f, static_cast<float>(TS));

        fs.qekf_on.update(gyro_f, acc_f, static_cast<float>(TS));

        fs.eskf_off.predict(gyro_f, static_cast<float>(TS));
        fs.eskf_off.update(acc_f, fs.eskf_off_output, static_cast<float>(TS));

        fs.eskf_on.predict(gyro_f, static_cast<float>(TS));
        fs.eskf_on.update(acc_f, fs.eskf_on_output, static_cast<float>(TS));

        if (cfg.enable_zaru)
        {
            // ZARU 只作用在 ESKF_6D 两份上,两个内核各喂一次(各写各的 Z 轴零偏)
            zaru.update(fs.eskf_off, gyro_f, acc_f, static_cast<float>(TS));
            zaru.update(fs.eskf_on, gyro_f, acc_f, static_cast<float>(TS));
        }

        fs.mahony_off.update(gyro_f, acc_f, static_cast<float>(TS));

        fs.mahony_on.update(gyro_f, acc_f, static_cast<float>(TS));

        integrate_truth(q_true, rate, TS);

        {
            const bool is_truth_rest = (rate[0] == 0.0) && (rate[1] == 0.0) && (rate[2] == 0.0) &&
                                       (linear[0] == 0.0) && (linear[1] == 0.0) && (linear[2] == 0.0);
            if (is_truth_rest)
            {
                truth_rest_count++;
                if (fs.vqf_off.getRestDetected()) vqf_rest_count++;
                if (!fs.eskf_on.is_gate_active()) eskf_gate_trust_count++;   // 新门控没有 quiet 标志位,用"当前未关门"当可信
            }
            observed_count++;
        }

        if (t < warmup_s)
        {
            continue;
        }

        vqf_real_t q_vqf_off[4] = {};
        fs.vqf_off.getQuat6D(q_vqf_off);
        const double qv_off[4] = {q_vqf_off[0], q_vqf_off[1], q_vqf_off[2], q_vqf_off[3]};

        vqf_real_t q_vqf_on[4] = {};
        fs.vqf_on.getQuat6D(q_vqf_on);
        const double qv_on[4] = {q_vqf_on[0], q_vqf_on[1], q_vqf_on[2], q_vqf_on[3]};

        float q_qekf_off[4] = {};
        fs.qekf_off.get_quaternion(q_qekf_off);
        const double qe_off[4] = {q_qekf_off[0], q_qekf_off[1], q_qekf_off[2], q_qekf_off[3]};

        float q_qekf_on[4] = {};
        fs.qekf_on.get_quaternion(q_qekf_on);
        const double qe_on[4] = {q_qekf_on[0], q_qekf_on[1], q_qekf_on[2], q_qekf_on[3]};

        const double qs_off[4] = {fs.eskf_off_output.quaternion.w, fs.eskf_off_output.quaternion.x,
                                  fs.eskf_off_output.quaternion.y, fs.eskf_off_output.quaternion.z};

        const double qs_on[4] = {fs.eskf_on_output.quaternion.w, fs.eskf_on_output.quaternion.x,
                                 fs.eskf_on_output.quaternion.y, fs.eskf_on_output.quaternion.z};

        float q_mahony_off[4] = {};
        fs.mahony_off.get_quaternion(q_mahony_off);
        const double qm_off[4] = {q_mahony_off[0], q_mahony_off[1], q_mahony_off[2], q_mahony_off[3]};

        float q_mahony_on[4] = {};
        fs.mahony_on.get_quaternion(q_mahony_on);
        const double qm_on[4] = {q_mahony_on[0], q_mahony_on[1], q_mahony_on[2], q_mahony_on[3]};

        accumulate(fs.m_vqf_off, qv_off, q_true);
        accumulate(fs.m_vqf_on, qv_on, q_true);
        accumulate(fs.m_qekf_off, qe_off, q_true);
        accumulate(fs.m_qekf_on, qe_on, q_true);
        accumulate(fs.m_eskf_off, qs_off, q_true);
        accumulate(fs.m_eskf_on, qs_on, q_true);
        accumulate(fs.m_mahony_off, qm_off, q_true);
        accumulate(fs.m_mahony_on, qm_on, q_true);
    }

    vqf_real_t bias_vqf_off[3] = {};
    fs.vqf_off.getBiasEstimate(bias_vqf_off);
    fs.m_vqf_off.bias_err = std::sqrt(std::pow(bias_vqf_off[0] - bias[0], 2.0) +
                                      std::pow(bias_vqf_off[1] - bias[1], 2.0) +
                                      std::pow(bias_vqf_off[2] - bias[2], 2.0));

    vqf_real_t bias_vqf_on[3] = {};
    fs.vqf_on.getBiasEstimate(bias_vqf_on);
    fs.m_vqf_on.bias_err = std::sqrt(std::pow(bias_vqf_on[0] - bias[0], 2.0) +
                                     std::pow(bias_vqf_on[1] - bias[1], 2.0) +
                                     std::pow(bias_vqf_on[2] - bias[2], 2.0));

    float bias_qekf_off[3] = {};
    fs.qekf_off.get_gyro_bias(bias_qekf_off);
    fs.m_qekf_off.bias_err = std::sqrt(std::pow(bias_qekf_off[0] - bias[0], 2.0) +
                                       std::pow(bias_qekf_off[1] - bias[1], 2.0) +
                                       std::pow(bias_qekf_off[2] - bias[2], 2.0));

    float bias_qekf_on[3] = {};
    fs.qekf_on.get_gyro_bias(bias_qekf_on);
    fs.m_qekf_on.bias_err = std::sqrt(std::pow(bias_qekf_on[0] - bias[0], 2.0) +
                                      std::pow(bias_qekf_on[1] - bias[1], 2.0) +
                                      std::pow(bias_qekf_on[2] - bias[2], 2.0));

    fs.m_eskf_off.bias_err = std::sqrt(
        std::pow(fs.eskf_off_output.gyro_bias_rads[0] - bias[0], 2.0) +
        std::pow(fs.eskf_off_output.gyro_bias_rads[1] - bias[1], 2.0) +
        std::pow(fs.eskf_off_output.gyro_bias_rads[2] - bias[2], 2.0));

    fs.m_eskf_on.bias_err = std::sqrt(
        std::pow(fs.eskf_on_output.gyro_bias_rads[0] - bias[0], 2.0) +
        std::pow(fs.eskf_on_output.gyro_bias_rads[1] - bias[1], 2.0) +
        std::pow(fs.eskf_on_output.gyro_bias_rads[2] - bias[2], 2.0));

    std::printf("%s\n", name);
    print_row("VQF(门控关)", fs.m_vqf_off, true);
    std::printf("    %-22s 加速度被拒比例 %4.1f%%\n", "", 100.0 * fs.vqf_off.get_gate_reject_ratio());
    print_row("VQF+门控", fs.m_vqf_on, true);
    std::printf("    %-22s 加速度被拒比例 %4.1f%%\n", "", 100.0 * fs.vqf_on.get_gate_reject_ratio());
    print_row("QuaternionEKF(门控关)", fs.m_qekf_off, true);
    std::printf("    %-22s 加速度被拒比例 %4.1f%%\n", "", 100.0 * fs.qekf_off.get_gate_reject_ratio());
    print_row("QuaternionEKF+门控", fs.m_qekf_on, true);
    std::printf("    %-22s 加速度被拒比例 %4.1f%%\n", "", 100.0 * fs.qekf_on.get_gate_reject_ratio());
    print_row("6D ESKF(门控关)", fs.m_eskf_off, true);
    std::printf("    %-22s 加速度被拒比例 %4.1f%%\n", "", 100.0 * fs.eskf_off.get_gate_reject_ratio());
    print_row("6D ESKF+门控", fs.m_eskf_on, true);
    std::printf("    %-22s 加速度被拒比例 %4.1f%%\n", "", 100.0 * fs.eskf_on.get_gate_reject_ratio());
    print_row("Mahony(门控关)", fs.m_mahony_off, false);
    print_row("Mahony+门控", fs.m_mahony_on, false);
    std::printf("    %-22s 加速度被拒比例 %4.1f%%\n", "", 100.0 * fs.mahony_on.get_gate_reject_ratio());
    if (truth_rest_count > 0U)
    {
        std::printf("    静止判定命中(真值静止 %u 样本): VQF %5.1f%%  ESKF_6D+门控可信 %5.1f%%\n",
                    truth_rest_count,
                    100.0 * static_cast<double>(vqf_rest_count) / static_cast<double>(truth_rest_count),
                    100.0 * static_cast<double>(eskf_gate_trust_count) / static_cast<double>(truth_rest_count));
    }
    (void)observed_count;
}
}

int main()
{
    const double no_bias[3] = {0.0, 0.0, 0.0};
    const double small_bias[3] = {0.006, -0.004, 0.003};    // 模长 0.0078 rad/s
    const double large_bias[3] = {0.02, -0.015, 0.01};      // 模长 0.0257 rad/s
    const double small_bias_no_z[3] = {0.006, -0.004, 0.0};

    std::printf("== 四家滤波器 × 门控开/关(共 8 行)vs 真值(200 Hz;倾角/总姿态取 max/fin,单位 °;开头 1 s 静止对准) ==\n\n");

    std::printf("---- 机器人循环工况(静止/平动+旋转/只平动/只旋转,每 4 s 一轮,共 40 s)----\n");
    run(Mode::RobotCycle, 8000U, small_bias, 0.0, 1.0, 1.0, "[1] 循环 40 s,三轴零偏(含 Z)");

    RunConfig with_zaru;
    with_zaru.enable_zaru = true;
    run(Mode::RobotCycle, 8000U, small_bias, 0.0, 1.0, 1.0, "[3] 同上,ESKF_6D 带 ZARU", with_zaru);
    run(Mode::Static, 6000U, small_bias, 0.0, 0.0, 0.0, "[4] 静止 30 s 小零偏,ESKF_6D 带 ZARU", with_zaru);

    RunConfig low_noise;
    low_noise.ekf_accel_noise = 1000.0f;   // F4 原配置
    run(Mode::RobotCycle, 8000U, small_bias_no_z, 0.0, 1.0, 1.0, "[2] 同上,你的 EKF 量测噪声 1000", low_noise);


    std::printf("\n---- 加速度刻度误差 1%% 下的门控(重力参考由外部给入) ----\n");
    RunConfig cfg_scale;
    cfg_scale.accel_scale_error = 0.01;
    run(Mode::RobotCycle, 8000U, small_bias, 0.0, 1.0, 1.0, "[K1] 循环:刻度误差 0%", RunConfig());
    run(Mode::RobotCycle, 8000U, small_bias, 0.0, 1.0, 1.0, "[K2] 循环:刻度误差 1%", cfg_scale);
    run(Mode::Translate, 1600U, no_bias, 0.0, 1.0, 1.0, "[K3] 平动3:刻度误差 1%", cfg_scale);

    std::printf("\n---- 静止/零偏 ----\n");
    run(Mode::Static, 6000U, small_bias, 0.0, 0.0, 0.0, "[3] 静止 30 s + 小零偏");
    run(Mode::Static, 6000U, large_bias, 0.0, 0.0, 0.0, "[4] 静止 30 s + 大零偏");

    std::printf("\n---- 动态 ----\n");
    run(Mode::MultiAxis, 1400U, small_bias, 0.0, 1.0, 1.0, "[5] 多轴旋转 + 小零偏");
    run(Mode::MultiAxis, 1400U, no_bias, 3.0, 1.0, 1.0, "[6] 旋转 + 线加 3 m/s²");
    run(Mode::MultiAxis, 1400U, no_bias, 6.0, 1.0, 1.0, "[7] 旋转 + 线加 6 m/s²");
    run(Mode::Spin, 2000U, no_bias, 0.0, 1.0, 1.0, "[8] 稳态旋转(向心 3.6 m/s²)");
    run(Mode::Translate, 1600U, no_bias, 0.0, 1.0, 1.0, "[9] 世界系平动 3 m/s²");

    std::printf("\n---- 门控边界:平动幅度(12° 门限的横向阈值 = g·tan12° = 2.08 m/s²)----\n");
    run(Mode::Translate, 1600U, no_bias, 0.0, 1.0, 1.0, "[B1] 平动 3 m/s²(门外)");
    run(Mode::Translate15, 1600U, no_bias, 0.0, 1.0, 1.0, "[B2] 平动 1.5 m/s²(门内)");
    run(Mode::Translate15, 1600U, no_bias, 0.0, 1.0, 1.0, "[B3] 平动 1.5 m/s² + 刻度误差 1%", cfg_scale);
    run(Mode::Translate10, 1600U, no_bias, 0.0, 1.0, 1.0, "[B4] 平动 1 m/s²(门内)");
    run(Mode::Translate10, 1600U, no_bias, 0.0, 1.0, 1.0, "[B5] 平动 1 m/s² + 刻度误差 1%", cfg_scale);

    std::printf("\n---- 门限按横向 1.0 m/s² 给值(θ = 5.82°,竖直阈值降到 0.051 m/s²) ----\n");
    RunConfig cfg_lat1;
    cfg_lat1.gate_params = gate_for_lateral(1.0);
    run(Mode::Translate10, 1600U, no_bias, 0.0, 1.0, 1.0, "[C1] 平动 1 m/s²", cfg_lat1);
    run(Mode::Translate15, 1600U, no_bias, 0.0, 1.0, 1.0, "[C2] 平动 1.5 m/s²", cfg_lat1);
    run(Mode::Translate, 1600U, no_bias, 0.0, 1.0, 1.0, "[C3] 平动 3 m/s²", cfg_lat1);
    run(Mode::RobotCycle, 8000U, small_bias, 0.0, 1.0, 1.0, "[C4] 循环 40 s", cfg_lat1);
    run(Mode::MultiAxis, 1400U, small_bias, 0.0, 1.0, 1.0, "[C5] 多轴旋转(无平动)", cfg_lat1);
    run(Mode::Static, 6000U, small_bias, 0.0, 0.0, 0.0, "[C6] 静止 30 s", cfg_lat1);

    std::printf("\n---- 门控迟滞:0.3 s(默认) vs 0.2 s ----\n");
    RunConfig cfg_h2;
    cfg_h2.gate_params.trust_streak_s = 0.2f;
    run(Mode::RobotCycle, 8000U, small_bias, 0.0, 1.0, 1.0, "[H1] 循环 40 s:迟滞 0.3 s");
    run(Mode::RobotCycle, 8000U, small_bias, 0.0, 1.0, 1.0, "[H2] 循环 40 s:迟滞 0.2 s", cfg_h2);
    run(Mode::Translate, 1600U, no_bias, 0.0, 1.0, 1.0, "[H3] 平动 3 m/s²:迟滞 0.3 s");
    run(Mode::Translate, 1600U, no_bias, 0.0, 1.0, 1.0, "[H4] 平动 3 m/s²:迟滞 0.2 s", cfg_h2);
    run(Mode::MultiAxis, 1400U, small_bias, 0.0, 1.0, 1.0, "[H5] 多轴旋转:迟滞 0.3 s");
    run(Mode::MultiAxis, 1400U, small_bias, 0.0, 1.0, 1.0, "[H6] 多轴旋转:迟滞 0.2 s", cfg_h2);
    run(Mode::MultiAxis, 1400U, no_bias, 3.0, 1.0, 1.0, "[H7] 旋转+线加 3:迟滞 0.3 s");
    run(Mode::MultiAxis, 1400U, no_bias, 3.0, 1.0, 1.0, "[H8] 旋转+线加 3:迟滞 0.2 s", cfg_h2);

    // [2] 那档(R=1000)对"放行多少坏样本"最敏感,单独把迟滞摆一起看
    RunConfig cfg_h2_r1k = low_noise;
    cfg_h2_r1k.gate_params.trust_streak_s = 0.2f;
    run(Mode::RobotCycle, 8000U, small_bias_no_z, 0.0, 1.0, 1.0, "[H9] 循环(R=1000):迟滞 0.3 s", low_noise);
    run(Mode::RobotCycle, 8000U, small_bias_no_z, 0.0, 1.0, 1.0, "[H10] 循环(R=1000):迟滞 0.2 s", cfg_h2_r1k);

    // QuaternionEKF 量测噪声 R 扫描:同一场景只改 R,看拐点在哪
    std::printf("\n---- QuaternionEKF 量测噪声 R 扫描(循环 40 s,三轴零偏含 Z;迟滞 0.3 s)----\n");
    {
        RunConfig c;
        c.ekf_accel_noise = 1.0e7f;
        run(Mode::RobotCycle, 8000U, small_bias, 0.0, 1.0, 1.0, "[R1] 循环:R=1e7(库里默认)", c);
        c.ekf_accel_noise = 1.0e5f;
        run(Mode::RobotCycle, 8000U, small_bias, 0.0, 1.0, 1.0, "[R2] 循环:R=1e5", c);
        c.ekf_accel_noise = 1.0e4f;
        run(Mode::RobotCycle, 8000U, small_bias, 0.0, 1.0, 1.0, "[R3] 循环:R=1e4", c);
        c.ekf_accel_noise = 1.0e3f;
        run(Mode::RobotCycle, 8000U, small_bias, 0.0, 1.0, 1.0, "[R4] 循环:R=1e3(机器人上配的)", c);
        c.ekf_accel_noise = 1.0e2f;
        run(Mode::RobotCycle, 8000U, small_bias, 0.0, 1.0, 1.0, "[R5] 循环:R=1e2", c);
    }
    return 0;
}
