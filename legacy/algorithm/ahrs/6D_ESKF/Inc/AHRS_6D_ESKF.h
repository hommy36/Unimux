#ifndef AHRS_6D_ESKF_H
#define AHRS_6D_ESKF_H

/*
 * 6D ESKF:主线 10 轴工程的 6 轴 ESKF 内核(上半 ESKF_6D)与它接到 AHRS 包装层的实现层(下半 AHRS_6D_ESKF),
 * 组织方式与 QuaternionEKF / VQF 两个后端一致(内核 + 实现层同文件)。
 *
 * 内核来源:<10 轴工程>/User_File/Algorithm/Src/ESKF.cpp,卡尔曼数学部分(预测、方向观测、Joseph 更新、
 * 误差注入与协方差重置)逐字保留它那轮已做过改造的副本 THM_H7_RM_Framework/Tests/Host/ESKF_MagGate.cpp。
 * 决策层由 ESKF_Gate 换成公共 AccelGate(Algorithm/AHRS/Inc/AccelGate.h),门上只剩"这一帧的加速度喂不喂"一个开关。
 *
 * 不搬的东西:
 *   1) ESKF_Gate 的 NIS 软硬门限、扰动态与恢复、自适应 R、每帧零偏修正限幅,以及初始化门控(50 帧统计)——
 *      上电对准改由实现层照 QuaternionEKF 后端那套用重力方向做;
 *   2) ExponentialStatistics 统计模块;
 *   3) 全局 eskf_output 单例 —— 本库按实例把输出写进调用者给的 ESKF_Output_S。
 * 随之删掉的字段:ESKF_Initialization_Gate_Params_S 结构体、ESKF_Params_S 里的 initialization_gate 与 runtime_gate
 * (所以不必 include ESKF_Gate.h)、ESKF_Output_S 里依赖门控状态机的诊断字段。
 */

#include "AccelGate.h"
#include "QuaternionMath.h"

#include <cstddef>
#include <cstdint>
#include <optional>

// 来源 ESKF_Gate.h:噪声与初始协方差的默认值拿度做刻度,只有这一处需要它
inline constexpr float DEG_TO_RAD = 0.01745329252f;

struct ESKF_Noise_Params_S
{
    float gyro_noise_density = 0.0005f;                         // 陀螺仪白噪声密度，(rad/s)/sqrt(Hz)
    float gyro_bias_random_walk = 8.0e-6f;                      // X、Y 轴陀螺仪零偏随机游走，rad/s^2/sqrt(Hz)
    float accel_direction_noise_std_rad = 1.0f * DEG_TO_RAD;    // 归一化加速度方向测量标准差，rad
};

struct ESKF_Initial_Covariance_Params_S
{
    float tilt_std_rad = 2.0f * DEG_TO_RAD;         // 初始横滚、俯仰标准差，rad
    float yaw_std_rad = 1.0f * DEG_TO_RAD;          // 初始相对偏航标准差，rad
    float gyro_bias_std_rads = 0.001f;              // 初始 X、Y 残余零偏标准差，rad/s
};

struct ESKF_Params_S
{
    ESKF_Noise_Params_S noise;
    ESKF_Initial_Covariance_Params_S initial_covariance;

    float dt_s = 0.02f;                             // 预测周期，s
    float local_gravity_mps2 = 9.80665f;            // 当地重力加速度，m/s^2
    float gravity_unit[3] = {0.0f, 0.0f, 1.0f};     // 导航系单位重力方向

    // 是否让卡尔曼增益更新 X、Y 零偏。
    // H 里没有零偏列 —— 零偏从姿态误差经 Phi 的交叉协方差(P_theta,b)间接可观,这条通路
    // 要显式打开才生效:false = 零偏状态只挂在 P 里、永不更新(旧行为)。
    bool estimate_bias = false;
};

struct ESKF_State_S
{
    Quaternion_F32 quaternion = {1.0f, 0.0f, 0.0f, 0.0f}; // 机体系到导航系姿态 q_nb
    float gyro_bias_rads[3] = {};                         // 陀螺仪零偏，rad/s；X、Y 由 ESKF 估计，Z 由外部 ZARU/配置提供
};

struct ESKF_Output_S
{
    Quaternion_F32 quaternion = {1.0f, 0.0f, 0.0f, 0.0f}; // 姿态四元数 [w,x,y,z]
    float gyro_bias_rads[3] = {};                         // 陀螺仪零偏，rad/s；X、Y 由 ESKF 估计，Z 由外部 ZARU/配置提供
    float yaw_rad = 0.0f;                                 // 偏航角，rad
    float pitch_rad = 0.0f;                               // 俯仰角，rad
    float roll_rad = 0.0f;                                // 横滚角，rad
    bool is_accel_correction_applied = false;             // 最近一次加速度修正是否应用
    float gate_accel_norm_error = 0.0f;                   // |norm(a)-g|/g
};

class ESKF_6D
{
public:
    void init(const ESKF_Params_S &params, Quaternion_F32 init_quaternion,
              const float (&init_gyro_bias_rads)[3]);
    bool set_external_z_gyro_bias(float bias_rads);    // 同步外部 ZARU 的 Z 轴零偏

    // 加速度门控:启动时传参,不调用就用 AccelGate 自己那份默认值(门控开着)
    void set_gate(const Accel_Gate_Params_S &gate_params);
    [[nodiscard]] bool is_gate_active() const { return gate_.is_closed(); }             // 当前是否关门(不喂加速度)
    [[nodiscard]] float get_gate_reject_ratio() const { return gate_.get_reject_ratio(); }

    void predict(const float (&gyro_rads)[3], float dt_s);

    void correct_accel(const float (&accel_mps2)[3], ESKF_Output_S &output, float dt_s);
    void update(const float (&accel_mps2)[3], ESKF_Output_S &output, float dt_s);

private:
    static constexpr std::size_t ERROR_STATE_SIZE = 5U;     // [delta_theta_x, delta_theta_y, delta_theta_z, delta_bias_x, delta_bias_y]
    static constexpr std::size_t MEASURE_SIZE = 3U;         // 三维方向观测
    static constexpr std::size_t VECTOR_SIZE = 3U;          // 三维向量
    static constexpr std::size_t ESTIMATED_BIAS_SIZE = 2U;  // 在线估计的零偏轴数（X、Y）

    struct Cache
    {
        float cache_5x5[3][ERROR_STATE_SIZE][ERROR_STATE_SIZE] = {};
        float cache_5x3[2][ERROR_STATE_SIZE][MEASURE_SIZE] = {};
        float cache_3x5[MEASURE_SIZE][ERROR_STATE_SIZE] = {};
        float cache_3x3[2][MEASURE_SIZE][MEASURE_SIZE] = {};
    };

    ESKF_Params_S params_;
    ESKF_State_S nominal_state_;
    AccelGate gate_;

    float P[ERROR_STATE_SIZE][ERROR_STATE_SIZE] = {};       // P 5x5：误差状态协方差
    float Phi[ERROR_STATE_SIZE][ERROR_STATE_SIZE] = {};     // Phi 5x5：离散误差状态转移矩阵
    float Qd[ERROR_STATE_SIZE][ERROR_STATE_SIZE] = {};      // Qd 5x5：离散过程噪声协方差
    float H[MEASURE_SIZE][ERROR_STATE_SIZE] = {};           // H 3x5：观测雅可比
    float R[MEASURE_SIZE][MEASURE_SIZE] = {};               // R 3x3：观测噪声协方差
    float K[ERROR_STATE_SIZE][MEASURE_SIZE] = {};           // K 5x3：卡尔曼增益
    float y[MEASURE_SIZE] = {};                             // y 3x1：观测新息
    float S[MEASURE_SIZE][MEASURE_SIZE] = {};               // S 3x3：新息协方差
    float delta_x[ERROR_STATE_SIZE] = {};                   // delta_x 5x1：本次校正得到的误差状态
    float G_reset[ERROR_STATE_SIZE][ERROR_STATE_SIZE] = {}; // G_reset 5x5：误差注入后的重置雅可比
    Cache cache_;

    void predict_covariance(const float (&corrected_gyro_radps)[3], float dt_s); // 构造 Phi、Qd 并预测 P

    [[nodiscard]] std::optional<float> prepare_direction_correction(
        const float (&measured_unit)[3], const float (&predicted_gravity_unit)[3], float base_noise_std);

    [[nodiscard]] bool apply_direction_correction(
        const float (&predicted_gravity_unit)[3], float base_noise_std, float measurement_noise_std,
        bool is_bias_update_allowed, float dt_s, float direction_error_rad, float min_attitude_recovery_rate_rads);

    void update_covariance_joseph();
    void inject_error(const float (&correction)[ERROR_STATE_SIZE]);
    void reset_error_covariance(const float (&delta_theta)[ERROR_STATE_SIZE]);
    void fix_covariance_symmetry();
    [[nodiscard]] bool invert_innovation_covariance();
    void reset_covariance();
};

// ============================ AHRS 实现层:6D ESKF ============================
//
// 内核负责解算,本层只做四件事:配置校验、轴映射与 accel_bias 扣除、上电重力对准、
// 把内核输出的四元数叠上 yaw 偏置再转成 ZYX 欧拉角。
// 与 QuaternionEKF 后端同义:入参是 IMU 原始坐标,轴映射在本层做,accel_bias 在映射前扣。
// 与 VQF 后端同义:偏航不可观,set_yaw 只改输出侧偏置、不动内核状态;is_ready 用 warmup 采样计数。

enum class AHRS_Status : int8_t;    // 定义在 AHRS.h(包装层);这里只前置声明,不包含它以免成环

typedef struct AHRS_6D_ESKF_Config
{
    float gyro_bias[3];             // 三个轴都给,但只有 Z 会被用(内核只估 X/Y)
    float accel_bias[3];
    float initial_yaw;
    int8_t axis_map[3];             // ±1/±2/±3,车体 X/Y/Z 取原始哪一轴及符号(与 QEKF 后端同义)
    float local_gravity_mps2;       // 门控与内核共用的重力参考(标定给入)
    float sample_period_s;          // 内核的预测周期
    // 内核噪声
    float gyro_noise_density;
    float gyro_bias_random_walk;
    float accel_direction_noise_std_rad;
    float tilt_std_rad;
    float yaw_std_rad;
    float gyro_bias_std_rads;
    bool  estimate_bias;            // 是否在线估计 X/Y 零偏(false = 只估姿态,旧行为)
    // 门控
    bool  gate_enabled;
    float gate_limit_angle_rad;
    float gate_trust_streak_s;
    float max_dt;
} AHRS_6D_ESKF_Config_S;

class AHRS_6D_ESKF
{
public:
    explicit AHRS_6D_ESKF(const AHRS_6D_ESKF_Config_S &cfg);
    AHRS_6D_ESKF(const AHRS_6D_ESKF &) = delete;
    AHRS_6D_ESKF &operator=(const AHRS_6D_ESKF &) = delete;
    AHRS_6D_ESKF(AHRS_6D_ESKF &&) = delete;
    AHRS_6D_ESKF &operator=(AHRS_6D_ESKF &&) = delete;

    bool init();
    bool update(const float gyro[3], const float accel[3], float dt);
    void set_yaw(float yaw);                        // rad,在输出上叠一个绕 z 的偏置
    void set_gyro_bias(const float bias[3]);        // 只取 Z;X/Y 由内核自己估
    void set_accel_bias(const float bias[3]);

    void get_quaternion(float out[4]) const;        // [w, x, y, z]
    [[nodiscard]] float get_yaw() const;
    [[nodiscard]] float get_roll() const;
    [[nodiscard]] float get_pitch() const;
    [[nodiscard]] float get_yaw_deg() const;
    [[nodiscard]] float get_roll_deg() const;
    [[nodiscard]] float get_pitch_deg() const;
    [[nodiscard]] bool is_ready() const;
    [[nodiscard]] AHRS_Status get_status() const;

    // 门控诊断
    [[nodiscard]] bool  is_gate_active() const { return eskf_.is_gate_active(); }
    [[nodiscard]] float get_gate_reject_ratio() const { return eskf_.get_gate_reject_ratio(); }
    void get_bias_estimate(float out[3]) const;     // rad/s,内核当前的 X/Y 零偏 + 外部给的 Z 零偏

private:
    static constexpr float ACCEL_ALIGN_TOLERANCE_ = 0.5f;

    ESKF_6D eskf_;                                  // 声明在前:构造顺序要求它在 cfg_ 之前
    AHRS_6D_ESKF_Config_S cfg_;
    ESKF_Output_S out_ = {};                        // 内核最近一次输出(未叠 yaw_offset_)
    bool initialized_ = false;
    bool aligned_ = false;
    bool ready_ = false;
    AHRS_Status status_;    // 构造时置 ArgumentError,init() 成功才变 Ok
    float quaternion_[4] = {1.0f, 0.0f, 0.0f, 0.0f};    // 叠了 yaw_offset_ 的对外输出
    float yaw_offset_ = 0.0f;
    float yaw_ = 0.0f;
    float roll_ = 0.0f;
    float pitch_ = 0.0f;
    uint32_t sample_count_ = 0U;
    uint32_t warmup_samples_ = 0U;

    static bool is_valid_float(float value);
    static float clamp(float value, float min, float max);
    static float norm3(const float data[3]);
    static void quaternion_from_euler(float yaw, float roll, float pitch, float out[4]);
    static ESKF_Params_S make_params(const AHRS_6D_ESKF_Config_S &cfg);
    static Accel_Gate_Params_S make_gate_params(const AHRS_6D_ESKF_Config_S &cfg);

    bool validate_config() const;
    bool validate_axis_map() const;
    void map_vector(const float input[3], float output[3]) const;
    void reset_kernel(const float quaternion[4]);   // 按当前配置重新初始化内核(上电对准用)
    bool align_with_gravity(const float accel[3]);
    void refresh_output();
    void update_euler();
};

#endif
