#ifndef AHRS_QUATERNION_EKF_H
#define AHRS_QUATERNION_EKF_H

// ============================================================================
// 无磁力计的四元数 EKF(QuaternionEKF)与它的 AHRS 实现层(AHRS_QuaternionEKF)
// 上半部分 QuaternionEKF 自原 Algorithm/Inc/QuaternionEKF.h 逐字搬入;
// 下半部分 AHRS_QuaternionEKF 自原 Algorithm/Inc/AHRS.h 与 Src/AHRS.cpp 搬入,
// 只改类名与配置类型名,逻辑未改。本文件由 AHRS 能力包装层按配置类型静态选用。
// ============================================================================

#include <cstdint>

enum class AHRS_Status : int8_t;    // 定义在 AHRS.h(包装层);这里只前置声明,不包含它以免成环
#include "KalmanFilter.h"
#include "AccelGate.h"

typedef struct QuaternionEKF_Config
{
    float quaternion_process_noise = 10.0f;
    float gyro_bias_process_noise = 0.001f;
    float accel_measure_noise = 10000000.0f;
    float fading_factor = 1.0f;
    float gravity = 9.7914f;
    float chi_square_threshold = 1e-8f;
} QuaternionEKF_Config_S;

typedef struct QuaternionEKF_Output
{
    float quaternion[4] = {1.0f, 0.0f, 0.0f, 0.0f}; // [w, x, y, z]
    float gyro_bias[3] = {0.0f, 0.0f, 0.0f};        // rad/s
} QuaternionEKF_Output_S;

/**
 * @brief 基于重力观测的 6 状态四元数 EKF
 * @note 状态为 [q0, q1, q2, q3, gyro_bias_x, gyro_bias_y]，
 *       Z 轴零漂没有可观测量，保持外部提供值。
 */
class QuaternionEKF
{
public:
    bool init(const QuaternionEKF_Config_S &config,
              const float gyro_bias[3],
              const float quaternion[4]);

    bool update(const float gyro[3], const float accel[3], float dt);
    bool set_quaternion(const float quaternion[4]);
    bool set_gyro_bias(const float gyro_bias[3]);

    void get_quaternion(float out[4]) const;
    void get_gyro_bias(float out[3]) const;
    bool is_ready() const;
    arm_status get_status() const;

    // 与 VQF 共用同一套加速度门控,本体在 Algorithm/AHRS/Inc/AccelGate.h
    void set_gate(const Accel_Gate_Params_S &gate_params);
    [[nodiscard]] bool is_gate_active() const { return gate_.is_closed(); }
    [[nodiscard]] float get_gate_reject_ratio() const { return gate_.get_reject_ratio(); }

private:
    static constexpr float HALF_PI_ = 1.57079632679f;

    QuaternionEKF_Config_S config_ = {};
    QuaternionEKF_Output_S output_ = {};
    KalmanFilter kalman_ = {};
    AccelGate gate_;
    bool initialized_ = false;
    float gyro_[3] = {};
    float accel_[3] = {};
    float gyro_norm_ = 0.0f;
    float accel_norm_ = 0.0f;
    float gyro_bias_z_ = 0.0f;

    static bool is_valid_float(float value);
    static float clamp(float value, float min, float max);
    static float inv_sqrt(float value);
    static float norm3(const float data[3]);
    static void fallback_to_priori(KalmanFilter *filter);

    static void kalman_a_update(KalmanFilter *filter);
    static void kalman_h_update(KalmanFilter *filter);
    static void kalman_xhat_update(KalmanFilter *filter);
    static bool chi_square_test(KalmanFilter *filter);

    void update_state_transition(float dt);
    void update_noise(float dt);
    void apply_gyro_bias_fading();
    void update_output();
};




#include <cstdint>

/**
 * @brief AHRS_QuaternionEKF 配置
 * @note gyro_bias 和 accel_bias 使用 IMU 原始传感器 XYZ 坐标。
 *       accel_bias 在轴映射前从加速度输入中扣除，gyro_bias 会按 axis_map 同步映射。
 *       axis_map 使用 ±1/±2/±3 表示车体 X/Y/Z 分别取原始哪一轴及其符号。
 */
typedef struct AHRS_QuaternionEKF_Config
{
    float gyro_bias[3];
    float accel_bias[3];
    float initial_yaw;
    int8_t axis_map[3];
    float gravity;
    float quaternion_process_noise;
    float bias_process_noise;
    float accel_measure_noise;
    float fading_factor;
    float chi_square_threshold;
    float max_dt;

    // 加速度门控:判据与迟滞在 Algorithm/AHRS/Inc/AccelGate.h,这里只暴露值得现场调的
    bool  gate_enabled;             // 加速度门控开关;false 时退化为"每帧都更新"
    float gate_limit_angle_rad;     // 门限:等效倾角刻度(判据是模长相对误差),12° ≈ 0.2094
    float gate_trust_streak_s;      // 迟滞:连续可信多久才重新开门
} AHRS_QuaternionEKF_Config_S;

static const AHRS_QuaternionEKF_Config_S AHRS_QUATERNION_EKF_CFG = {
    {0.0f, 0.0f, 0.0f}, // gyro_bias
    {0.0f, 0.0f, 0.0f}, // accel_bias
    0.0f,                // initial_yaw
    {1, 2, 3},           // axis_map: +X, +Y, +Z
    9.7914f,             // gravity
    10.0f,               // quaternion_process_noise
    0.001f,              // bias_process_noise
    10000000.0f,         // accel_measure_noise:量测方向方差刻度,取保守档(靠模长门控筛样本,不靠加大 R)
    1.0f,                // fading_factor
    1e-8f,               // chi_square_threshold
    0.02f,               // max_dt
    true,                // gate_enabled
    0.20943951f,         // gate_limit_angle_rad: 12°
    0.3f,                // gate_trust_streak_s
};

/**
 * @brief 以 QuaternionEKF 为内核的姿态解算实现
 * @note axis_map 重排与 accel_bias 扣除由本实现自己做(沿用旧 AHRS 的行为)。
 *       输出使用右手系 ZYX 欧拉角、单位为 rad，四元数顺序为 [w, x, y, z]。
 */
class AHRS_QuaternionEKF
{
public:
    explicit AHRS_QuaternionEKF(const AHRS_QuaternionEKF_Config_S &cfg);

    bool init();
    bool update(const float gyro[3], const float accel[3], float dt);

    void set_gyro_bias(const float bias[3]);
    void set_accel_bias(const float bias[3]);
    void set_yaw(float yaw);

    void get_quaternion(float out[4]) const;
    float get_yaw() const;
    float get_roll() const;
    float get_pitch() const;
    float get_yaw_deg() const;
    float get_roll_deg() const;
    float get_pitch_deg() const;

    bool is_ready() const;
    AHRS_Status get_status() const;
    bool is_gate_active() const { return quaternion_ekf_.is_gate_active(); }
    float get_gate_reject_ratio() const { return quaternion_ekf_.get_gate_reject_ratio(); }

private:
    static constexpr float ACCEL_ALIGN_TOLERANCE_ = 0.5f;

    AHRS_QuaternionEKF_Config_S cfg_;
    QuaternionEKF quaternion_ekf_ = {};
    bool initialized_ = false;
    bool aligned_ = false;
    arm_status status_ = ARM_MATH_ARGUMENT_ERROR;
    float quaternion_[4] = {1.0f, 0.0f, 0.0f, 0.0f};
    float yaw_ = 0.0f;
    float roll_ = 0.0f;
    float pitch_ = 0.0f;

    static bool is_valid_float(float value);
    static float clamp(float value, float min, float max);
    static float norm3(const float data[3]);
    static void quaternion_from_euler(float yaw, float roll, float pitch, float out[4]);

    bool validate_config() const;
    bool validate_axis_map() const;
    void map_vector(const float input[3], float output[3]) const;
    bool align_with_gravity(const float accel[3]);
    void update_euler();
};

#endif
