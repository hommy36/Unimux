#ifndef AHRS_MAHONY_H
#define AHRS_MAHONY_H

// ============================================================================
// 无磁力计的 Mahony 非线性互补滤波(Mahony)与它的 AHRS 实现层(AHRS_Mahony)
// 上半部分 Mahony 用 x-io/Madgwick 那套方程(同一套曾在 Tests/Probe 里作参照实现验证过):
// 重力方向叉积误差 + 比例项直接修正角速度 + 积分项累计零偏),只做三处扩展:
// 参数与初值改为外部给定、加速度门控换成公共 AccelGate、加读写接口;
// 门控之所以换成公共那套:判据口径必须与 VQF / QuaternionEKF / 6D ESKF 一致。
// 另外两个 setter(set_quaternion / set_bias_estimate)是实现层上电对准与外部零偏的入口,
// 与 QuaternionEKF 内核的 set_quaternion / set_gyro_bias 对应。
// 下半部分 AHRS_Mahony 与 AHRS_QuaternionEKF 同构(轴映射、accel_bias 扣除、重力对准、欧拉角输出)。
// 本文件由 AHRS 能力包装层按配置类型静态选用。
// ============================================================================

#include <cstdint>

enum class AHRS_Status : int8_t;    // 定义在 AHRS.h(包装层);这里只前置声明,不包含它以免成环
#include "AccelGate.h"

/**
 * @brief Mahony 互补滤波增益
 * @note two_kp = 2*kp、two_ki = 2*ki 的约定来自参照实现(Madgwick 版 MahonyAHRS.c 的 half 记号)
 */
typedef struct Mahony_Params
{
    float kp = 0.5f;
    float ki = 0.05f;
} Mahony_Params_S;

/**
 * @brief Mahony 非线性互补滤波
 * @note 约定:输入陀螺 rad/s、加速度 m/s²(任意单位,内部归一化),
 *       q 为体系→地球 [w, x, y, z];采样周期逐帧由调用方给定,
 *       参照实现把 sampleFreq 钉成 1000 Hz,这里不钉。
 */
class Mahony
{
public:
    void init(const Mahony_Params_S &params, const float quaternion[4]);
    bool update(const float gyro[3], const float accel[3], float dt);

    // 实现对准时复位姿态、外部零偏写进积分项(Mahony 的 integral_ 就是零偏修正角速度)
    bool set_quaternion(const float quaternion[4]);
    void set_bias_estimate(const float bias[3]);

    void get_quaternion(float out[4]) const;
    void get_bias_estimate(float out[3]) const;

    // 与 VQF / QuaternionEKF 共用同一套加速度门控,本体在 Algorithm/AHRS/Inc/AccelGate.h
    void set_gate(const Accel_Gate_Params_S &gate_params);
    [[nodiscard]] bool is_gate_active() const { return gate_.is_closed(); }
    [[nodiscard]] float get_gate_reject_ratio() const { return gate_.get_reject_ratio(); }

private:
    static bool is_valid_float(float value);
    static float inv_sqrt(float value);
    static float norm3(const float data[3]);
    bool apply_quaternion(const float quaternion[4]);

    Mahony_Params_S params_ = {};
    float two_kp_ = 1.0f;
    float two_ki_ = 0.1f;
    float integral_[3] = {0.0f, 0.0f, 0.0f};   // 已乘过 2*ki 并累加,单位 rad/s
    float q_[4] = {1.0f, 0.0f, 0.0f, 0.0f};    // [w, x, y, z]
    AccelGate gate_;
    bool initialized_ = false;
};




#include <cstdint>

/**
 * @brief AHRS_Mahony 配置
 * @note gyro_bias 和 accel_bias 使用 IMU 原始传感器 XYZ 坐标。
 *       accel_bias 在轴映射前从加速度输入中扣除,gyro_bias 会按 axis_map 同步映射。
 *       axis_map 使用 ±1/±2/±3 表示车体 X/Y/Z 分别取原始哪一轴及其符号。
 */
typedef struct AHRS_Mahony_Config
{
    float gyro_bias[3];
    float accel_bias[3];
    float initial_yaw;
    int8_t axis_map[3];
    float local_gravity_mps2;
    float kp;
    float ki;

    // 加速度门控:判据与迟滞在 Algorithm/AHRS/Inc/AccelGate.h,这里只暴露值得现场调的
    bool  gate_enabled;             // 加速度门控开关;false 时退化为"每帧都修正"
    float gate_limit_angle_rad;     // 门限:等效倾角刻度(判据是模长相对误差),12° ≈ 0.2094
    float gate_trust_streak_s;      // 迟滞:连续可信多久才重新开门
    float max_dt;
} AHRS_Mahony_Config_S;

static const AHRS_Mahony_Config_S AHRS_MAHONY_CFG = {
    {0.0f, 0.0f, 0.0f}, // gyro_bias
    {0.0f, 0.0f, 0.0f}, // accel_bias
    0.0f,                // initial_yaw
    {1, 2, 3},           // axis_map: +X, +Y, +Z
    9.7914f,             // local_gravity_mps2
    0.5f,                // kp
    0.05f,               // ki
    true,                // gate_enabled
    0.20943951f,         // gate_limit_angle_rad: 12°
    0.3f,                // gate_trust_streak_s
    0.02f,               // max_dt
};

/**
 * @brief 以 Mahony 为内核的姿态解算实现
 * @note axis_map 重排与 accel_bias 扣除由本实现自己做(沿用 QuaternionEKF 后端的行为)。
 *       输出使用右手系 ZYX 欧拉角、单位为 rad,四元数顺序为 [w, x, y, z]。
 */
class AHRS_Mahony
{
public:
    explicit AHRS_Mahony(const AHRS_Mahony_Config_S &cfg);
    AHRS_Mahony(const AHRS_Mahony &) = delete;
    AHRS_Mahony &operator=(const AHRS_Mahony &) = delete;
    AHRS_Mahony(AHRS_Mahony &&) = delete;
    AHRS_Mahony &operator=(AHRS_Mahony &&) = delete;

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
    bool is_gate_active() const { return mahony_.is_gate_active(); }
    float get_gate_reject_ratio() const { return mahony_.get_gate_reject_ratio(); }

    void get_bias_estimate(float out[3]) const;    // Mahony 在线估出的陀螺零偏 单位 rad/s

private:
    static constexpr float ACCEL_ALIGN_TOLERANCE_ = 0.5f;

    AHRS_Mahony_Config_S cfg_;
    Mahony mahony_ = {};
    bool initialized_ = false;
    bool aligned_ = false;
    bool ready_ = false;
    AHRS_Status status_;    // 构造时置 ArgumentError,init() 成功才变 Ok(枚举值只有 .cpp 里可见)
    float mahony_quaternion_[4] = {1.0f, 0.0f, 0.0f, 0.0f};   // 内核原始输出
    float quaternion_[4] = {1.0f, 0.0f, 0.0f, 0.0f};          // 叠加 yaw_offset_ 后的对外输出
    float yaw_offset_ = 0.0f;
    float warmup_time_s_ = 0.0f;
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
    void refresh_output();
    void update_euler();
};

#endif
