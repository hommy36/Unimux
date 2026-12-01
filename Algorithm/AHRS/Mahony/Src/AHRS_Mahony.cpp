#include "AHRS_Mahony.h"

#include "AHRS.h"   // 取 AHRS_Status 的枚举值(定义在包装层,实现头只前置声明)

#include <cmath>
#include <cstring>

// ============================================================================
// 内核:Mahony 非线性互补滤波(方程与 x-io/Madgwick 那套逐字一致)
// ============================================================================

void Mahony::init(const Mahony_Params_S &params, const float quaternion[4])
{
    params_ = params;

    // 增益非法就按 0 处理:kp=ki=0 退化为纯陀螺积分,发散不了,也不会把 NaN 灌进积分项
    if (!is_valid_float(params_.kp) || params_.kp < 0.0f)
        params_.kp = 0.0f;
    if (!is_valid_float(params_.ki) || params_.ki < 0.0f)
        params_.ki = 0.0f;

    two_kp_ = 2.0f * params_.kp;
    two_ki_ = 2.0f * params_.ki;

    integral_[0] = 0.0f;
    integral_[1] = 0.0f;
    integral_[2] = 0.0f;

    q_[0] = 1.0f;
    q_[1] = 0.0f;
    q_[2] = 0.0f;
    q_[3] = 0.0f;

    initialized_ = true;
    apply_quaternion(quaternion);   // 复位姿态;输入非法时保留单位四元数
}

/**
 * @brief 更新一次 Mahony 姿态解算
 * @note 陀螺照常积分;只有门控放行且加速度非全零时才做那一步叉积修正,关门就是纯陀螺积分
 */
bool Mahony::update(const float gyro[3], const float accel[3], float dt)
{
    if (!initialized_ || gyro == nullptr || accel == nullptr ||
        !is_valid_float(dt) || dt <= 0.0f)
    {
        return false;
    }

    for (uint8_t i = 0; i < 3; i++)
    {
        if (!is_valid_float(gyro[i]) || !is_valid_float(accel[i]))
            return false;
    }

    float gx = gyro[0];
    float gy = gyro[1];
    float gz = gyro[2];
    const float ax = accel[0];
    const float ay = accel[1];
    const float az = accel[2];

    // 门控的迟滞靠每帧推进,所以关门帧也要调它;判据与计数都在 AccelGate 里
    const bool accel_allowed = gate_.update(norm3(accel), dt);

    if (accel_allowed && !((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f)))
    {
        const float recip_norm = inv_sqrt((ax * ax) + (ay * ay) + (az * az));
        const float nx = ax * recip_norm;
        const float ny = ay * recip_norm;
        const float nz = az * recip_norm;

        // 估计重力方向(体系)
        const float half_vx = (q_[1] * q_[3]) - (q_[0] * q_[2]);
        const float half_vy = (q_[0] * q_[1]) + (q_[2] * q_[3]);
        const float half_vz = (q_[0] * q_[0]) - 0.5f + (q_[3] * q_[3]);

        // 误差 = 测量与估计重力方向的叉积
        const float half_ex = (ny * half_vz) - (nz * half_vy);
        const float half_ey = (nz * half_vx) - (nx * half_vz);
        const float half_ez = (nx * half_vy) - (ny * half_vx);

        if (two_ki_ > 0.0f)
        {
            integral_[0] += two_ki_ * half_ex * dt;
            integral_[1] += two_ki_ * half_ey * dt;
            integral_[2] += two_ki_ * half_ez * dt;
            gx += integral_[0];
            gy += integral_[1];
            gz += integral_[2];
        }
        else
        {
            integral_[0] = 0.0f;
            integral_[1] = 0.0f;
            integral_[2] = 0.0f;
        }

        gx += two_kp_ * half_ex;
        gy += two_kp_ * half_ey;
        gz += two_kp_ * half_ez;
    }

    // 四元数积分
    gx *= 0.5f * dt;
    gy *= 0.5f * dt;
    gz *= 0.5f * dt;
    const float qa = q_[0];
    const float qb = q_[1];
    const float qc = q_[2];
    q_[0] += (-qb * gx) - (qc * gy) - (q_[3] * gz);
    q_[1] += (qa * gx) + (qc * gz) - (q_[3] * gy);
    q_[2] += (qa * gy) - (qb * gz) + (q_[3] * gx);
    q_[3] += (qa * gz) + (qb * gy) - (qc * gx);

    const float recip_norm = inv_sqrt((q_[0] * q_[0]) + (q_[1] * q_[1]) + (q_[2] * q_[2]) + (q_[3] * q_[3]));
    q_[0] *= recip_norm;
    q_[1] *= recip_norm;
    q_[2] *= recip_norm;
    q_[3] *= recip_norm;

    return true;
}

bool Mahony::set_quaternion(const float quaternion[4])
{
    return initialized_ && apply_quaternion(quaternion);
}

/**
 * @brief 外部零偏估计直接写进积分项
 * @note Mahony 的 integral_ 就是"零偏修正角速度"(rad/s),与 get_bias_estimate() 报的是同一个量:
 *       一个槽位既当外部初值又当在线估计,不会有两份历史互相踩
 */
void Mahony::set_bias_estimate(const float bias[3])
{
    if (bias == nullptr)
        return;

    for (uint8_t i = 0; i < 3; i++)
    {
        if (!is_valid_float(bias[i]))
            return;     // 三个都合法才整体写入,免得留下半份脏值
    }

    integral_[0] = bias[0];
    integral_[1] = bias[1];
    integral_[2] = bias[2];
}

void Mahony::get_quaternion(float out[4]) const
{
    if (out != nullptr)
        std::memcpy(out, q_, sizeof(q_));
}

void Mahony::get_bias_estimate(float out[3]) const
{
    if (out != nullptr)
        std::memcpy(out, integral_, sizeof(integral_));     // 已含 2*ki 系数,不再乘
}

void Mahony::set_gate(const Accel_Gate_Params_S &gate_params)
{
    gate_.set_params(gate_params);
}

bool Mahony::is_valid_float(float value)
{
    return std::isfinite(value);
}

float Mahony::inv_sqrt(float value)
{
    return 1.0f / sqrtf(value);
}

float Mahony::norm3(const float data[3])
{
    const float square = data[0] * data[0] + data[1] * data[1] + data[2] * data[2];
    if (!is_valid_float(square) || square <= 1e-12f)
        return 0.0f;
    return sqrtf(square);
}

/**
 * @brief 归一化写入 q_
 * @note 失败(空指针 / 非有限 / 零范数)时不改 q_,留着上一次的姿态;
 *       inv_sqrt 本身不带保护,所以这里先自己判一遍
 */
bool Mahony::apply_quaternion(const float quaternion[4])
{
    if (quaternion == nullptr)
        return false;

    float norm_square = 0.0f;
    for (uint8_t i = 0; i < 4; i++)
    {
        if (!is_valid_float(quaternion[i]))
            return false;
        norm_square += quaternion[i] * quaternion[i];
    }

    if (!is_valid_float(norm_square) || norm_square <= 0.0f)
        return false;

    const float inverse_norm = inv_sqrt(norm_square);
    for (uint8_t i = 0; i < 4; i++)
        q_[i] = quaternion[i] * inverse_norm;

    return true;
}


// ============================================================================
// 实现层:与 AHRS_QuaternionEKF 同构,只把内核换成 Mahony
// ============================================================================

namespace
{
constexpr float RAD_TO_DEG = 57.29577951308232f;

// is_ready() 置位前要求喂够的成功帧时长。倾角第一帧就位,这个稳定期没有物理依据,
// 只是给上层一个"启动完成"标志。本后端没有固定采样周期(dt 是调用方逐帧给的),
// 所以按时间累加而不是像 VQF / 6D ESKF 那样用 sample_period_s 数帧。
constexpr float WARMUP_S = 1.0f;
}

AHRS_Mahony::AHRS_Mahony(const AHRS_Mahony_Config_S &cfg)
    : cfg_(cfg)
{
    status_ = AHRS_Status::ArgumentError;   // 状态码不能在成员声明处用枚举值(那里只有前置声明),构造时置位
}

bool AHRS_Mahony::init()
{
    initialized_ = false;
    aligned_ = false;
    ready_ = false;
    warmup_time_s_ = 0.0f;
    yaw_offset_ = 0.0f;     // 对准会把 initial_yaw 烘进内核四元数,输出侧偏置从这里 0 起算,否则偏航算两遍
    status_ = AHRS_Status::ArgumentError;

    if (!validate_config())
        return false;

    const Mahony_Params_S params = {cfg_.kp, cfg_.ki};

    float mapped_bias[3] = {};
    map_vector(cfg_.gyro_bias, mapped_bias);

    quaternion_from_euler(cfg_.initial_yaw, 0.0f, 0.0f, mahony_quaternion_);
    quaternion_from_euler(cfg_.initial_yaw, 0.0f, 0.0f, quaternion_);

    mahony_.init(params, mahony_quaternion_);
    mahony_.set_bias_estimate(mapped_bias);

    Accel_Gate_Params_S gate_params = {};
    gate_params.enabled = cfg_.gate_enabled;
    gate_params.limit_angle_rad = cfg_.gate_limit_angle_rad;
    gate_params.gravity_mps2 = cfg_.local_gravity_mps2;     // 复用配置里的重力,不另立字段
    gate_params.trust_streak_s = cfg_.gate_trust_streak_s;
    mahony_.set_gate(gate_params);

    initialized_ = true;
    status_ = AHRS_Status::Ok;
    update_euler();
    return true;
}

/**
 * @brief 映射 IMU 数据并更新姿态
 */
bool AHRS_Mahony::update(const float gyro[3], const float accel[3], float dt)
{
    if (!initialized_ || gyro == nullptr || accel == nullptr ||
        !is_valid_float(dt) || dt <= 0.0f || dt > cfg_.max_dt)
    {
        status_ = AHRS_Status::ArgumentError;
        return false;
    }

    for (uint8_t i = 0; i < 3; i++)
    {
        if (!is_valid_float(gyro[i]) || !is_valid_float(accel[i]))
        {
            status_ = AHRS_Status::NanInf;
            return false;
        }
    }

    float corrected_accel[3] = {};
    for (uint8_t i = 0; i < 3; i++)
        corrected_accel[i] = accel[i] - cfg_.accel_bias[i];

    float mapped_gyro[3] = {};
    float mapped_accel[3] = {};
    map_vector(gyro, mapped_gyro);
    map_vector(corrected_accel, mapped_accel);

    if (!aligned_)
        align_with_gravity(mapped_accel);

    if (!mahony_.update(mapped_gyro, mapped_accel, dt))
    {
        status_ = AHRS_Status::ArgumentError;   // 入参已在上面筛过,这里只可能是内核未初始化
        return false;
    }

    mahony_.get_quaternion(mahony_quaternion_);
    refresh_output();

    if (!ready_)
    {
        warmup_time_s_ += dt;
        if (warmup_time_s_ >= WARMUP_S)
            ready_ = true;
    }

    status_ = AHRS_Status::Ok;
    return true;
}

/**
 * @brief 更新三轴外部陀螺仪零漂
 * @note bias 使用 IMU 原始传感器 XYZ 坐标,交给内核前按 axis_map 映射
 */
void AHRS_Mahony::set_gyro_bias(const float bias[3])
{
    if (bias == nullptr)
    {
        status_ = AHRS_Status::ArgumentError;
        return;
    }

    for (uint8_t i = 0; i < 3; i++)
    {
        if (!is_valid_float(bias[i]))
        {
            status_ = AHRS_Status::NanInf;
            return;
        }
        cfg_.gyro_bias[i] = bias[i];
    }

    if (initialized_)
    {
        float mapped_bias[3] = {};
        map_vector(cfg_.gyro_bias, mapped_bias);
        mahony_.set_bias_estimate(mapped_bias);
    }

    status_ = AHRS_Status::Ok;
}

/**
 * @brief 更新三轴加速度计零偏
 * @note bias 使用 IMU 原始传感器 XYZ 坐标,仅用于输入校准。
 */
void AHRS_Mahony::set_accel_bias(const float bias[3])
{
    if (bias == nullptr)
    {
        status_ = AHRS_Status::ArgumentError;
        return;
    }

    for (uint8_t i = 0; i < 3; i++)
    {
        if (!is_valid_float(bias[i]))
        {
            status_ = AHRS_Status::NanInf;
            return;
        }
        cfg_.accel_bias[i] = bias[i];
    }

    status_ = AHRS_Status::Ok;
}

/**
 * @brief 重设 yaw，同时保持当前 roll/pitch
 * @note 无磁力计时偏航不可观,Mahony 内核也没有"设 yaw"的接口,改为在输出上叠一个绕 z 的偏置
 *       (同 AHRS_VQF)。偏置取增量而不是直接赋值:对准时 initial_yaw 已经烘进内核四元数,
 *       直接赋值会把 initial_yaw 算两遍。
 */
void AHRS_Mahony::set_yaw(float yaw)
{
    if (!is_valid_float(yaw))
    {
        status_ = AHRS_Status::NanInf;
        return;
    }

    yaw_offset_ += yaw - yaw_;
    refresh_output();
    status_ = AHRS_Status::Ok;
}

void AHRS_Mahony::get_quaternion(float out[4]) const
{
    if (out != nullptr)
        std::memcpy(out, quaternion_, sizeof(quaternion_));
}

float AHRS_Mahony::get_yaw() const
{
    return yaw_;
}

float AHRS_Mahony::get_roll() const
{
    return roll_;
}

float AHRS_Mahony::get_pitch() const
{
    return pitch_;
}

float AHRS_Mahony::get_yaw_deg() const
{
    return yaw_ * RAD_TO_DEG;
}

float AHRS_Mahony::get_roll_deg() const
{
    return roll_ * RAD_TO_DEG;
}

float AHRS_Mahony::get_pitch_deg() const
{
    return pitch_ * RAD_TO_DEG;
}

bool AHRS_Mahony::is_ready() const
{
    return initialized_ && aligned_ && ready_ && status_ == AHRS_Status::Ok;
}

AHRS_Status AHRS_Mahony::get_status() const
{
    return status_;
}

/**
 * @brief 在线估出的陀螺零偏
 * @note 与喂给内核的数据同一坐标系(已轴映射),不做反映射
 */
void AHRS_Mahony::get_bias_estimate(float out[3]) const
{
    mahony_.get_bias_estimate(out);
}

bool AHRS_Mahony::is_valid_float(float value)
{
    return std::isfinite(value);
}

float AHRS_Mahony::clamp(float value, float min, float max)
{
    if (value < min)
        return min;
    if (value > max)
        return max;
    return value;
}

float AHRS_Mahony::norm3(const float data[3])
{
    const float square = data[0] * data[0] + data[1] * data[1] + data[2] * data[2];
    if (!is_valid_float(square) || square <= 1e-12f)
        return 0.0f;
    return sqrtf(square);
}

void AHRS_Mahony::quaternion_from_euler(float yaw, float roll, float pitch, float out[4])
{
    const float half_yaw = 0.5f * yaw;
    const float half_roll = 0.5f * roll;
    const float half_pitch = 0.5f * pitch;

    const float cy = cosf(half_yaw);
    const float sy = sinf(half_yaw);
    const float cr = cosf(half_roll);
    const float sr = sinf(half_roll);
    const float cp = cosf(half_pitch);
    const float sp = sinf(half_pitch);

    out[0] = cr * cp * cy + sr * sp * sy;
    out[1] = sr * cp * cy - cr * sp * sy;
    out[2] = cr * sp * cy + sr * cp * sy;
    out[3] = cr * cp * sy - sr * sp * cy;
}

bool AHRS_Mahony::validate_config() const
{
    if (!validate_axis_map() ||
        !is_valid_float(cfg_.initial_yaw) ||
        !is_valid_float(cfg_.local_gravity_mps2) || cfg_.local_gravity_mps2 <= 0.0f ||
        !is_valid_float(cfg_.kp) || cfg_.kp < 0.0f ||
        !is_valid_float(cfg_.ki) || cfg_.ki < 0.0f ||
        !is_valid_float(cfg_.max_dt) || cfg_.max_dt <= 0.0f ||
        !is_valid_float(cfg_.gate_limit_angle_rad) || cfg_.gate_limit_angle_rad <= 0.0f ||
        // NaN 迟滞会让"连续可信"永远判不成立,门关上就再也打不开,当非法配置拒掉
        !is_valid_float(cfg_.gate_trust_streak_s) || cfg_.gate_trust_streak_s < 0.0f)
    {
        return false;
    }

    for (uint8_t i = 0; i < 3; i++)
    {
        if (!is_valid_float(cfg_.gyro_bias[i]) ||
            !is_valid_float(cfg_.accel_bias[i]))
            return false;
    }

    return true;
}

bool AHRS_Mahony::validate_axis_map() const
{
    bool used_axis[3] = {};

    for (uint8_t i = 0; i < 3; i++)
    {
        const int8_t map = cfg_.axis_map[i];
        const uint8_t axis = map < 0 ? static_cast<uint8_t>(-map) : static_cast<uint8_t>(map);
        if (axis < 1 || axis > 3 || used_axis[axis - 1])
            return false;
        used_axis[axis - 1] = true;
    }

    return true;
}

void AHRS_Mahony::map_vector(const float input[3], float output[3]) const
{
    for (uint8_t i = 0; i < 3; i++)
    {
        const int8_t map = cfg_.axis_map[i];
        const uint8_t source = static_cast<uint8_t>((map < 0 ? -map : map) - 1);
        output[i] = map < 0 ? -input[source] : input[source];
    }
}

bool AHRS_Mahony::align_with_gravity(const float accel[3])
{
    const float accel_norm = norm3(accel);
    if (accel_norm <= 0.0f || fabsf(accel_norm - cfg_.local_gravity_mps2) > ACCEL_ALIGN_TOLERANCE_)
        return false;

    roll_ = atan2f(accel[1], accel[2]);
    pitch_ = atan2f(-accel[0], sqrtf(accel[1] * accel[1] + accel[2] * accel[2]));
    yaw_ = cfg_.initial_yaw;

    quaternion_from_euler(yaw_, roll_, pitch_, mahony_quaternion_);
    if (!mahony_.set_quaternion(mahony_quaternion_))
        return false;

    refresh_output();
    aligned_ = true;
    return true;
}

// q_out = q_yaw ⊗ q_mahony:在地球系上再绕 z 转 yaw_offset_(与 AHRS_VQF::refresh_output 同一式)
void AHRS_Mahony::refresh_output()
{
    const float half = 0.5f * yaw_offset_;
    const float c = cosf(half);
    const float s = sinf(half);

    quaternion_[0] = c * mahony_quaternion_[0] - s * mahony_quaternion_[3];
    quaternion_[1] = c * mahony_quaternion_[1] - s * mahony_quaternion_[2];
    quaternion_[2] = c * mahony_quaternion_[2] + s * mahony_quaternion_[1];
    quaternion_[3] = c * mahony_quaternion_[3] + s * mahony_quaternion_[0];

    update_euler();
}

// 与旧 AHRS::update_euler() 完全相同的 ZYX 提取
void AHRS_Mahony::update_euler()
{
    const float w = quaternion_[0];
    const float x = quaternion_[1];
    const float y = quaternion_[2];
    const float z = quaternion_[3];

    yaw_ = atan2f(2.0f * (w * z + x * y),
                  1.0f - 2.0f * (y * y + z * z));
    roll_ = atan2f(2.0f * (w * x + y * z),
                   1.0f - 2.0f * (x * x + y * y));
    pitch_ = asinf(clamp(2.0f * (w * y - z * x), -1.0f, 1.0f));
}
