#include "AHRS_QuaternionEKF.h"

#include "AHRS.h"   // 取 AHRS_Status 的枚举值(定义在包装层,实现头只前置声明)

#include <cmath>
#include <cstring>

bool QuaternionEKF::init(const QuaternionEKF_Config_S &config,
                         const float gyro_bias[3],
                         const float quaternion[4])
{
    initialized_ = false;

    if (gyro_bias == nullptr || quaternion == nullptr ||
        !is_valid_float(config.quaternion_process_noise) || config.quaternion_process_noise <= 0.0f ||
        !is_valid_float(config.gyro_bias_process_noise) || config.gyro_bias_process_noise <= 0.0f ||
        !is_valid_float(config.accel_measure_noise) || config.accel_measure_noise <= 0.0f ||
        !is_valid_float(config.fading_factor) || config.fading_factor <= 0.0f || config.fading_factor > 1.0f ||
        !is_valid_float(config.gravity) || config.gravity <= 0.0f ||
        !is_valid_float(config.chi_square_threshold) || config.chi_square_threshold <= 0.0f)
    {
        return false;
    }

    for (uint8_t i = 0; i < 3; i++)
    {
        if (!is_valid_float(gyro_bias[i]))
            return false;
    }

    config_ = config;

    if (!kalman_.init({6, 0, 3}))
        return false;

    for (uint8_t i = 0; i < 6; i++)
        kalman_.data.a[i * 6 + i] = 1.0f;

    for (uint8_t row = 0; row < 6; row++)
    {
        for (uint8_t col = 0; col < 6; col++)
            kalman_.data.p[row * 6 + col] = row == col ? 0.0f : 0.1f;
    }
    kalman_.data.p[0] = 100000.0f;
    kalman_.data.p[7] = 100000.0f;
    kalman_.data.p[14] = 100000.0f;
    kalman_.data.p[21] = 100000.0f;
    kalman_.data.p[28] = 100.0f;
    kalman_.data.p[35] = 100.0f;

    kalman_.chi_square_test.test_flag = false;
    kalman_.chi_square_test.result = false;
    kalman_.chi_square_test.threshold = config_.chi_square_threshold;
    kalman_.chi_square_test.count = 0;

    kalman_.user_function[1] = kalman_a_update;
    kalman_.user_function[2] = kalman_h_update;
    kalman_.user_function[3] = kalman_xhat_update;
    kalman_.skip_step[2] = true;
    kalman_.skip_step[3] = true;

    initialized_ = true;

    if (!set_quaternion(quaternion) || !set_gyro_bias(gyro_bias))
    {
        initialized_ = false;
        return false;
    }

    return true;
}

/**
 * @brief 更新一次 Quaternion EKF
 */
bool QuaternionEKF::update(const float gyro[3], const float accel[3], float dt)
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
        accel_[i] = accel[i];
    }

    gyro_[0] = gyro[0] - kalman_.data.xhat[4];
    gyro_[1] = gyro[1] - kalman_.data.xhat[5];
    gyro_[2] = gyro[2] - gyro_bias_z_;
    gyro_norm_ = norm3(gyro_);
    accel_norm_ = norm3(accel_);

    kalman_.dt = dt;
    update_state_transition(dt);
    update_noise(dt);

    // 与 VQF 同一套门控(判据在 AccelGate 里);dt 用调用方给的,与 VQF 用固定采样周期不同
    const bool accel_valid = gate_.update(accel_norm_, dt);

    bool result = false;
    if (accel_valid)
    {
        const float accel_inv_norm = 1.0f / accel_norm_;
        for (uint8_t i = 0; i < 3; i++)
            kalman_.measured_vector[i] = accel_[i] * accel_inv_norm;

        kalman_.chi_square_test.test_flag = gyro_norm_ < 0.3f;
        result = kalman_.update();
        if (result)
            apply_gyro_bias_fading();
    }
    else
    {
        kalman_.chi_square_test.test_flag = false;
        result = kalman_.predict();
    }

    if (!result)
        return false;

    update_output();
    return true;
}

bool QuaternionEKF::set_quaternion(const float quaternion[4])
{
    if (!initialized_ || quaternion == nullptr)
        return false;

    float norm_square = 0.0f;
    for (uint8_t i = 0; i < 4; i++)
    {
        if (!is_valid_float(quaternion[i]))
            return false;
        norm_square += quaternion[i] * quaternion[i];
    }

    const float inverse_norm = inv_sqrt(norm_square);
    if (inverse_norm <= 0.0f)
        return false;

    for (uint8_t i = 0; i < 4; i++)
    {
        const float value = quaternion[i] * inverse_norm;
        kalman_.data.xhat[i] = value;
        kalman_.data.xhatminus[i] = value;
        kalman_.output[i] = value;
        output_.quaternion[i] = value;
    }

    return true;
}

bool QuaternionEKF::set_gyro_bias(const float gyro_bias[3])
{
    if (!initialized_ || gyro_bias == nullptr)
        return false;

    for (uint8_t i = 0; i < 3; i++)
    {
        if (!is_valid_float(gyro_bias[i]))
            return false;
    }

    kalman_.data.xhat[4] = gyro_bias[0];
    kalman_.data.xhat[5] = gyro_bias[1];
    kalman_.data.xhatminus[4] = gyro_bias[0];
    kalman_.data.xhatminus[5] = gyro_bias[1];
    kalman_.output[4] = gyro_bias[0];
    kalman_.output[5] = gyro_bias[1];
    gyro_bias_z_ = gyro_bias[2];

    output_.gyro_bias[0] = gyro_bias[0];
    output_.gyro_bias[1] = gyro_bias[1];
    output_.gyro_bias[2] = gyro_bias[2];
    return true;
}

void QuaternionEKF::get_quaternion(float out[4]) const
{
    if (out != nullptr)
        std::memcpy(out, output_.quaternion, sizeof(output_.quaternion));
}

void QuaternionEKF::get_gyro_bias(float out[3]) const
{
    if (out != nullptr)
        std::memcpy(out, output_.gyro_bias, sizeof(output_.gyro_bias));
}

bool QuaternionEKF::is_ready() const
{
    return initialized_ && kalman_.is_ready();
}

arm_status QuaternionEKF::get_status() const
{
    return initialized_ ? kalman_.get_status() : ARM_MATH_ARGUMENT_ERROR;
}

bool QuaternionEKF::is_valid_float(float value)
{
    return std::isfinite(value);
}

float QuaternionEKF::clamp(float value, float min, float max)
{
    if (value < min)
        return min;
    if (value > max)
        return max;
    return value;
}

float QuaternionEKF::inv_sqrt(float value)
{
    if (!is_valid_float(value) || value <= 0.0f)
        return 0.0f;
    return 1.0f / sqrtf(value);
}

float QuaternionEKF::norm3(const float data[3])
{
    const float square = data[0] * data[0] + data[1] * data[1] + data[2] * data[2];
    if (!is_valid_float(square) || square <= 1e-12f)
        return 0.0f;
    return sqrtf(square);
}

void QuaternionEKF::fallback_to_priori(KalmanFilter *filter)
{
    if (filter == nullptr)
        return;

    std::memcpy(filter->data.xhat, filter->data.xhatminus, sizeof(float) * filter->state_size);
    std::memcpy(filter->data.p, filter->data.pminus,
                sizeof(float) * filter->state_size * filter->state_size);
}

/**
 * @brief 归一化先验四元数，并为协方差预测补充零漂雅可比项
 */
void QuaternionEKF::kalman_a_update(KalmanFilter *filter)
{
    if (filter == nullptr)
        return;

    const float norm_square =
        filter->data.xhatminus[0] * filter->data.xhatminus[0] +
        filter->data.xhatminus[1] * filter->data.xhatminus[1] +
        filter->data.xhatminus[2] * filter->data.xhatminus[2] +
        filter->data.xhatminus[3] * filter->data.xhatminus[3];
    const float inverse_norm = inv_sqrt(norm_square);

    if (inverse_norm <= 0.0f)
    {
        filter->data.xhatminus[0] = 1.0f;
        filter->data.xhatminus[1] = 0.0f;
        filter->data.xhatminus[2] = 0.0f;
        filter->data.xhatminus[3] = 0.0f;
    }
    else
    {
        for (uint8_t i = 0; i < 4; i++)
            filter->data.xhatminus[i] *= inverse_norm;
    }

    filter->data.a[4] = 0.5f * filter->data.xhatminus[1] * filter->dt;
    filter->data.a[5] = 0.5f * filter->data.xhatminus[2] * filter->dt;
    filter->data.a[10] = -0.5f * filter->data.xhatminus[0] * filter->dt;
    filter->data.a[11] = 0.5f * filter->data.xhatminus[3] * filter->dt;
    filter->data.a[16] = -0.5f * filter->data.xhatminus[3] * filter->dt;
    filter->data.a[17] = -0.5f * filter->data.xhatminus[0] * filter->dt;
    filter->data.a[22] = 0.5f * filter->data.xhatminus[2] * filter->dt;
    filter->data.a[23] = -0.5f * filter->data.xhatminus[1] * filter->dt;

    filter->data.p[28] = clamp(filter->data.p[28], -10000.0f, 10000.0f);
    filter->data.p[35] = clamp(filter->data.p[35], -10000.0f, 10000.0f);
}

/**
 * @brief 根据先验四元数生成重力观测雅可比 H
 */
void QuaternionEKF::kalman_h_update(KalmanFilter *filter)
{
    if (filter == nullptr)
        return;

    std::memset(filter->data.h, 0, sizeof(float) * filter->measure_size * filter->state_size);

    filter->data.h[0] = -2.0f * filter->data.xhatminus[2];
    filter->data.h[1] = 2.0f * filter->data.xhatminus[3];
    filter->data.h[2] = -2.0f * filter->data.xhatminus[0];
    filter->data.h[3] = 2.0f * filter->data.xhatminus[1];

    filter->data.h[6] = 2.0f * filter->data.xhatminus[1];
    filter->data.h[7] = 2.0f * filter->data.xhatminus[0];
    filter->data.h[8] = 2.0f * filter->data.xhatminus[3];
    filter->data.h[9] = 2.0f * filter->data.xhatminus[2];

    filter->data.h[12] = 2.0f * filter->data.xhatminus[0];
    filter->data.h[13] = -2.0f * filter->data.xhatminus[1];
    filter->data.h[14] = -2.0f * filter->data.xhatminus[2];
    filter->data.h[15] = 2.0f * filter->data.xhatminus[3];
}

bool QuaternionEKF::chi_square_test(KalmanFilter *filter)
{
    filter->mat.cache_matrix[0].numRows = filter->mat.cache_matrix[1].numRows;
    filter->mat.cache_matrix[0].numCols = 1;
    filter->status = arm_mat_mult_f32(&filter->mat.cache_matrix[1],
                                      &filter->mat.cache_vector[1],
                                      &filter->mat.cache_matrix[0]);
    if (filter->status != ARM_MATH_SUCCESS)
        return false;

    filter->mat.cache_vector[0].numRows = 1;
    filter->mat.cache_vector[0].numCols = filter->mat.cache_vector[1].numRows;
    filter->status = arm_mat_trans_f32(&filter->mat.cache_vector[1], &filter->mat.cache_vector[0]);
    if (filter->status != ARM_MATH_SUCCESS)
        return false;

    filter->status = arm_mat_mult_f32(&filter->mat.cache_vector[0],
                                      &filter->mat.cache_matrix[0],
                                      &filter->chi_square_test.chi_square_matrix);
    if (filter->status != ARM_MATH_SUCCESS)
        return false;

    const float chi_square = filter->chi_square_test.chi_square_data[0];
    const float threshold = filter->chi_square_test.threshold;

    if (chi_square < 0.5f * threshold)
        filter->chi_square_test.result = true;

    if (chi_square > threshold && filter->chi_square_test.result)
    {
        if (filter->chi_square_test.test_flag)
            filter->chi_square_test.count++;
        else
            filter->chi_square_test.count = 0;

        if (filter->chi_square_test.count > 50)
        {
            filter->chi_square_test.result = false;
            filter->data.cache_vector[0][0] = 1.0f;
            filter->skip_step[4] = false;
        }
        else
        {
            fallback_to_priori(filter);
            filter->skip_step[4] = true;
            return true;
        }
    }
    else
    {
        if (chi_square > 0.1f * threshold && filter->chi_square_test.result)
        {
            filter->data.cache_vector[0][0] =
                (threshold - chi_square) / (0.9f * threshold);
        }
        else
        {
            filter->data.cache_vector[0][0] = 1.0f;
        }

        filter->chi_square_test.count = 0;
        filter->skip_step[4] = false;
    }

    return false;
}

/**
 * @brief 自定义 EKF 后验更新，加入卡方检验和零漂增益限制
 */
void QuaternionEKF::kalman_xhat_update(KalmanFilter *filter)
{
    if (filter == nullptr)
        return;

    filter->status = arm_mat_trans_f32(&filter->mat.h, &filter->mat.ht);
    if (filter->status != ARM_MATH_SUCCESS)
        return;

    filter->mat.cache_matrix[0].numRows = filter->mat.h.numRows;
    filter->mat.cache_matrix[0].numCols = filter->mat.pminus.numCols;
    filter->status = arm_mat_mult_f32(&filter->mat.h, &filter->mat.pminus,
                                      &filter->mat.cache_matrix[0]);
    if (filter->status != ARM_MATH_SUCCESS)
        return;

    filter->mat.cache_matrix[1].numRows = filter->mat.cache_matrix[0].numRows;
    filter->mat.cache_matrix[1].numCols = filter->mat.ht.numCols;
    filter->status = arm_mat_mult_f32(&filter->mat.cache_matrix[0], &filter->mat.ht,
                                      &filter->mat.cache_matrix[1]);
    if (filter->status != ARM_MATH_SUCCESS)
        return;

    filter->mat.k_denominator.numRows = filter->mat.r.numRows;
    filter->mat.k_denominator.numCols = filter->mat.r.numCols;
    filter->status = arm_mat_add_f32(&filter->mat.cache_matrix[1], &filter->mat.r,
                                     &filter->mat.k_denominator);
    if (filter->status != ARM_MATH_SUCCESS)
        return;

    filter->status = arm_mat_inverse_f32(&filter->mat.k_denominator,
                                         &filter->mat.cache_matrix[1]);
    if (filter->status != ARM_MATH_SUCCESS)
        return;

    filter->mat.cache_vector[0].numRows = filter->mat.h.numRows;
    filter->mat.cache_vector[0].numCols = 1;
    filter->data.cache_vector[0][0] =
        2.0f * (filter->data.xhatminus[1] * filter->data.xhatminus[3] -
                filter->data.xhatminus[0] * filter->data.xhatminus[2]);
    filter->data.cache_vector[0][1] =
        2.0f * (filter->data.xhatminus[0] * filter->data.xhatminus[1] +
                filter->data.xhatminus[2] * filter->data.xhatminus[3]);
    filter->data.cache_vector[0][2] =
        filter->data.xhatminus[0] * filter->data.xhatminus[0] -
        filter->data.xhatminus[1] * filter->data.xhatminus[1] -
        filter->data.xhatminus[2] * filter->data.xhatminus[2] +
        filter->data.xhatminus[3] * filter->data.xhatminus[3];

    float orientation_cosine[2] = {};
    orientation_cosine[0] = acosf(clamp(fabsf(filter->data.cache_vector[0][0]), 0.0f, 1.0f));
    orientation_cosine[1] = acosf(clamp(fabsf(filter->data.cache_vector[0][1]), 0.0f, 1.0f));

    filter->mat.cache_vector[1].numRows = filter->mat.z.numRows;
    filter->mat.cache_vector[1].numCols = 1;
    filter->status = arm_mat_sub_f32(&filter->mat.z, &filter->mat.cache_vector[0],
                                     &filter->mat.cache_vector[1]);
    if (filter->status != ARM_MATH_SUCCESS)
        return;

    if (chi_square_test(filter))
        return;
    if (filter->status != ARM_MATH_SUCCESS)
        return;

    filter->mat.cache_matrix[0].numRows = filter->mat.pminus.numRows;
    filter->mat.cache_matrix[0].numCols = filter->mat.ht.numCols;
    filter->status = arm_mat_mult_f32(&filter->mat.pminus, &filter->mat.ht,
                                      &filter->mat.cache_matrix[0]);
    if (filter->status != ARM_MATH_SUCCESS)
        return;

    filter->status = arm_mat_mult_f32(&filter->mat.cache_matrix[0],
                                      &filter->mat.cache_matrix[1],
                                      &filter->mat.k);
    if (filter->status != ARM_MATH_SUCCESS)
        return;

    const float adaptive_gain = filter->data.cache_vector[0][0];
    for (uint8_t i = 0; i < filter->mat.k.numRows * filter->mat.k.numCols; i++)
        filter->data.k[i] *= adaptive_gain;

    for (uint8_t row = 4; row < 6; row++)
    {
        for (uint8_t col = 0; col < 3; col++)
            filter->data.k[row * 3 + col] *= orientation_cosine[row - 4] / HALF_PI_;
    }

    filter->mat.cache_vector[0].numRows = filter->mat.k.numRows;
    filter->mat.cache_vector[0].numCols = 1;
    filter->status = arm_mat_mult_f32(&filter->mat.k, &filter->mat.cache_vector[1],
                                      &filter->mat.cache_vector[0]);
    if (filter->status != ARM_MATH_SUCCESS)
        return;

    if (filter->chi_square_test.result)
    {
        filter->data.cache_vector[0][4] =
            clamp(filter->data.cache_vector[0][4], -1e-2f * filter->dt, 1e-2f * filter->dt);
        filter->data.cache_vector[0][5] =
            clamp(filter->data.cache_vector[0][5], -1e-2f * filter->dt, 1e-2f * filter->dt);
    }

    // 重力观测不能直接修正航向分量，保持原算法行为。
    filter->data.cache_vector[0][3] = 0.0f;

    filter->status = arm_mat_add_f32(&filter->mat.xhatminus,
                                     &filter->mat.cache_vector[0],
                                     &filter->mat.xhat);
    if (filter->status != ARM_MATH_SUCCESS)
        return;

    const float norm_square =
        filter->data.xhat[0] * filter->data.xhat[0] +
        filter->data.xhat[1] * filter->data.xhat[1] +
        filter->data.xhat[2] * filter->data.xhat[2] +
        filter->data.xhat[3] * filter->data.xhat[3];
    const float inverse_norm = inv_sqrt(norm_square);
    if (inverse_norm <= 0.0f)
    {
        fallback_to_priori(filter);
        filter->skip_step[4] = true;
        return;
    }

    for (uint8_t i = 0; i < 4; i++)
        filter->data.xhat[i] *= inverse_norm;
}

void QuaternionEKF::update_state_transition(float dt)
{
    std::memset(kalman_.data.a, 0, sizeof(kalman_.data.a));
    for (uint8_t i = 0; i < 6; i++)
        kalman_.data.a[i * 6 + i] = 1.0f;

    const float half_gyro_dt[3] = {
        0.5f * gyro_[0] * dt,
        0.5f * gyro_[1] * dt,
        0.5f * gyro_[2] * dt,
    };

    kalman_.data.a[1] = -half_gyro_dt[0];
    kalman_.data.a[2] = -half_gyro_dt[1];
    kalman_.data.a[3] = -half_gyro_dt[2];
    kalman_.data.a[6] = half_gyro_dt[0];
    kalman_.data.a[8] = half_gyro_dt[2];
    kalman_.data.a[9] = -half_gyro_dt[1];
    kalman_.data.a[12] = half_gyro_dt[1];
    kalman_.data.a[13] = -half_gyro_dt[2];
    kalman_.data.a[15] = half_gyro_dt[0];
    kalman_.data.a[18] = half_gyro_dt[2];
    kalman_.data.a[19] = half_gyro_dt[1];
    kalman_.data.a[20] = -half_gyro_dt[0];
}

void QuaternionEKF::update_noise(float dt)
{
    std::memset(kalman_.data.q, 0, sizeof(kalman_.data.q));
    std::memset(kalman_.data.r, 0, sizeof(kalman_.data.r));

    kalman_.data.q[0] = config_.quaternion_process_noise * dt;
    kalman_.data.q[7] = config_.quaternion_process_noise * dt;
    kalman_.data.q[14] = config_.quaternion_process_noise * dt;
    kalman_.data.q[21] = config_.quaternion_process_noise * dt;
    kalman_.data.q[28] = config_.gyro_bias_process_noise * dt;
    kalman_.data.q[35] = config_.gyro_bias_process_noise * dt;

    kalman_.data.r[0] = config_.accel_measure_noise;
    kalman_.data.r[4] = config_.accel_measure_noise;
    kalman_.data.r[8] = config_.accel_measure_noise;
}

void QuaternionEKF::apply_gyro_bias_fading()
{
    if (kalman_.get_status() != ARM_MATH_SUCCESS || kalman_.skip_step[4] ||
        config_.fading_factor >= 1.0f)
    {
        return;
    }

    kalman_.data.p[28] /= config_.fading_factor;
    kalman_.data.p[35] /= config_.fading_factor;
}

void QuaternionEKF::update_output()
{
    for (uint8_t i = 0; i < 4; i++)
        output_.quaternion[i] = kalman_.data.xhat[i];

    output_.gyro_bias[0] = kalman_.data.xhat[4];
    output_.gyro_bias[1] = kalman_.data.xhat[5];
    output_.gyro_bias[2] = gyro_bias_z_;
}


#include <cmath>
#include <cstring>

// 旧 AHRS.cpp 带来的宏。主机端 <cmath> 已经定义 M_PI,不能无条件重定义(会撞 -Werror);
// ARM 端不定义,所以由这里补上。三处用法都在本文件的 AHRS_QuaternionEKF 部分。
#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

AHRS_QuaternionEKF::AHRS_QuaternionEKF(const AHRS_QuaternionEKF_Config_S &cfg)
    : cfg_(cfg)
{
}

/**
 * @brief 初始化 AHRS 参数、外部零漂和初始航向
 */
bool AHRS_QuaternionEKF::init()
{
    initialized_ = false;
    aligned_ = false;
    status_ = ARM_MATH_ARGUMENT_ERROR;

    if (!validate_config())
        return false;

    float mapped_bias[3] = {};
    map_vector(cfg_.gyro_bias, mapped_bias);
    quaternion_from_euler(cfg_.initial_yaw, 0.0f, 0.0f, quaternion_);

    const QuaternionEKF_Config_S ekf_config = {
        cfg_.quaternion_process_noise,
        cfg_.bias_process_noise,
        cfg_.accel_measure_noise,
        cfg_.fading_factor,
        cfg_.gravity,
        cfg_.chi_square_threshold,
    };

    if (!quaternion_ekf_.init(ekf_config, mapped_bias, quaternion_))
    {
        status_ = quaternion_ekf_.get_status();
        return false;
    }

    Accel_Gate_Params_S gate_params = {};
    gate_params.enabled = cfg_.gate_enabled;
    gate_params.limit_angle_rad = cfg_.gate_limit_angle_rad;
    gate_params.gravity_mps2 = cfg_.gravity;    // 复用配置里的重力,不另立字段
    gate_params.trust_streak_s = cfg_.gate_trust_streak_s;
    quaternion_ekf_.set_gate(gate_params);

    initialized_ = true;
    status_ = ARM_MATH_SUCCESS;
    update_euler();
    return true;
}

/**
 * @brief 映射 IMU 数据并更新姿态
 */
bool AHRS_QuaternionEKF::update(const float gyro[3], const float accel[3], float dt)
{
    if (!initialized_ || gyro == nullptr || accel == nullptr ||
        !is_valid_float(dt) || dt <= 0.0f || dt > cfg_.max_dt)
    {
        status_ = ARM_MATH_ARGUMENT_ERROR;
        return false;
    }

    for (uint8_t i = 0; i < 3; i++)
    {
        if (!is_valid_float(gyro[i]) || !is_valid_float(accel[i]))
        {
            status_ = ARM_MATH_NANINF;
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

    if (!quaternion_ekf_.update(mapped_gyro, mapped_accel, dt))
    {
        status_ = quaternion_ekf_.get_status();
        return false;
    }

    quaternion_ekf_.get_quaternion(quaternion_);
    update_euler();
    status_ = ARM_MATH_SUCCESS;
    return true;
}

/**
 * @brief 更新三轴外部陀螺仪零漂
 */
void AHRS_QuaternionEKF::set_gyro_bias(const float bias[3])
{
    if (bias == nullptr)
    {
        status_ = ARM_MATH_ARGUMENT_ERROR;
        return;
    }

    for (uint8_t i = 0; i < 3; i++)
    {
        if (!is_valid_float(bias[i]))
        {
            status_ = ARM_MATH_NANINF;
            return;
        }
        cfg_.gyro_bias[i] = bias[i];
    }

    if (initialized_)
    {
        float mapped_bias[3] = {};
        map_vector(cfg_.gyro_bias, mapped_bias);
        if (!quaternion_ekf_.set_gyro_bias(mapped_bias))
        {
            status_ = quaternion_ekf_.get_status();
            return;
        }
    }

    status_ = ARM_MATH_SUCCESS;
}

/**
 * @brief 更新三轴加速度计零偏
 * @note bias 使用 IMU 原始传感器 XYZ 坐标，仅用于输入校准。
 */
void AHRS_QuaternionEKF::set_accel_bias(const float bias[3])
{
    if (bias == nullptr)
    {
        status_ = ARM_MATH_ARGUMENT_ERROR;
        return;
    }

    for (uint8_t i = 0; i < 3; i++)
    {
        if (!is_valid_float(bias[i]))
        {
            status_ = ARM_MATH_NANINF;
            return;
        }
        cfg_.accel_bias[i] = bias[i];
    }

    status_ = ARM_MATH_SUCCESS;
}

/**
 * @brief 重设 yaw，同时保持当前 roll/pitch
 */
void AHRS_QuaternionEKF::set_yaw(float yaw)
{
    if (!is_valid_float(yaw))
    {
        status_ = ARM_MATH_NANINF;
        return;
    }

    cfg_.initial_yaw = yaw;
    quaternion_from_euler(yaw, aligned_ ? roll_ : 0.0f, aligned_ ? pitch_ : 0.0f, quaternion_);

    if (initialized_ && !quaternion_ekf_.set_quaternion(quaternion_))
    {
        status_ = quaternion_ekf_.get_status();
        return;
    }

    update_euler();
    status_ = ARM_MATH_SUCCESS;
}

void AHRS_QuaternionEKF::get_quaternion(float out[4]) const
{
    if (out != nullptr)
        std::memcpy(out, quaternion_, sizeof(quaternion_));
}

float AHRS_QuaternionEKF::get_yaw() const
{
    return yaw_;
}

float AHRS_QuaternionEKF::get_roll() const
{
    return roll_;
}

float AHRS_QuaternionEKF::get_pitch() const
{
    return pitch_;
}

float AHRS_QuaternionEKF::get_yaw_deg() const
{
    return yaw_ * (180.0f / M_PI);
}

float AHRS_QuaternionEKF::get_roll_deg() const
{
    return roll_ * (180.0f / M_PI);
}

float AHRS_QuaternionEKF::get_pitch_deg() const
{
    return pitch_ * (180.0f / M_PI);
}

bool AHRS_QuaternionEKF::is_ready() const
{
    return initialized_ && aligned_ && status_ == ARM_MATH_SUCCESS && quaternion_ekf_.is_ready();
}

AHRS_Status AHRS_QuaternionEKF::get_status() const
{
    const arm_status status = (status_ != ARM_MATH_SUCCESS) ? status_ : quaternion_ekf_.get_status();

    switch (status)
    {
    case ARM_MATH_SUCCESS:
        return AHRS_Status::Ok;
    case ARM_MATH_NANINF:
        return AHRS_Status::NanInf;
    default:
        return AHRS_Status::ArgumentError;
    }
}

bool AHRS_QuaternionEKF::is_valid_float(float value)
{
    return std::isfinite(value);
}

float AHRS_QuaternionEKF::clamp(float value, float min, float max)
{
    if (value < min)
        return min;
    if (value > max)
        return max;
    return value;
}

float AHRS_QuaternionEKF::norm3(const float data[3])
{
    const float square = data[0] * data[0] + data[1] * data[1] + data[2] * data[2];
    if (!is_valid_float(square) || square <= 1e-12f)
        return 0.0f;
    return sqrtf(square);
}

void AHRS_QuaternionEKF::quaternion_from_euler(float yaw, float roll, float pitch, float out[4])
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

bool AHRS_QuaternionEKF::validate_config() const
{
    if (!validate_axis_map() ||
        !is_valid_float(cfg_.initial_yaw) ||
        !is_valid_float(cfg_.gravity) || cfg_.gravity <= 0.0f ||
        !is_valid_float(cfg_.quaternion_process_noise) || cfg_.quaternion_process_noise <= 0.0f ||
        !is_valid_float(cfg_.bias_process_noise) || cfg_.bias_process_noise <= 0.0f ||
        !is_valid_float(cfg_.accel_measure_noise) || cfg_.accel_measure_noise <= 0.0f ||
        !is_valid_float(cfg_.fading_factor) || cfg_.fading_factor <= 0.0f || cfg_.fading_factor > 1.0f ||
        !is_valid_float(cfg_.chi_square_threshold) || cfg_.chi_square_threshold <= 0.0f ||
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

bool AHRS_QuaternionEKF::validate_axis_map() const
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

void AHRS_QuaternionEKF::map_vector(const float input[3], float output[3]) const
{
    for (uint8_t i = 0; i < 3; i++)
    {
        const int8_t map = cfg_.axis_map[i];
        const uint8_t source = static_cast<uint8_t>((map < 0 ? -map : map) - 1);
        output[i] = map < 0 ? -input[source] : input[source];
    }
}

bool AHRS_QuaternionEKF::align_with_gravity(const float accel[3])
{
    const float accel_norm = norm3(accel);
    if (accel_norm <= 0.0f || fabsf(accel_norm - cfg_.gravity) > ACCEL_ALIGN_TOLERANCE_)
        return false;

    roll_ = atan2f(accel[1], accel[2]);
    pitch_ = atan2f(-accel[0], sqrtf(accel[1] * accel[1] + accel[2] * accel[2]));
    yaw_ = cfg_.initial_yaw;

    quaternion_from_euler(yaw_, roll_, pitch_, quaternion_);
    if (!quaternion_ekf_.set_quaternion(quaternion_))
        return false;

    aligned_ = true;
    return true;
}

void AHRS_QuaternionEKF::update_euler()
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

void QuaternionEKF::set_gate(const Accel_Gate_Params_S &gate_params)
{
    gate_.set_params(gate_params);
}
