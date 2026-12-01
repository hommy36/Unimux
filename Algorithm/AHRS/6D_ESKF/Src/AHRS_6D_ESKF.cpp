#include "AHRS_6D_ESKF.h"

#include "AHRS.h"   // 取 AHRS_Status 的枚举值(定义在包装层,实现头只前置声明)

#include "arm_math.h"

#include <algorithm>
#include <cmath>
#include <optional>

namespace
{
/**
 * @brief 判断三维向量是否为有限值。
 * @param vector 待检查的三维向量。
 * @return true 三个分量均为有限值。
 */
[[nodiscard]] bool is_finite_vector3(const float (&vector)[3])
{
    return std::isfinite(vector[0]) && std::isfinite(vector[1]) && std::isfinite(vector[2]);
}
}

/**
 * @brief 初始化滤波器：拷贝参数、写入初始姿态与零偏、复位协方差
 * @param params 滤波器参数
 * @param init_quaternion 初始姿态四元数
 * @param init_gyro_bias_rads 初始陀螺仪零偏，rad/s；Z 轴不参与在线估计
 */
void ESKF_6D::init(const ESKF_Params_S &params, Quaternion_F32 init_quaternion,
                   const float (&init_gyro_bias_rads)[3])
{
    params_ = params;

    // 归一化初始四元数
    QuaternionMath::normalize(init_quaternion);
    nominal_state_.quaternion = init_quaternion;

    // 初始化陀螺仪零偏
    for (std::size_t axis = 0; axis < VECTOR_SIZE; axis++)
        nominal_state_.gyro_bias_rads[axis] = init_gyro_bias_rads[axis];

    reset_covariance();
}

/**
 * @brief 装载加速度门控参数。
 * @param gate_params 门控参数；不调用本接口时 AccelGate 用自己那份默认值（门控开着）
 */
void ESKF_6D::set_gate(const Accel_Gate_Params_S &gate_params)
{
    gate_.set_params(gate_params);
}

/**
 * @brief 同步独立 ZARU 估计的 Z 轴零偏。
 * @note Z 轴零偏不属于五维误差状态，本接口只更新名义状态中用于预测扣除的值。
 */
bool ESKF_6D::set_external_z_gyro_bias(float bias_rads)
{
    if (!std::isfinite(bias_rads))
        return false;

    nominal_state_.gyro_bias_rads[2] = bias_rads;
    return true;
}

/**
 * @brief 陀螺仪预测：扣除零偏后积分姿态并递推误差协方差
 * @param gyro_rads 机体系三轴角速度，rad/s
 * @param dt_s 时间间隔
 */
void ESKF_6D::predict(const float (&gyro_rads)[3], float dt_s)
{
    if (!is_finite_vector3(gyro_rads) || !std::isfinite(dt_s) || dt_s <= 0.0f)
        return;

    // 去零偏
    const float corrected_gyro_rads[3] = {
        gyro_rads[0] - nominal_state_.gyro_bias_rads[0],
        gyro_rads[1] - nominal_state_.gyro_bias_rads[1],
        gyro_rads[2] - nominal_state_.gyro_bias_rads[2]
    };

    // 积分四元数更新名义状态
    Quaternion_F32 predicted_quaternion = nominal_state_.quaternion;
    if (!QuaternionMath::integrate_body_rate(predicted_quaternion, corrected_gyro_rads, dt_s))
        return;

    nominal_state_.quaternion = predicted_quaternion;   // 更新名义状态
    predict_covariance(corrected_gyro_rads, dt_s);
}

/**
 * @brief 加速度方向修正：运行模长门控并执行卡尔曼更新
 * @param accel_mps2 机体系三轴加速度，m/s^2
 * @param output 诊断输出：姿态、零偏、本帧是否应用修正与模长误差
 * @param dt_s 时间间隔
 */
void ESKF_6D::correct_accel(const float (&accel_mps2)[3], ESKF_Output_S &output, float dt_s)
{
    output.is_accel_correction_applied = false;
    output.gate_accel_norm_error = 0.0f;

    if (!is_finite_vector3(accel_mps2) || !std::isfinite(dt_s) || dt_s <= 0.0f)
        return;

    const float local_gravity = params_.local_gravity_mps2;
    if (!std::isfinite(local_gravity) || local_gravity <= 1.0e-6f)
        return;

    // 将加速度归一化为单位向量
    float accel_unit[VECTOR_SIZE];
    const float accel_norm = std::sqrt(accel_mps2[0] * accel_mps2[0] +
                                       accel_mps2[1] * accel_mps2[1] +
                                       accel_mps2[2] * accel_mps2[2]);

    // 避免无效归一化
    if (!std::isfinite(accel_norm) || accel_norm <= 1.0e-6f)
        return;

    for (std::size_t axis = 0; axis < VECTOR_SIZE; axis++)
        accel_unit[axis] = accel_mps2[axis] / accel_norm;

    // 当前姿态预测出的机体系重力方向
    float predicted_gravity_unit[VECTOR_SIZE];
    QuaternionMath::inverse_rotate_vector(  // 将导航系重力方向旋转到机体系
        nominal_state_.quaternion, params_.gravity_unit, predicted_gravity_unit);

    output.gate_accel_norm_error = std::fabs(accel_norm - local_gravity) / local_gravity;

    // 门控:关门就整帧不喂加速度,等价于 VQF 关门时不调 updateAcc
    // 判据看模长相对误差,由 AccelGate 自己那份参数给门限;enabled=false 时它恒返回 true
    if (!gate_.update(accel_norm, dt_s))
        return;

    const float base_noise_std = params_.noise.accel_direction_noise_std_rad;
    const std::optional<float> nis = prepare_direction_correction(
        accel_unit, predicted_gravity_unit, base_noise_std);
    if (!nis.has_value())
        return;

    // 原版的噪声倍率、最小回正速率、扰动态这些策略都不移植,只留"喂不喂"这一个开关。
    // 零偏更新资格由 params_.estimate_bias 给:打开后用**被门控接受的**样本学 X/Y 零偏。
    // 门控关掉时等于每帧都学 —— 动态期的线加速度会把零偏带偏,所以通常要和门控一起用。
    output.is_accel_correction_applied = apply_direction_correction(
        predicted_gravity_unit, base_noise_std, base_noise_std,
        params_.estimate_bias, dt_s, 0.0f, 0.0f);
}

/**
 * @brief 准备方向观测：计算新息、观测雅可比、新息协方差与 NIS。
 * @param measured_unit 归一化加速度方向。
 * @param predicted_gravity_unit 预测的机体系重力方向。
 * @param base_noise_std 基础测量噪声标准差，rad。
 * @return 成功返回 NIS，失败返回 std::nullopt。
 */
std::optional<float> ESKF_6D::prepare_direction_correction(
    const float (&measured_unit)[3], const float (&predicted_gravity_unit)[3],
    float base_noise_std)
{
    // 标准差必须是有限正数
    if (!std::isfinite(base_noise_std) || base_noise_std <= 0.0f)
        return std::nullopt;

    const float base_variance = base_noise_std * base_noise_std;

    // 防止平方后上溢，或者下溢为零
    if (!std::isfinite(base_variance) || base_variance <= 0.0f)
        return std::nullopt;

    for (std::size_t axis = 0; axis < VECTOR_SIZE; axis++)
    {
        if (!std::isfinite(measured_unit[axis]) ||
            !std::isfinite(predicted_gravity_unit[axis]))
            return std::nullopt;
    }

    // 计算新息
    for (std::size_t axis = 0; axis < MEASURE_SIZE; axis++)
        y[axis] = measured_unit[axis] - predicted_gravity_unit[axis];

    // 构造 H
    H[0][1] = -predicted_gravity_unit[2];
    H[0][2] = predicted_gravity_unit[1];
    H[1][0] = predicted_gravity_unit[2];
    H[1][2] = -predicted_gravity_unit[0];
    H[2][0] = -predicted_gravity_unit[1];
    H[2][1] = predicted_gravity_unit[0];

    // 使用未缩放的基础 R 计算 NIS，使门限不随当前门控倍率改变。
    for (std::size_t axis = 0; axis < MEASURE_SIZE; axis++)
        R[axis][axis] = base_variance;

    // 计算 S

    arm_matrix_instance_f32 p_matrix = {   // P：5x5
        ERROR_STATE_SIZE, ERROR_STATE_SIZE, &P[0][0]
    };
    arm_matrix_instance_f32 h_matrix = {    // H：3x5
        MEASURE_SIZE, ERROR_STATE_SIZE, &H[0][0]
    };
    arm_matrix_instance_f32 h_transpose_matrix = {  // H^T：5x3
        ERROR_STATE_SIZE, MEASURE_SIZE, &cache_.cache_5x3[0][0][0]
    };
    arm_matrix_instance_f32 p_h_transpose_matrix = {   // P * H^T：5x3
        ERROR_STATE_SIZE, MEASURE_SIZE, &cache_.cache_5x3[1][0][0]
    };
    arm_matrix_instance_f32 s_matrix = {    // S：3x3
        MEASURE_SIZE, MEASURE_SIZE, &S[0][0]
    };

    arm_mat_trans_f32(&h_matrix, &h_transpose_matrix);  // H^T
    arm_mat_mult_f32(&p_matrix, &h_transpose_matrix, &p_h_transpose_matrix); // P * H^T
    arm_mat_mult_f32(&h_matrix, &p_h_transpose_matrix, &s_matrix); // H * P * H^T

    // 计算 S = H * P * H^T + R
    for (std::size_t i = 0; i < MEASURE_SIZE; i++)
    {
        for (std::size_t j = 0; j < MEASURE_SIZE; j++)
            S[i][j] += R[i][j];
    }

    // 计算 S^-1，供 NIS 和后续方向修正共用。
    if (!invert_innovation_covariance())
        return std::nullopt;

    float inverse_innovation[MEASURE_SIZE] = {};
    for (std::size_t i = 0; i < MEASURE_SIZE; i++)
    {
        for (std::size_t j = 0; j < MEASURE_SIZE; j++)
            inverse_innovation[i] += cache_.cache_3x3[1][i][j] * y[j];
    }

    float nis = 0.0f;
    for (std::size_t i = 0; i < MEASURE_SIZE; i++)
        nis += y[i] * inverse_innovation[i];

    // 有效协方差对应的 NIS 应当有限且非负。
    // 首版遇到负值直接拒绝，后续再根据数值对照设置舍入容差。
    if (!std::isfinite(nis) || nis < 0.0f)
        return std::nullopt;

    return nis;
}

/**
 * @brief 应用方向观测：求解卡尔曼增益、注入误差并更新、重置协方差
 * @param predicted_gravity_unit 预测的机体系重力方向
 * @param base_noise_std 基础测量噪声标准差，rad
 * @param measurement_noise_std 实际使用的测量噪声标准差，rad
 * @param is_bias_update_allowed 是否允许在线更新 X、Y 零偏
 * @param dt_s 时间间隔
 * @param direction_error_rad 测量与预测重力方向夹角，rad
 * @param min_attitude_recovery_rate_rads 最小姿态修正速率，rad/s
 * @return true 修正成功。
 */
bool ESKF_6D::apply_direction_correction(const float (&predicted_gravity_unit)[3],
                                      float base_noise_std, float measurement_noise_std,
                                      bool is_bias_update_allowed, float dt_s,
                                      float direction_error_rad,
                                      float min_attitude_recovery_rate_rads)
{
    if (!std::isfinite(base_noise_std) || base_noise_std <= 0.0f ||
    !std::isfinite(measurement_noise_std) || measurement_noise_std <= 0.0f ||
    !std::isfinite(dt_s) || dt_s <= 0.0f)
        return false;

    // 计算基础与实际测量噪声方差
    const float base_variance = base_noise_std * base_noise_std;
    const float variance = measurement_noise_std * measurement_noise_std;

    if (!std::isfinite(base_variance) || base_variance <= 0.0f ||
        !std::isfinite(variance) || variance <= 0.0f)
        return false;

    // 将实际测量噪声方差加到新息协方差 S 的对角线上，并更新 R。
    for (std::size_t axis = 0; axis < MEASURE_SIZE; axis++)
    {
        S[axis][axis] += variance - base_variance;
        R[axis][axis] = variance;
    }

    // S^-1
    arm_matrix_instance_f32 innovation_covariance_inverse_matrix = {
        MEASURE_SIZE, MEASURE_SIZE, &cache_.cache_3x3[1][0][0]};

    if (variance != base_variance)  // 仅在实际测量噪声方差与基础方差不同时才重新求逆
    {
        if (!invert_innovation_covariance())    // 求解 S^-1
            return false;
    }

    // 计算卡尔曼增益 K = P * H^T * S^-1
    arm_matrix_instance_f32 covariance_h_transpose_matrix = {   // P * H^T：5x3
        ERROR_STATE_SIZE, MEASURE_SIZE, &cache_.cache_5x3[1][0][0]
    };
    arm_matrix_instance_f32 kalman_gain_matrix = {  // K：5x3
        ERROR_STATE_SIZE, MEASURE_SIZE, &K[0][0]
    };
    arm_mat_mult_f32(&covariance_h_transpose_matrix,    // 计算 P * H^T：5x3
                     &innovation_covariance_inverse_matrix,
                     &kalman_gain_matrix);

    if (!is_bias_update_allowed)
    {
        // 最后两行分别对应 bx、by，禁止更新时清零对应 K。
        for (std::size_t row = ERROR_STATE_SIZE - ESTIMATED_BIAS_SIZE; row < ERROR_STATE_SIZE; row++)
        {
            for (std::size_t column = 0; column < MEASURE_SIZE; column++)
                K[row][column] = 0.0f;
        }
    }

    // 加速度只能观测倾斜，不能观测绕重力方向的旋转。
    // 将姿态 Kalman 增益投影到重力方向的切平面，剔除其中绕重力方向旋转的分量。
    float projected_attitude_gain[VECTOR_SIZE][MEASURE_SIZE] = {};

    for (std::size_t row = 0; row < VECTOR_SIZE; row++)
    {
        for (std::size_t column = 0; column < MEASURE_SIZE; column++)
        {
            for (std::size_t k = 0; k < VECTOR_SIZE; k++)
            {
                // T = I - g_b * g_b^T
                const float projection = (row == k ? 1.0f : 0.0f) -
                    predicted_gravity_unit[row] * predicted_gravity_unit[k];

                projected_attitude_gain[row][column] += projection * K[k][column];
            }
        }
    }

    for (std::size_t row = 0; row < VECTOR_SIZE; row++)
    {
        for (std::size_t column = 0; column < MEASURE_SIZE; column++)
            K[row][column] = projected_attitude_gain[row][column];
    }

    // 计算 error_state = K * innovation
    for (std::size_t i = 0; i < ERROR_STATE_SIZE; i++)
    {
        delta_x[i] = 0.0f;
        for (std::size_t j = 0; j < MEASURE_SIZE; j++)
            delta_x[i] += K[i][j] * y[j];
    }

    // 安静恢复时保证姿态至少按设定角速度回正，并同步缩放 K 的姿态行。
    if (min_attitude_recovery_rate_rads > 0.0f)
    {
        const float correction_norm = std::sqrt(    // 计算姿态修正的模长
            delta_x[0] * delta_x[0] + delta_x[1] * delta_x[1] + delta_x[2] * delta_x[2]);
        const float correction_min = std::min(  // 计算最小修正量
            min_attitude_recovery_rate_rads * dt_s, direction_error_rad);

        if (correction_norm > 0.0f && correction_norm < correction_min)
        {
            const float scale = correction_min / correction_norm;
            for (std::size_t row = 0; row < VECTOR_SIZE; row++)
            {
                for (std::size_t column = 0; column < MEASURE_SIZE; column++)
                    K[row][column] *= scale;
                delta_x[row] *= scale;
            }
        }
    }

    // 原版按 runtime_gate.gyro_bias_correction_max_rate_rads2 限制每帧 X、Y 零偏修正量并同步缩放 K 的对应行。
    // 那个限幅只在门控放行零偏更新时才有意义,本版门控不做零偏策略(is_bias_update_allowed 恒为 false),
    // 连同它依赖的 runtime_gate 参数一起不搬。

    update_covariance_joseph();
    inject_error(delta_x);
    reset_error_covariance(delta_x);
    return true;
}

/**
 * @brief 使用 Joseph 形式更新误差协方差，避免产生负方差。
 */
void ESKF_6D::update_covariance_joseph()
{
    // P：5x5
    arm_matrix_instance_f32 p_matrix = {
        ERROR_STATE_SIZE, ERROR_STATE_SIZE, &P[0][0]
    };
    // K：5x3
    arm_matrix_instance_f32 k_matrix = {
        ERROR_STATE_SIZE, MEASURE_SIZE, &K[0][0]
    };
    // H：3x5
    arm_matrix_instance_f32 h_matrix = {
        MEASURE_SIZE, ERROR_STATE_SIZE, &H[0][0]
    };
    // R：3x3
    arm_matrix_instance_f32 r_matrix = {
        MEASURE_SIZE, MEASURE_SIZE, &R[0][0]
    };
    // 三个 5x5 缓存
    arm_matrix_instance_f32 cache0_matrix = {
        ERROR_STATE_SIZE, ERROR_STATE_SIZE, &cache_.cache_5x5[0][0][0]
    };
    arm_matrix_instance_f32 cache1_matrix = {
        ERROR_STATE_SIZE, ERROR_STATE_SIZE, &cache_.cache_5x5[1][0][0]
    };
    arm_matrix_instance_f32 cache2_matrix = {
        ERROR_STATE_SIZE, ERROR_STATE_SIZE, &cache_.cache_5x5[2][0][0]
    };
    // K * R：5x3
    arm_matrix_instance_f32 k_r_matrix = {
        ERROR_STATE_SIZE, MEASURE_SIZE, &cache_.cache_5x3[0][0][0]
    };
    // K^T：3x5
    arm_matrix_instance_f32 k_transpose_matrix = {
        MEASURE_SIZE, ERROR_STATE_SIZE, &cache_.cache_3x5[0][0]
    };

    // 第一部分：A * P * A^T

    // A = I - K * H，即 A
    arm_mat_mult_f32(&k_matrix, &h_matrix, &cache0_matrix);

    for (std::size_t i = 0; i < ERROR_STATE_SIZE; i++)
    {
        for (std::size_t j = 0; j < ERROR_STATE_SIZE; j++)
            cache_.cache_5x5[0][i][j] = (i == j ? 1.0f : 0.0f) - cache_.cache_5x5[0][i][j];
    }

    // cache1 = A * P
    arm_mat_mult_f32(&cache0_matrix, &p_matrix, &cache1_matrix);
    // cache2 = A^T
    arm_mat_trans_f32(&cache0_matrix, &cache2_matrix);
    // cache0 = (A * P) * A^T
    arm_mat_mult_f32(&cache1_matrix, &cache2_matrix, &cache0_matrix);

    // 第二部分：K * R * K^T

    // KR：5x3
    arm_mat_mult_f32(&k_matrix, &r_matrix, &k_r_matrix);

    // K^T：3x5
    arm_mat_trans_f32(&k_matrix, &k_transpose_matrix);

    // cache1 = K * R * K^T
    arm_mat_mult_f32(&k_r_matrix, &k_transpose_matrix, &cache1_matrix);

    // 最后：P = A * P * A^T + K * R * K^T
    for (std::size_t i = 0; i < ERROR_STATE_SIZE; i++)
    {
        for (std::size_t j = 0; j < ERROR_STATE_SIZE; j++)
        {
            P[i][j] = cache_.cache_5x5[0][i][j] + cache_.cache_5x5[1][i][j];
        }
    }

    fix_covariance_symmetry();
}

/**
 * @brief 执行修正并把姿态、欧拉角与零偏写入输出。
 * @param accel_mps2 机体系三轴加速度，m/s^2。
 * @param output 滤波器输出。
 * @param dt_s 距上一帧时间，s。
 */
void ESKF_6D::update(const float (&accel_mps2)[3], ESKF_Output_S &output, float dt_s)
{
    correct_accel(accel_mps2, output, dt_s);

    output.quaternion = nominal_state_.quaternion;

    EulerZYX_F32 euler_angles;
    QuaternionMath::to_euler_zyx(output.quaternion, euler_angles);
    output.roll_rad = euler_angles.roll_rad;
    output.pitch_rad = euler_angles.pitch_rad;
    output.yaw_rad = euler_angles.yaw_rad;

    for (std::size_t axis = 0; axis < VECTOR_SIZE; axis++)
        output.gyro_bias_rads[axis] = nominal_state_.gyro_bias_rads[axis];
}

/**
 * @brief 按初始不确定度参数重置误差协方差矩阵。
 */
void ESKF_6D::reset_covariance()
{
    // 初始化误差状态协方差矩阵
    for (std::size_t i = 0; i < ERROR_STATE_SIZE; i++)
    {
        for (std::size_t j = 0; j < ERROR_STATE_SIZE; j++)
            P[i][j] = 0.0f;
    }

    const ESKF_Initial_Covariance_Params_S &init_cov = params_.initial_covariance;

    // 按初始不确定度赋值
    P[0][0] = init_cov.tilt_std_rad * init_cov.tilt_std_rad;
    P[1][1] = init_cov.tilt_std_rad * init_cov.tilt_std_rad;
    P[2][2] = init_cov.yaw_std_rad * init_cov.yaw_std_rad;
    P[3][3] = init_cov.gyro_bias_std_rads * init_cov.gyro_bias_std_rads;
    P[4][4] = init_cov.gyro_bias_std_rads * init_cov.gyro_bias_std_rads;
}

/**
 * @brief 误差注入后按重置雅可比修正协方差并清零误差状态。
 * @param delta_theta 本次注入的误差状态向量。
 */
void ESKF_6D::reset_error_covariance(const float (&delta_theta)[ERROR_STATE_SIZE])
{
    // 初始化 G 为单位阵
    for (std::size_t i = 0; i < ERROR_STATE_SIZE; i++)
    {
        for (std::size_t j = 0; j < ERROR_STATE_SIZE; j++)
            G_reset[i][j] = (i == j ? 1.0f : 0.0f);
    }
    // 姿态误差的差乘反对称矩阵
    float delta_theta_skew[VECTOR_SIZE][VECTOR_SIZE];
    QuaternionMath::skew_matrix(delta_theta, &delta_theta_skew[0][0]);

    // G 左上角 I - 0.5 * [delta_theta]x
    for (std::size_t i = 0; i < VECTOR_SIZE; i++)
    {
        for (std::size_t j = 0; j < VECTOR_SIZE; j++)
            G_reset[i][j] -= 0.5f * delta_theta_skew[i][j];
    }

    // P：5x5
    arm_matrix_instance_f32 covariance_matrix = {
        ERROR_STATE_SIZE, ERROR_STATE_SIZE, &P[0][0]
    };
    // G：5x5
    arm_matrix_instance_f32 reset_matrix = {
        ERROR_STATE_SIZE, ERROR_STATE_SIZE, &G_reset[0][0]
    };
    // G^T：5x5
    arm_matrix_instance_f32 reset_transpose_matrix = {
        ERROR_STATE_SIZE, ERROR_STATE_SIZE, &cache_.cache_5x5[0][0][0]
    };
    // G * P：5x5
    arm_matrix_instance_f32 reset_covariance_matrix = {
        ERROR_STATE_SIZE, ERROR_STATE_SIZE, &cache_.cache_5x5[1][0][0]
    };

    arm_mat_trans_f32(&reset_matrix, &reset_transpose_matrix);
    arm_mat_mult_f32(&reset_matrix, &covariance_matrix, &reset_covariance_matrix);
    arm_mat_mult_f32(&reset_covariance_matrix, &reset_transpose_matrix, &covariance_matrix);
    fix_covariance_symmetry();

    // 清零误差状态
    for (std::size_t i = 0; i < ERROR_STATE_SIZE; i++)
        delta_x[i] = 0.0f;
}

/**
 * @brief 构造状态转移矩阵与过程噪声，并递推 P = Phi * P * Phi^T + Qd。
 * @param corrected_gyro_rads 扣除零偏后的角速度，rad/s。
 * @param dt_s 预测周期，s。
 */
void ESKF_6D::predict_covariance(const float (&corrected_gyro_rads)[3], float dt_s)
{
    // 清空 Phi 和 Qd
    for (std::size_t i = 0; i < ERROR_STATE_SIZE; i++)
    {
        for (std::size_t j = 0; j < ERROR_STATE_SIZE; j++)
        {
            Phi[i][j] = 0.0f;
            Qd[i][j] = 0.0f;
        }
    }

    // 设置 Phi 为单位阵
    for (std::size_t i = 0; i < ERROR_STATE_SIZE; i++)
        Phi[i][i] = 1.0f;

    // 求角速度的叉乘反对称矩阵 [w^]x
    float gyro_skew[VECTOR_SIZE][VECTOR_SIZE];
    QuaternionMath::skew_matrix(corrected_gyro_rads, &gyro_skew[0][0]);

    // Phi 左上角
    for (std::size_t i = 0; i < VECTOR_SIZE; i++)
    {
        for (std::size_t j = 0; j < VECTOR_SIZE; j++)
            Phi[i][j] -= gyro_skew[i][j] * dt_s;
    }

    // 过程噪声
    const float gyro_noise_variance = params_.noise.gyro_noise_density *
        params_.noise.gyro_noise_density * dt_s;
    const float bias_noise_variance = params_.noise.gyro_bias_random_walk *
        params_.noise.gyro_bias_random_walk * dt_s;

    for (std::size_t axis = 0; axis < VECTOR_SIZE; axis++)
    {
        // Qd 左上角：三轴陀螺仪白噪声
        Qd[axis][axis] = gyro_noise_variance;
    }

    for (std::size_t axis = 0; axis < ESTIMATED_BIAS_SIZE; axis++)
    {
        // Phi 右上角：X、Y 零偏误差耦合到姿态误差
        Phi[axis][axis + VECTOR_SIZE] = -dt_s;

        // Qd 右下角：X、Y 零偏随机游走
        Qd[axis + VECTOR_SIZE][axis + VECTOR_SIZE] = bias_noise_variance;
    }

    arm_matrix_instance_f32 phi_matrix = {  // Phi：5x5
        ERROR_STATE_SIZE, ERROR_STATE_SIZE, &Phi[0][0],
    };
    arm_matrix_instance_f32 covariance_matrix = {   // P：5x5
        ERROR_STATE_SIZE, ERROR_STATE_SIZE, &P[0][0],
    };
    arm_matrix_instance_f32 phi_transpose_matrix = {    // Phi^T：5x5
        ERROR_STATE_SIZE, ERROR_STATE_SIZE, &cache_.cache_5x5[0][0][0]
    };
    arm_matrix_instance_f32 phi_covariance_matrix = {   // Phi * P：5x5
        ERROR_STATE_SIZE, ERROR_STATE_SIZE, &cache_.cache_5x5[1][0][0]
    };
    arm_matrix_instance_f32 predicted_covariance_matrix = { // Phi * P * Phi^T：5x5
        ERROR_STATE_SIZE, ERROR_STATE_SIZE, &cache_.cache_5x5[2][0][0]
    };

    arm_mat_trans_f32(&phi_matrix, &phi_transpose_matrix);  // 计算 Phi^T
    arm_mat_mult_f32(   // 计算 Phi * P
        &phi_matrix, &covariance_matrix, &phi_covariance_matrix);
    arm_mat_mult_f32(   // 计算 Phi * P * Phi^T
        &phi_covariance_matrix, &phi_transpose_matrix, &predicted_covariance_matrix);

    // P = Phi * P * Phi^T + Qd
    for (std::size_t i = 0; i < ERROR_STATE_SIZE; i++)
    {
        for (std::size_t j = 0; j < ERROR_STATE_SIZE; j++)
            P[i][j] = cache_.cache_5x5[2][i][j] + Qd[i][j];
    }

    fix_covariance_symmetry();
}

/**
 * @brief 对协方差上下三角取平均，消除浮点运算造成的不对称。
 */
void ESKF_6D::fix_covariance_symmetry()
{
    // 理论上的协方差为对称矩阵；对上下三角取平均，消除单精度矩阵运算的累计舍入误差。
    for (std::size_t row = 0; row < ERROR_STATE_SIZE; row++)
    {
        for (std::size_t column = row + 1U; column < ERROR_STATE_SIZE; column++)
        {
            const float symmetric_value =
                0.5f * (P[row][column] + P[column][row]);
            P[row][column] = symmetric_value;
            P[column][row] = symmetric_value;
        }
    }
}

/**
 * @brief 将误差状态注入名义状态：姿态右乘指数映射，X、Y 零偏累加。
 * @param[in] correction 误差状态向量 [delta_theta(3), delta_bias_x, delta_bias_y]。
 */
void ESKF_6D::inject_error(const float (&correction)[ERROR_STATE_SIZE])
{
    const float delta_theta[VECTOR_SIZE] = {correction[0], correction[1], correction[2]};

    // 将旋转向量 delta_theta 转换为四元数 delta_quaternion
    Quaternion_F32 delta_quaternion;
    QuaternionMath::exp_map(delta_theta, delta_quaternion);

    // 将 delta_quaternion 应用于当前姿态四元数，得到修正后的四元数
    Quaternion_F32 corrected_quaternion =
        QuaternionMath::multiply(nominal_state_.quaternion, delta_quaternion);
    QuaternionMath::normalize(corrected_quaternion);

    nominal_state_.quaternion = corrected_quaternion;

    // 仅注入 X、Y 零偏误差，Z 轴保持初始化的标定值
    for (std::size_t axis = 0; axis < ESTIMATED_BIAS_SIZE; axis++)
    {
        nominal_state_.gyro_bias_rads[axis] +=
           correction[ERROR_STATE_SIZE - ESTIMATED_BIAS_SIZE + axis];
    }
}

/**
 * @brief 求解新息协方差 S 的逆，结果存入 cache_.cache_3x3[1]。
 * @return true 求逆成功且结果均为有限值。
 */
bool ESKF_6D::invert_innovation_covariance()
{
    for (std::size_t i = 0; i < MEASURE_SIZE; i++)
    {
        for (std::size_t j = 0; j < MEASURE_SIZE; j++)
        {
            const float value = S[i][j];
            if (!std::isfinite(value))
                return false;

            cache_.cache_3x3[0][i][j] = value;
        }
    }

    arm_matrix_instance_f32 src = {
        MEASURE_SIZE, MEASURE_SIZE, &cache_.cache_3x3[0][0][0]};
    arm_matrix_instance_f32 dst = {
        MEASURE_SIZE, MEASURE_SIZE, &cache_.cache_3x3[1][0][0]};

    if (arm_mat_inverse_f32(&src, &dst) != ARM_MATH_SUCCESS)
        return false;
    for (std::size_t i = 0; i < MEASURE_SIZE; i++)
    {
        for (std::size_t j = 0; j < MEASURE_SIZE; j++)
        {
            if (!std::isfinite(cache_.cache_3x3[1][i][j]))
                return false;
        }
    }
    return true;
}

// ============================ AHRS 实现层:6D ESKF ============================

#include <cstring>

namespace
{
constexpr float RAD_TO_DEG = 57.29577951308232f;

// is_ready() 置位前要求喂够的成功帧时长。倾角第一帧就位,这个稳定期没有物理依据,
// 只是给上层一个"启动完成"标志,与 VQF 后端取同一个值。
constexpr float WARMUP_S = 1.0f;
}

AHRS_6D_ESKF::AHRS_6D_ESKF(const AHRS_6D_ESKF_Config_S &cfg)
    : cfg_(cfg)
{
    status_ = AHRS_Status::ArgumentError;    // 状态码不能在成员声明处用枚举值(那里只有前置声明),构造时置位
}

bool AHRS_6D_ESKF::init()
{
    initialized_ = false;
    aligned_ = false;
    ready_ = false;
    status_ = AHRS_Status::ArgumentError;

    if (!validate_config())
        return false;

    eskf_.set_gate(make_gate_params(cfg_));

    // 偏航不可观,内核起手就是单位姿态;倾角等第一帧有效加速度做重力对准时再定。
    // 上电时给真值初值也能跑,但那样会把"对准"这件事留在调用者手里,这里统一交给对准。
    const float identity[4] = {1.0f, 0.0f, 0.0f, 0.0f};
    reset_kernel(identity);

    yaw_offset_ = cfg_.initial_yaw;
    refresh_output();

    warmup_samples_ = static_cast<uint32_t>(WARMUP_S / cfg_.sample_period_s);
    if (warmup_samples_ == 0U)
        warmup_samples_ = 1U;                   // 至少要求一帧
    sample_count_ = 0U;

    initialized_ = true;
    status_ = AHRS_Status::Ok;
    return true;
}

bool AHRS_6D_ESKF::update(const float gyro[3], const float accel[3], float dt)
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

    // 对准不上(模长偏离重力太多)就按初始姿态继续跑,下一帧再试;不拦这一帧
    if (!aligned_)
        align_with_gravity(mapped_accel);

    eskf_.predict(mapped_gyro, dt);
    eskf_.update(mapped_accel, out_, dt);   // 主线语义:update = 方向修正 + 填输出

    refresh_output();

    if (!ready_)
    {
        sample_count_++;
        if (sample_count_ >= warmup_samples_)
            ready_ = true;
    }

    status_ = AHRS_Status::Ok;
    return true;
}

void AHRS_6D_ESKF::set_yaw(float yaw)
{
    if (!is_valid_float(yaw))
    {
        status_ = AHRS_Status::NanInf;
        return;
    }

    // 无磁力计时偏航不可观,内核也没有"设 yaw"的接口;改为在输出上叠一个绕 z 的偏置。
    // 语义与 Mahony / QuaternionEKF 对齐:把**当前**航向设为 yaw —— 所以取增量
    // (yaw − 当前输出),而不是把偏置直接赋成 yaw(那样只在偏置为 0 时才等价)。
    yaw_offset_ += yaw - yaw_;
    refresh_output();
    status_ = AHRS_Status::Ok;
}

void AHRS_6D_ESKF::set_gyro_bias(const float bias[3])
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
        // 内核只估 X、Y;绕重力轴的零偏不可观,Z 由外部 ZARU 或标定给
        if (!eskf_.set_external_z_gyro_bias(cfg_.gyro_bias[2]))
        {
            status_ = AHRS_Status::ArgumentError;
            return;
        }
    }

    status_ = AHRS_Status::Ok;
}

void AHRS_6D_ESKF::set_accel_bias(const float bias[3])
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

void AHRS_6D_ESKF::get_quaternion(float out[4]) const
{
    if (out != nullptr)
        std::memcpy(out, quaternion_, sizeof(quaternion_));
}

float AHRS_6D_ESKF::get_yaw() const
{
    return yaw_;
}

float AHRS_6D_ESKF::get_roll() const
{
    return roll_;
}

float AHRS_6D_ESKF::get_pitch() const
{
    return pitch_;
}

float AHRS_6D_ESKF::get_yaw_deg() const
{
    return yaw_ * RAD_TO_DEG;
}

float AHRS_6D_ESKF::get_roll_deg() const
{
    return roll_ * RAD_TO_DEG;
}

float AHRS_6D_ESKF::get_pitch_deg() const
{
    return pitch_ * RAD_TO_DEG;
}

bool AHRS_6D_ESKF::is_ready() const
{
    return initialized_ && ready_ && aligned_ && status_ == AHRS_Status::Ok;
}

AHRS_Status AHRS_6D_ESKF::get_status() const
{
    return status_;
}

void AHRS_6D_ESKF::get_bias_estimate(float out[3]) const
{
    if (out != nullptr)
        std::memcpy(out, out_.gyro_bias_rads, sizeof(out_.gyro_bias_rads)); // 与 update() 同一坐标系,不再做反映射
}

bool AHRS_6D_ESKF::is_valid_float(float value)
{
    return std::isfinite(value);
}

float AHRS_6D_ESKF::clamp(float value, float min, float max)
{
    if (value < min)
        return min;
    if (value > max)
        return max;
    return value;
}

float AHRS_6D_ESKF::norm3(const float data[3])
{
    const float square = data[0] * data[0] + data[1] * data[1] + data[2] * data[2];
    if (!is_valid_float(square) || square <= 1e-12f)
        return 0.0f;
    return sqrtf(square);
}

void AHRS_6D_ESKF::quaternion_from_euler(float yaw, float roll, float pitch, float out[4])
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

ESKF_Params_S AHRS_6D_ESKF::make_params(const AHRS_6D_ESKF_Config_S &cfg)
{
    ESKF_Params_S params;
    params.noise.gyro_noise_density = cfg.gyro_noise_density;
    params.noise.gyro_bias_random_walk = cfg.gyro_bias_random_walk;
    params.noise.accel_direction_noise_std_rad = cfg.accel_direction_noise_std_rad;
    params.initial_covariance.tilt_std_rad = cfg.tilt_std_rad;
    params.initial_covariance.yaw_std_rad = cfg.yaw_std_rad;
    params.initial_covariance.gyro_bias_std_rads = cfg.gyro_bias_std_rads;
    params.dt_s = cfg.sample_period_s;
    params.local_gravity_mps2 = cfg.local_gravity_mps2;
    params.estimate_bias = cfg.estimate_bias;
    return params;
}

Accel_Gate_Params_S AHRS_6D_ESKF::make_gate_params(const AHRS_6D_ESKF_Config_S &cfg)
{
    Accel_Gate_Params_S gate_params = {};
    gate_params.enabled = cfg.gate_enabled;
    gate_params.limit_angle_rad = cfg.gate_limit_angle_rad;
    gate_params.gravity_mps2 = cfg.local_gravity_mps2;  // 门控与内核共用同一个重力参考,口径才一致
    gate_params.trust_streak_s = cfg.gate_trust_streak_s;
    return gate_params;
}

bool AHRS_6D_ESKF::validate_config() const
{
    if (!validate_axis_map() ||
        !is_valid_float(cfg_.initial_yaw) ||
        !is_valid_float(cfg_.local_gravity_mps2) || cfg_.local_gravity_mps2 <= 0.0f ||
        !is_valid_float(cfg_.sample_period_s) || cfg_.sample_period_s <= 0.0f ||
        !is_valid_float(cfg_.gyro_noise_density) || cfg_.gyro_noise_density <= 0.0f ||
        !is_valid_float(cfg_.gyro_bias_random_walk) || cfg_.gyro_bias_random_walk <= 0.0f ||
        !is_valid_float(cfg_.accel_direction_noise_std_rad) || cfg_.accel_direction_noise_std_rad <= 0.0f ||
        !is_valid_float(cfg_.tilt_std_rad) || cfg_.tilt_std_rad <= 0.0f ||
        !is_valid_float(cfg_.yaw_std_rad) || cfg_.yaw_std_rad <= 0.0f ||
        !is_valid_float(cfg_.gyro_bias_std_rads) || cfg_.gyro_bias_std_rads <= 0.0f ||
        !is_valid_float(cfg_.max_dt) || cfg_.max_dt <= 0.0f)
    {
        return false;
    }

    // 门控参数只在门控开着时才要求合法:关掉时 AccelGate 不碰它们
    if (cfg_.gate_enabled &&
        (!is_valid_float(cfg_.gate_limit_angle_rad) || cfg_.gate_limit_angle_rad <= 0.0f ||
         !is_valid_float(cfg_.gate_trust_streak_s) || cfg_.gate_trust_streak_s < 0.0f))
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

bool AHRS_6D_ESKF::validate_axis_map() const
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

void AHRS_6D_ESKF::map_vector(const float input[3], float output[3]) const
{
    for (uint8_t i = 0; i < 3; i++)
    {
        const int8_t map = cfg_.axis_map[i];
        const uint8_t source = static_cast<uint8_t>((map < 0 ? -map : map) - 1);
        output[i] = map < 0 ? -input[source] : input[source];
    }
}

// 内核只提供 init() 改初始姿态,上电对准就等于按新姿态重来一次:
// 此时还没进估计,重置协方差和 X、Y 零偏没有代价
void AHRS_6D_ESKF::reset_kernel(const float quaternion[4])
{
    const Quaternion_F32 init_quaternion = {quaternion[0], quaternion[1], quaternion[2], quaternion[3]};
    const float init_bias[3] = {0.0f, 0.0f, cfg_.gyro_bias[2]};    // X、Y 由内核自己估,不从配置灌初值
    eskf_.init(make_params(cfg_), init_quaternion, init_bias);
}

bool AHRS_6D_ESKF::align_with_gravity(const float accel[3])
{
    const float accel_norm = norm3(accel);
    if (accel_norm <= 0.0f || fabsf(accel_norm - cfg_.local_gravity_mps2) > ACCEL_ALIGN_TOLERANCE_)
        return false;

    // 用体系重力方向定倾角;偏航不可观,内核起手取 0,偏航由输出侧 yaw_offset_ 给
    roll_ = atan2f(accel[1], accel[2]);
    pitch_ = atan2f(-accel[0], sqrtf(accel[1] * accel[1] + accel[2] * accel[2]));

    float aligned_quaternion[4] = {};
    quaternion_from_euler(0.0f, roll_, pitch_, aligned_quaternion);
    reset_kernel(aligned_quaternion);

    aligned_ = true;
    return true;
}

// q_out = q_yaw ⊗ q_kernel:在导航系上再绕 z 转 yaw_offset
void AHRS_6D_ESKF::refresh_output()
{
    const float half = 0.5f * yaw_offset_;
    const float c = cosf(half);
    const float s = sinf(half);

    quaternion_[0] = c * out_.quaternion.w - s * out_.quaternion.z;
    quaternion_[1] = c * out_.quaternion.x - s * out_.quaternion.y;
    quaternion_[2] = c * out_.quaternion.y + s * out_.quaternion.x;
    quaternion_[3] = c * out_.quaternion.z + s * out_.quaternion.w;

    update_euler();
}

// 与旧 AHRS::update_euler() 完全相同的 ZYX 提取
void AHRS_6D_ESKF::update_euler()
{
    const float w = quaternion_[0];
    const float x = quaternion_[1];
    const float y = quaternion_[2];
    const float z = quaternion_[3];

    yaw_ = atan2f(2.0f * (w * z + x * y), 1.0f - 2.0f * (y * y + z * z));
    roll_ = atan2f(2.0f * (w * x + y * z), 1.0f - 2.0f * (x * x + y * y));
    pitch_ = asinf(clamp(2.0f * (w * y - z * x), -1.0f, 1.0f));
}
