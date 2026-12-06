#include "KalmanFilter.h"

#include <cstring>

/**
 * @brief 初始化 Kalman 滤波器及全部 CMSIS 矩阵实例
 */
bool KalmanFilter::init(KalmanFilter_Config_S config)
{
    initialized_ = false;
    status = ARM_MATH_ARGUMENT_ERROR;

    if (config.state_size == 0 || config.state_size > KALMAN_FILTER_MAX_STATE_SIZE ||
        config.control_size > KALMAN_FILTER_MAX_CONTROL_SIZE ||
        config.measure_size == 0 || config.measure_size > KALMAN_FILTER_MAX_MEASURE_SIZE)
    {
        status = ARM_MATH_LENGTH_ERROR;
        return false;
    }

    state_size = config.state_size;
    control_size = config.control_size;
    measure_size = config.measure_size;
    dt = 0.0f;

    std::memset(measured_vector, 0, sizeof(measured_vector));
    std::memset(control_vector, 0, sizeof(control_vector));
    std::memset(output, 0, sizeof(output));
    chi_square_test = {};
    mat = {};
    data = {};
    std::memset(user_function, 0, sizeof(user_function));
    std::memset(skip_step, 0, sizeof(skip_step));
    std::memset(last_xhat_, 0, sizeof(last_xhat_));
    std::memset(last_p_, 0, sizeof(last_p_));

    const uint8_t max_dim = state_size > measure_size ? state_size : measure_size;

    arm_mat_init_f32(&chi_square_test.chi_square_matrix, 1, 1, chi_square_test.chi_square_data);
    arm_mat_init_f32(&mat.xhat, state_size, 1, data.xhat);
    arm_mat_init_f32(&mat.xhatminus, state_size, 1, data.xhatminus);
    arm_mat_init_f32(&mat.z, measure_size, 1, data.z);

    if (control_size > 0)
    {
        arm_mat_init_f32(&mat.u, control_size, 1, data.u);
        arm_mat_init_f32(&mat.b, state_size, control_size, data.b);
    }

    arm_mat_init_f32(&mat.a, state_size, state_size, data.a);
    arm_mat_init_f32(&mat.at, state_size, state_size, data.at);
    arm_mat_init_f32(&mat.h, measure_size, state_size, data.h);
    arm_mat_init_f32(&mat.ht, state_size, measure_size, data.ht);
    arm_mat_init_f32(&mat.p, state_size, state_size, data.p);
    arm_mat_init_f32(&mat.pminus, state_size, state_size, data.pminus);
    arm_mat_init_f32(&mat.q, state_size, state_size, data.q);
    arm_mat_init_f32(&mat.r, measure_size, measure_size, data.r);
    arm_mat_init_f32(&mat.k, state_size, measure_size, data.k);
    arm_mat_init_f32(&mat.k_denominator, measure_size, measure_size, data.k_denominator);
    arm_mat_init_f32(&mat.cache_matrix[0], max_dim, max_dim, data.cache_matrix[0]);
    arm_mat_init_f32(&mat.cache_matrix[1], max_dim, max_dim, data.cache_matrix[1]);
    arm_mat_init_f32(&mat.cache_vector[0], max_dim, 1, data.cache_vector[0]);
    arm_mat_init_f32(&mat.cache_vector[1], max_dim, 1, data.cache_vector[1]);

    initialized_ = true;
    status = ARM_MATH_SUCCESS;
    return true;
}

/**
 * @brief 执行完整 Kalman 更新
 */
bool KalmanFilter::update()
{
    if (!initialized_)
        return false;

    backup_state();
    status = ARM_MATH_SUCCESS;

    measurement_update();
    run_user_function(0);
    xhatminus_update();
    run_user_function(1);
    pminus_update();
    run_user_function(2);
    k_update();
    run_user_function(3);
    xhat_update();
    run_user_function(4);
    p_update();
    run_user_function(5);
    run_user_function(6);

    if (!is_ready())
    {
        rollback_state();
        return false;
    }

    commit_output();
    return true;
}

/**
 * @brief 只执行状态与协方差预测
 */
bool KalmanFilter::predict()
{
    if (!initialized_)
        return false;

    backup_state();
    status = ARM_MATH_SUCCESS;

    xhatminus_update();
    run_user_function(1);
    pminus_update();
    run_user_function(2);

    if (!is_ready())
    {
        rollback_state();
        return false;
    }

    std::memcpy(data.xhat, data.xhatminus, sizeof(float) * state_size);
    std::memcpy(data.p, data.pminus, sizeof(float) * state_size * state_size);
    commit_output();
    return true;
}

bool KalmanFilter::is_ready() const
{
    return initialized_ && status == ARM_MATH_SUCCESS;
}

arm_status KalmanFilter::get_status() const
{
    return status;
}

const float *KalmanFilter::get_output() const
{
    return output;
}

void KalmanFilter::backup_state()
{
    std::memcpy(last_xhat_, data.xhat, sizeof(float) * state_size);
    std::memcpy(last_p_, data.p, sizeof(float) * state_size * state_size);
}

void KalmanFilter::rollback_state()
{
    std::memcpy(data.xhat, last_xhat_, sizeof(float) * state_size);
    std::memcpy(data.p, last_p_, sizeof(float) * state_size * state_size);
    std::memcpy(output, last_xhat_, sizeof(float) * state_size);
}

void KalmanFilter::commit_output()
{
    std::memcpy(output, data.xhat, sizeof(float) * state_size);
}

bool KalmanFilter::set_status(arm_status new_status)
{
    if (status != ARM_MATH_SUCCESS)
        return false;

    status = new_status;
    return status == ARM_MATH_SUCCESS;
}

void KalmanFilter::run_user_function(uint8_t index)
{
    if (is_ready() && index < 7 && user_function[index] != nullptr)
        user_function[index](this);
}

void KalmanFilter::measurement_update()
{
    if (!is_ready())
        return;

    std::memcpy(data.z, measured_vector, sizeof(float) * measure_size);
    std::memset(measured_vector, 0, sizeof(float) * measure_size);

    if (control_size > 0)
        std::memcpy(data.u, control_vector, sizeof(float) * control_size);
}

void KalmanFilter::xhatminus_update()
{
    if (!is_ready() || skip_step[0])
        return;

    if (control_size > 0)
    {
        mat.cache_vector[0].numRows = state_size;
        mat.cache_vector[0].numCols = 1;
        if (!set_status(arm_mat_mult_f32(&mat.a, &mat.xhat, &mat.cache_vector[0])))
            return;

        mat.cache_vector[1].numRows = state_size;
        mat.cache_vector[1].numCols = 1;
        if (!set_status(arm_mat_mult_f32(&mat.b, &mat.u, &mat.cache_vector[1])))
            return;

        set_status(arm_mat_add_f32(&mat.cache_vector[0], &mat.cache_vector[1], &mat.xhatminus));
    }
    else
    {
        set_status(arm_mat_mult_f32(&mat.a, &mat.xhat, &mat.xhatminus));
    }
}

void KalmanFilter::pminus_update()
{
    if (!is_ready() || skip_step[1])
        return;

    if (!set_status(arm_mat_trans_f32(&mat.a, &mat.at)))
        return;

    if (!set_status(arm_mat_mult_f32(&mat.a, &mat.p, &mat.pminus)))
        return;

    mat.cache_matrix[0].numRows = mat.pminus.numRows;
    mat.cache_matrix[0].numCols = mat.at.numCols;
    if (!set_status(arm_mat_mult_f32(&mat.pminus, &mat.at, &mat.cache_matrix[0])))
        return;

    set_status(arm_mat_add_f32(&mat.cache_matrix[0], &mat.q, &mat.pminus));
}

void KalmanFilter::k_update()
{
    if (!is_ready() || skip_step[2])
        return;

    if (!set_status(arm_mat_trans_f32(&mat.h, &mat.ht)))
        return;

    mat.cache_matrix[0].numRows = mat.h.numRows;
    mat.cache_matrix[0].numCols = mat.pminus.numCols;
    if (!set_status(arm_mat_mult_f32(&mat.h, &mat.pminus, &mat.cache_matrix[0])))
        return;

    mat.cache_matrix[1].numRows = mat.cache_matrix[0].numRows;
    mat.cache_matrix[1].numCols = mat.ht.numCols;
    if (!set_status(arm_mat_mult_f32(&mat.cache_matrix[0], &mat.ht, &mat.cache_matrix[1])))
        return;

    mat.k_denominator.numRows = mat.r.numRows;
    mat.k_denominator.numCols = mat.r.numCols;
    if (!set_status(arm_mat_add_f32(&mat.cache_matrix[1], &mat.r, &mat.k_denominator)))
        return;

    if (!set_status(arm_mat_inverse_f32(&mat.k_denominator, &mat.cache_matrix[1])))
        return;

    mat.cache_matrix[0].numRows = mat.pminus.numRows;
    mat.cache_matrix[0].numCols = mat.ht.numCols;
    if (!set_status(arm_mat_mult_f32(&mat.pminus, &mat.ht, &mat.cache_matrix[0])))
        return;

    set_status(arm_mat_mult_f32(&mat.cache_matrix[0], &mat.cache_matrix[1], &mat.k));
}

void KalmanFilter::xhat_update()
{
    if (!is_ready() || skip_step[3])
        return;

    mat.cache_vector[0].numRows = mat.h.numRows;
    mat.cache_vector[0].numCols = 1;
    if (!set_status(arm_mat_mult_f32(&mat.h, &mat.xhatminus, &mat.cache_vector[0])))
        return;

    mat.cache_vector[1].numRows = mat.z.numRows;
    mat.cache_vector[1].numCols = 1;
    if (!set_status(arm_mat_sub_f32(&mat.z, &mat.cache_vector[0], &mat.cache_vector[1])))
        return;

    mat.cache_vector[0].numRows = mat.k.numRows;
    mat.cache_vector[0].numCols = 1;
    if (!set_status(arm_mat_mult_f32(&mat.k, &mat.cache_vector[1], &mat.cache_vector[0])))
        return;

    set_status(arm_mat_add_f32(&mat.xhatminus, &mat.cache_vector[0], &mat.xhat));
}

void KalmanFilter::p_update()
{
    if (!is_ready() || skip_step[4])
        return;

    mat.cache_matrix[0].numRows = mat.k.numRows;
    mat.cache_matrix[0].numCols = mat.h.numCols;
    if (!set_status(arm_mat_mult_f32(&mat.k, &mat.h, &mat.cache_matrix[0])))
        return;

    mat.cache_matrix[1].numRows = mat.cache_matrix[0].numRows;
    mat.cache_matrix[1].numCols = mat.pminus.numCols;
    if (!set_status(arm_mat_mult_f32(&mat.cache_matrix[0], &mat.pminus, &mat.cache_matrix[1])))
        return;

    set_status(arm_mat_sub_f32(&mat.pminus, &mat.cache_matrix[1], &mat.p));
}
