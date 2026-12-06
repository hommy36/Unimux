#ifndef __KALMAN_FILTER_H__
#define __KALMAN_FILTER_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "arm_math.h"

#ifdef __cplusplus
}
#endif

#include <cstdint>

#define KALMAN_FILTER_MAX_STATE_SIZE    6U
#define KALMAN_FILTER_MAX_CONTROL_SIZE  3U
#define KALMAN_FILTER_MAX_MEASURE_SIZE  3U
#define KALMAN_FILTER_MAX_DIM           KALMAN_FILTER_MAX_STATE_SIZE
#define KALMAN_FILTER_MAX_SQUARE        (KALMAN_FILTER_MAX_DIM * KALMAN_FILTER_MAX_DIM)

class KalmanFilter;

typedef void (*KalmanFilter_User_Function_t)(KalmanFilter *filter);

typedef struct KalmanFilter_Config
{
    uint8_t state_size = 0;      // 状态向量维度
    uint8_t control_size = 0;    // 控制向量维度，无控制量时填 0
    uint8_t measure_size = 0;    // 观测向量维度
} KalmanFilter_Config_S;

typedef struct KalmanFilter_ChiSquare
{
    bool test_flag = false;                         // 当前是否满足静止检测条件
    arm_matrix_instance_f32 chi_square_matrix = {}; // 卡方值矩阵
    float chi_square_data[1] = {0.0f};
    float threshold = 0.0f;
    uint8_t count = 0;
    bool result = false;
} KalmanFilter_ChiSquare_S;

typedef struct KalmanFilter_Matrix
{
    arm_matrix_instance_f32 xhat = {};
    arm_matrix_instance_f32 xhatminus = {};
    arm_matrix_instance_f32 u = {};
    arm_matrix_instance_f32 z = {};
    arm_matrix_instance_f32 b = {};
    arm_matrix_instance_f32 a = {};
    arm_matrix_instance_f32 at = {};
    arm_matrix_instance_f32 h = {};
    arm_matrix_instance_f32 ht = {};
    arm_matrix_instance_f32 p = {};
    arm_matrix_instance_f32 pminus = {};
    arm_matrix_instance_f32 q = {};
    arm_matrix_instance_f32 r = {};
    arm_matrix_instance_f32 k = {};
    arm_matrix_instance_f32 k_denominator = {};
    arm_matrix_instance_f32 cache_matrix[2] = {};
    arm_matrix_instance_f32 cache_vector[2] = {};
} KalmanFilter_Matrix_S;

/**
 * @brief Kalman 矩阵静态数据区
 * @note 最大容量由 KALMAN_FILTER_MAX_* 宏决定，不进行动态内存分配。
 */
typedef struct KalmanFilter_Data
{
    float xhat[KALMAN_FILTER_MAX_STATE_SIZE] = {};
    float xhatminus[KALMAN_FILTER_MAX_STATE_SIZE] = {};
    float u[KALMAN_FILTER_MAX_CONTROL_SIZE] = {};
    float z[KALMAN_FILTER_MAX_MEASURE_SIZE] = {};
    float b[KALMAN_FILTER_MAX_STATE_SIZE * KALMAN_FILTER_MAX_CONTROL_SIZE] = {};
    float a[KALMAN_FILTER_MAX_STATE_SIZE * KALMAN_FILTER_MAX_STATE_SIZE] = {};
    float at[KALMAN_FILTER_MAX_STATE_SIZE * KALMAN_FILTER_MAX_STATE_SIZE] = {};
    float h[KALMAN_FILTER_MAX_MEASURE_SIZE * KALMAN_FILTER_MAX_STATE_SIZE] = {};
    float ht[KALMAN_FILTER_MAX_STATE_SIZE * KALMAN_FILTER_MAX_MEASURE_SIZE] = {};
    float p[KALMAN_FILTER_MAX_STATE_SIZE * KALMAN_FILTER_MAX_STATE_SIZE] = {};
    float pminus[KALMAN_FILTER_MAX_STATE_SIZE * KALMAN_FILTER_MAX_STATE_SIZE] = {};
    float q[KALMAN_FILTER_MAX_STATE_SIZE * KALMAN_FILTER_MAX_STATE_SIZE] = {};
    float r[KALMAN_FILTER_MAX_MEASURE_SIZE * KALMAN_FILTER_MAX_MEASURE_SIZE] = {};
    float k[KALMAN_FILTER_MAX_STATE_SIZE * KALMAN_FILTER_MAX_MEASURE_SIZE] = {};
    float k_denominator[KALMAN_FILTER_MAX_MEASURE_SIZE * KALMAN_FILTER_MAX_MEASURE_SIZE] = {};
    float cache_matrix[2][KALMAN_FILTER_MAX_SQUARE] = {};
    float cache_vector[2][KALMAN_FILTER_MAX_DIM] = {};
} KalmanFilter_Data_S;

/**
 * @brief 通用静态 Kalman 滤波器
 * @note 矩阵和数据区保持公开，便于 EKF 通过用户函数替换部分标准步骤。
 */
class KalmanFilter
{
public:
    bool init(KalmanFilter_Config_S config);
    bool update();
    bool predict();

    bool is_ready() const;
    arm_status get_status() const;
    const float *get_output() const;

    uint8_t state_size = 0;
    uint8_t control_size = 0;
    uint8_t measure_size = 0;
    float dt = 0.0f;

    float measured_vector[KALMAN_FILTER_MAX_MEASURE_SIZE] = {};
    float control_vector[KALMAN_FILTER_MAX_CONTROL_SIZE] = {};
    float output[KALMAN_FILTER_MAX_STATE_SIZE] = {};

    KalmanFilter_ChiSquare_S chi_square_test = {};
    KalmanFilter_Matrix_S mat = {};
    KalmanFilter_Data_S data = {};
    arm_status status = ARM_MATH_ARGUMENT_ERROR;

    KalmanFilter_User_Function_t user_function[7] = {};
    bool skip_step[5] = {};

private:
    bool initialized_ = false;
    float last_xhat_[KALMAN_FILTER_MAX_STATE_SIZE] = {};
    float last_p_[KALMAN_FILTER_MAX_STATE_SIZE * KALMAN_FILTER_MAX_STATE_SIZE] = {};

    void backup_state();
    void rollback_state();
    void commit_output();
    bool set_status(arm_status new_status);
    void run_user_function(uint8_t index);

    void measurement_update();
    void xhatminus_update();
    void pminus_update();
    void k_update();
    void xhat_update();
    void p_update();
};

#endif /* __KALMAN_FILTER_H__ */
