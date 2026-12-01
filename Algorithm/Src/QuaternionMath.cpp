#include "QuaternionMath.h"

/**
 * @file QuaternionMath.cpp
 * @brief 单精度四元数与 SO(3) 数学运算实现。
 * @details 根据 QUATERNION_MATH_USE_CMSIS_DSP 选择 CMSIS-DSP 或纯 C++ 数学后端。
 */

#include <cmath>
#include <cstddef>
#include <type_traits>

#if QUATERNION_MATH_USE_CMSIS_DSP
#include "arm_math.h"
#endif

static_assert(std::is_standard_layout<Quaternion_F32>::value,
              "Quaternion_F32 must use standard layout");
static_assert(sizeof(Quaternion_F32) == sizeof(float) * 4U,
              "Quaternion_F32 must contain exactly four contiguous floats");
static_assert(offsetof(Quaternion_F32, x) == sizeof(float) &&
              offsetof(Quaternion_F32, y) == sizeof(float) * 2U &&
              offsetof(Quaternion_F32, z) == sizeof(float) * 3U,
              "Quaternion_F32 member layout must be [w, x, y, z]");

namespace
{
constexpr float PI_F = 3.14159265358979323846f;
constexpr float NORM_SQUARE_EPSILON = 1.0e-12f;
constexpr float SMALL_ANGLE_SQUARE = 1.0e-8f;
constexpr float SLERP_LINEAR_THRESHOLD = 0.9995f;

/**
 * @brief 检查单精度数是否为有限值。
 * @param[in] value 待检查数值。
 * @return true 数值有效，false 数值为 NaN 或无穷值。
 */
bool finite_scalar(float value)
{
    return std::isfinite(value);
}

/**
 * @brief 检查三维向量指针和全部分量是否有效。
 * @param[in] vector 长度为 3 的输入向量。
 * @return true 指针非空且全部分量有限，false 输入无效。
 */
bool finite_vector3(const float vector[3])
{
    return vector != nullptr &&
           finite_scalar(vector[0]) &&
           finite_scalar(vector[1]) &&
           finite_scalar(vector[2]);
}

/**
 * @brief 检查 3x3 矩阵指针和全部元素是否有效。
 * @param[in] matrix 行优先连续 9 个 float。
 * @return true 指针非空且全部元素有限，false 输入无效。
 */
bool finite_matrix3(const float matrix[9])
{
    if (matrix == nullptr)
        return false;

    for (unsigned int i = 0U; i < 9U; i++)
    {
        if (!finite_scalar(matrix[i]))
            return false;
    }
    return true;
}

/**
 * @brief 将数值限制在指定闭区间内。
 * @param[in] value 输入数值。
 * @param[in] min_value 下限。
 * @param[in] max_value 上限。
 * @return 限幅后的数值。
 */
float clamp(float value, float min_value, float max_value)
{
    if (value < min_value)
        return min_value;
    if (value > max_value)
        return max_value;
    return value;
}

/**
 * @brief 使用当前数学后端计算单精度向量点积。
 * @param[in] lhs 左侧向量。
 * @param[in] rhs 右侧向量。
 * @param[in] length 两个向量的元素数量。
 * @return 向量点积。
 */
float backend_dot(const float *lhs, const float *rhs, unsigned int length)
{
#if QUATERNION_MATH_USE_CMSIS_DSP
    float result = 0.0f;
    arm_dot_prod_f32(lhs, rhs, length, &result);
    return result;
#else
    float result = 0.0f;
    for (unsigned int i = 0U; i < length; i++)
        result += lhs[i] * rhs[i];
    return result;
#endif
}

/**
 * @brief 使用当前数学后端计算非负数平方根。
 * @param[in] value 输入数值，必须大于或等于 0。
 * @param[out] result 平方根；失败时写入 0。
 * @return true 计算成功，false 输入或结果无效。
 */
bool backend_sqrt(float value, float &result)
{
    result = 0.0f;
    if (!finite_scalar(value) || value < 0.0f)
        return false;

#if QUATERNION_MATH_USE_CMSIS_DSP
    return arm_sqrt_f32(value, &result) == ARM_MATH_SUCCESS &&
           finite_scalar(result);
#else
    result = std::sqrt(value);
    return finite_scalar(result);
#endif
}

/**
 * @brief 使用当前数学后端计算正弦值。
 * @param[in] angle 输入角度，单位 rad。
 * @return 输入角度的正弦值。
 */
float backend_sin(float angle)
{
#if QUATERNION_MATH_USE_CMSIS_DSP
    return arm_sin_f32(angle);
#else
    return std::sin(angle);
#endif
}

/**
 * @brief 使用当前数学后端计算余弦值。
 * @param[in] angle 输入角度，单位 rad。
 * @return 输入角度的余弦值。
 */
float backend_cos(float angle)
{
#if QUATERNION_MATH_USE_CMSIS_DSP
    return arm_cos_f32(angle);
#else
    return std::cos(angle);
#endif
}

/**
 * @brief 将三维向量清零。
 * @param[out] vector 长度为 3 的输出向量；允许传入空指针。
 */
void set_zero_vector(float vector[3])
{
    if (vector != nullptr)
    {
        vector[0] = 0.0f;
        vector[1] = 0.0f;
        vector[2] = 0.0f;
    }
}

/**
 * @brief 将 3x3 矩阵设置为单位矩阵。
 * @param[out] matrix 行优先连续 9 个 float；允许传入空指针。
 */
void set_identity_matrix(float matrix[9])
{
    if (matrix == nullptr)
        return;

    matrix[0] = 1.0f;
    matrix[1] = 0.0f;
    matrix[2] = 0.0f;
    matrix[3] = 0.0f;
    matrix[4] = 1.0f;
    matrix[5] = 0.0f;
    matrix[6] = 0.0f;
    matrix[7] = 0.0f;
    matrix[8] = 1.0f;
}

/**
 * @brief 原地取四元数的相反数，不改变其表示的空间姿态。
 * @param[in,out] quaternion 待取反四元数。
 */
void negate_quaternion(Quaternion_F32 &quaternion)
{
    quaternion.w = -quaternion.w;
    quaternion.x = -quaternion.x;
    quaternion.y = -quaternion.y;
    quaternion.z = -quaternion.z;
}

/**
 * @brief 计算 3x3 方阵与自身的乘积。
 * @param[in] matrix 行优先输入矩阵。
 * @param[out] result 行优先输出矩阵，不得与 matrix 使用同一存储区。
 */
void matrix3_square(const float matrix[9], float result[9])
{
    for (unsigned int row = 0U; row < 3U; row++)
    {
        for (unsigned int column = 0U; column < 3U; column++)
        {
            result[row * 3U + column] =
                matrix[row * 3U] * matrix[column] +
                matrix[row * 3U + 1U] * matrix[3U + column] +
                matrix[row * 3U + 2U] * matrix[6U + column];
        }
    }
}

/**
 * @brief 统一计算 SO(3) 左右雅可比或其解析逆。
 * @param[in] rotation_vector 长度为 3 的旋转向量，单位 rad。
 * @param[out] matrix 行优先连续 9 个 float；失败时保持单位矩阵。
 * @param[in] left true 计算左雅可比，false 计算右雅可比。
 * @param[in] inverse true 计算雅可比逆，false 计算雅可比本体。
 * @return true 计算成功，false 输入无效或位于解析逆的奇异点。
 */
bool jacobian(const float rotation_vector[3], float matrix[9],
              bool left, bool inverse)
{
    set_identity_matrix(matrix);
    if (!finite_vector3(rotation_vector) || matrix == nullptr)
        return false;

    const float theta_square = backend_dot(rotation_vector, rotation_vector, 3U);
    if (!finite_scalar(theta_square) || theta_square < 0.0f)
        return false;

    float skew[9];
    float skew_square[9];
    if (!QuaternionMath::skew_matrix(rotation_vector, skew))
        return false;
    matrix3_square(skew, skew_square);

    float skew_coefficient = 0.0f;
    float square_coefficient = 0.0f;

    if (inverse)
    {
        skew_coefficient = left ? -0.5f : 0.5f;
        if (theta_square < SMALL_ANGLE_SQUARE)
        {
            const float theta_fourth = theta_square * theta_square;
            square_coefficient = 1.0f / 12.0f +
                                 theta_square / 720.0f +
                                 theta_fourth / 30240.0f;
        }
        else
        {
            float theta = 0.0f;
            if (!backend_sqrt(theta_square, theta) || theta <= 0.0f)
                return false;

            const float half_theta = 0.5f * theta;
            const float sin_half = backend_sin(half_theta);
            if (!finite_scalar(sin_half) || std::fabs(sin_half) <= NORM_SQUARE_EPSILON)
                return false;

            const float cot_half = backend_cos(half_theta) / sin_half;
            square_coefficient = 1.0f / theta_square - cot_half / (2.0f * theta);
        }
    }
    else if (theta_square < SMALL_ANGLE_SQUARE)
    {
        const float theta_fourth = theta_square * theta_square;
        const float first = 0.5f - theta_square / 24.0f + theta_fourth / 720.0f;
        const float second = 1.0f / 6.0f - theta_square / 120.0f +
                             theta_fourth / 5040.0f;
        skew_coefficient = left ? first : -first;
        square_coefficient = second;
    }
    else
    {
        float theta = 0.0f;
        if (!backend_sqrt(theta_square, theta) || theta <= 0.0f)
            return false;

        const float sine = backend_sin(theta);
        const float cosine = backend_cos(theta);
        const float first = (1.0f - cosine) / theta_square;
        const float second = (theta - sine) / (theta_square * theta);
        skew_coefficient = left ? first : -first;
        square_coefficient = second;
    }

    if (!finite_scalar(skew_coefficient) || !finite_scalar(square_coefficient))
        return false;

    set_identity_matrix(matrix);
    for (unsigned int i = 0U; i < 9U; i++)
        matrix[i] += skew_coefficient * skew[i] + square_coefficient * skew_square[i];
    return finite_matrix3(matrix);
}
}

namespace QuaternionMath
{
/**
 * @brief 查询当前编译是否启用了 CMSIS-DSP 数学后端。
 * @return true 使用 CMSIS-DSP，false 使用纯 C++ 后端。
 */
bool using_cmsis_dsp()
{
    return QUATERNION_MATH_USE_CMSIS_DSP != 0;
}

/**
 * @brief 生成单位四元数。
 * @return 单位四元数 `[1, 0, 0, 0]`。
 */
Quaternion_F32 identity()
{
    return {1.0f, 0.0f, 0.0f, 0.0f};
}

/**
 * @brief 检查四元数的四个分量是否均为有限数。
 * @param[in] quaternion 待检查四元数。
 * @return true 所有分量有效，false 存在 NaN 或无穷值。
 */
bool is_finite(const Quaternion_F32 &quaternion)
{
    return finite_scalar(quaternion.w) &&
           finite_scalar(quaternion.x) &&
           finite_scalar(quaternion.y) &&
           finite_scalar(quaternion.z);
}

/**
 * @brief 计算两个四元数的四维点积。
 * @param[in] lhs 左侧四元数。
 * @param[in] rhs 右侧四元数。
 * @return 点积；任一输入无效时返回 0。
 */
float dot(const Quaternion_F32 &lhs, const Quaternion_F32 &rhs)
{
    if (!is_finite(lhs) || !is_finite(rhs))
        return 0.0f;
    return backend_dot(&lhs.w, &rhs.w, 4U);
}

/**
 * @brief 计算四元数的欧几里得模长。
 * @param[in] quaternion 输入四元数。
 * @param[out] result 模长；失败时写入 0。
 * @return true 计算成功，false 输入或计算结果无效。
 */
bool norm(const Quaternion_F32 &quaternion, float &result)
{
    result = 0.0f;
    if (!is_finite(quaternion))
        return false;

    const float norm_square = backend_dot(&quaternion.w, &quaternion.w, 4U);
    return backend_sqrt(norm_square, result);
}

/**
 * @brief 原地归一化四元数。
 * @param[in,out] quaternion 输入四元数，成功时写回单位四元数。
 * @return true 归一化成功；false 表示输入无效或模长接近零，此时写回单位四元数。
 */
bool normalize(Quaternion_F32 &quaternion)
{
    if (!is_finite(quaternion))
    {
        quaternion = identity();
        return false;
    }

    const float norm_square = backend_dot(&quaternion.w, &quaternion.w, 4U);
    float quaternion_norm = 0.0f;
    if (norm_square <= NORM_SQUARE_EPSILON ||
        !backend_sqrt(norm_square, quaternion_norm) || quaternion_norm <= 0.0f)
    {
        quaternion = identity();
        return false;
    }

    const float inverse_norm = 1.0f / quaternion_norm;
    quaternion.w *= inverse_norm;
    quaternion.x *= inverse_norm;
    quaternion.y *= inverse_norm;
    quaternion.z *= inverse_norm;
    return is_finite(quaternion);
}

/**
 * @brief 计算四元数共轭 `[w, -x, -y, -z]`。
 * @param[in] quaternion 输入四元数。
 * @return 共轭四元数；输入无效时返回单位四元数。
 */
Quaternion_F32 conjugate(const Quaternion_F32 &quaternion)
{
    if (!is_finite(quaternion))
        return identity();
    return {quaternion.w, -quaternion.x, -quaternion.y, -quaternion.z};
}

/**
 * @brief 计算一般四元数的乘法逆。
 * @param[in] quaternion 输入四元数，不要求已经归一化。
 * @param[out] result 逆四元数；失败时写入单位四元数。
 * @return true 计算成功，false 输入无效或模长接近零。
 */
bool inverse(const Quaternion_F32 &quaternion, Quaternion_F32 &result)
{
    result = identity();
    if (!is_finite(quaternion))
        return false;

    const float norm_square = backend_dot(&quaternion.w, &quaternion.w, 4U);
    if (!finite_scalar(norm_square) || norm_square <= NORM_SQUARE_EPSILON)
        return false;

    const float scale = 1.0f / norm_square;
    result.w = quaternion.w * scale;
    result.x = -quaternion.x * scale;
    result.y = -quaternion.y * scale;
    result.z = -quaternion.z * scale;
    return is_finite(result);
}

/**
 * @brief 计算 Hamilton 四元数乘积 `lhs * rhs`。
 * @param[in] lhs 左乘四元数。
 * @param[in] rhs 右乘四元数。
 * @return Hamilton 乘积；任一输入无效时返回单位四元数。
 */
Quaternion_F32 multiply(const Quaternion_F32 &lhs, const Quaternion_F32 &rhs)
{
    if (!is_finite(lhs) || !is_finite(rhs))
        return identity();

    return {
        lhs.w * rhs.w - lhs.x * rhs.x - lhs.y * rhs.y - lhs.z * rhs.z,
        lhs.w * rhs.x + lhs.x * rhs.w + lhs.y * rhs.z - lhs.z * rhs.y,
        lhs.w * rhs.y - lhs.x * rhs.z + lhs.y * rhs.w + lhs.z * rhs.x,
        lhs.w * rhs.z + lhs.x * rhs.y - lhs.y * rhs.x + lhs.z * rhs.w
    };
}

/**
 * @brief 将右手系轴角转换为单位四元数。
 * @param[in] axis 长度为 3 的旋转轴，函数内部会归一化。
 * @param[in] angle_rad 绕旋转轴的角度，单位 rad。
 * @param[out] result 转换后的单位四元数；失败时写入单位四元数。
 * @return true 转换成功，false 输入无效或非零转角对应的旋转轴模长接近零。
 */
bool from_axis_angle(const float axis[3], float angle_rad, Quaternion_F32 &result)
{
    result = identity();
    if (!finite_scalar(angle_rad) || axis == nullptr)
        return false;

    if (std::fabs(angle_rad) <= NORM_SQUARE_EPSILON)
        return true;
    if (!finite_vector3(axis))
        return false;

    float axis_norm = 0.0f;
    const float norm_square = backend_dot(axis, axis, 3U);
    if (norm_square <= NORM_SQUARE_EPSILON ||
        !backend_sqrt(norm_square, axis_norm) || axis_norm <= 0.0f)
        return false;

    const float half_angle = 0.5f * angle_rad;
    const float vector_scale = backend_sin(half_angle) / axis_norm;
    result.w = backend_cos(half_angle);
    result.x = axis[0] * vector_scale;
    result.y = axis[1] * vector_scale;
    result.z = axis[2] * vector_scale;
    return normalize(result);
}

/**
 * @brief 将四元数转换为最短路径轴角表示。
 * @param[in] quaternion 输入四元数，函数内部会归一化并处理 `q/-q` 等价性。
 * @param[out] axis 长度为 3 的单位旋转轴；零转角时输出 `[1,0,0]`。
 * @param[out] angle_rad 转角，单位 rad，范围为 `[0, pi]`；失败时写入 0。
 * @return true 转换成功，false 输入四元数无效或模长接近零。
 */
bool to_axis_angle(const Quaternion_F32 &quaternion, float axis[3], float &angle_rad)
{
    angle_rad = 0.0f;
    if (axis == nullptr)
        return false;
    axis[0] = 1.0f;
    axis[1] = 0.0f;
    axis[2] = 0.0f;

    Quaternion_F32 unit = quaternion;
    if (!normalize(unit))
        return false;
    if (unit.w < 0.0f)
        negate_quaternion(unit);

    const float clamped_w = clamp(unit.w, -1.0f, 1.0f);
    angle_rad = 2.0f * std::acos(clamped_w);
    const float vector_norm_square = unit.x * unit.x + unit.y * unit.y + unit.z * unit.z;
    float vector_norm = 0.0f;
    if (!backend_sqrt(vector_norm_square, vector_norm))
    {
        angle_rad = 0.0f;
        return false;
    }
    if (vector_norm <= NORM_SQUARE_EPSILON)
    {
        angle_rad = 0.0f;
        return true;
    }

    axis[0] = unit.x / vector_norm;
    axis[1] = unit.y / vector_norm;
    axis[2] = unit.z / vector_norm;
    return finite_vector3(axis) && finite_scalar(angle_rad);
}

/**
 * @brief 计算 SO(3) 指数映射，将旋转向量转换为单位四元数。
 * @param[in] rotation_vector 长度为 3 的旋转向量，方向为转轴、模长为转角(rad)。
 * @param[out] result 转换后的单位四元数；失败时写入单位四元数。
 * @return true 转换成功，false 输入包含 NaN 或无穷值。
 */
bool exp_map(const float rotation_vector[3], Quaternion_F32 &result)
{
    result = identity();
    if (!finite_vector3(rotation_vector))
        return false;

    const float theta_square = backend_dot(rotation_vector, rotation_vector, 3U);
    if (!finite_scalar(theta_square) || theta_square < 0.0f)
        return false;

    float scalar = 1.0f;
    float vector_scale = 0.5f;
    if (theta_square < SMALL_ANGLE_SQUARE)
    {
        const float theta_fourth = theta_square * theta_square;
        scalar = 1.0f - theta_square / 8.0f + theta_fourth / 384.0f;
        vector_scale = 0.5f - theta_square / 48.0f + theta_fourth / 3840.0f;
    }
    else
    {
        float theta = 0.0f;
        if (!backend_sqrt(theta_square, theta) || theta <= 0.0f)
            return false;
        const float half_theta = 0.5f * theta;
        scalar = backend_cos(half_theta);
        vector_scale = backend_sin(half_theta) / theta;
    }

    result.w = scalar;
    result.x = rotation_vector[0] * vector_scale;
    result.y = rotation_vector[1] * vector_scale;
    result.z = rotation_vector[2] * vector_scale;
    return normalize(result);
}

/**
 * @brief 计算 SO(3) 对数映射，将四元数转换为最短路径旋转向量。
 * @param[in] quaternion 输入四元数，函数内部会归一化并处理 `q/-q` 等价性。
 * @param[out] rotation_vector 长度为 3 的旋转向量，模长范围为 `[0, pi]`；失败时清零。
 * @return true 转换成功，false 输入四元数无效或模长接近零。
 */
bool log_map(const Quaternion_F32 &quaternion, float rotation_vector[3])
{
    set_zero_vector(rotation_vector);
    if (rotation_vector == nullptr)
        return false;

    Quaternion_F32 unit = quaternion;
    if (!normalize(unit))
        return false;
    if (unit.w < 0.0f)
        negate_quaternion(unit);

    const float vector_norm_square = unit.x * unit.x + unit.y * unit.y + unit.z * unit.z;
    float vector_norm = 0.0f;
    if (!backend_sqrt(vector_norm_square, vector_norm))
        return false;

    float scale = 2.0f;
    if (vector_norm > NORM_SQUARE_EPSILON)
    {
        const float angle = 2.0f * std::atan2(vector_norm, clamp(unit.w, -1.0f, 1.0f));
        scale = angle / vector_norm;
    }

    rotation_vector[0] = unit.x * scale;
    rotation_vector[1] = unit.y * scale;
    rotation_vector[2] = unit.z * scale;
    return finite_vector3(rotation_vector);
}

/**
 * @brief 将右手系 ZYX 欧拉角转换为单位四元数。
 * @param[in] euler 偏航、俯仰、横滚角，单位 rad，对应 `Rz * Ry * Rx`。
 * @param[out] result 转换后的单位四元数；失败时写入单位四元数。
 * @return true 转换成功，false 输入包含 NaN 或无穷值。
 */
bool from_euler_zyx(const EulerZYX_F32 &euler, Quaternion_F32 &result)
{
    result = identity();
    if (!finite_scalar(euler.yaw_rad) ||
        !finite_scalar(euler.pitch_rad) ||
        !finite_scalar(euler.roll_rad))
        return false;

    const float half_yaw = 0.5f * euler.yaw_rad;
    const float half_pitch = 0.5f * euler.pitch_rad;
    const float half_roll = 0.5f * euler.roll_rad;
    const float cy = backend_cos(half_yaw);
    const float sy = backend_sin(half_yaw);
    const float cp = backend_cos(half_pitch);
    const float sp = backend_sin(half_pitch);
    const float cr = backend_cos(half_roll);
    const float sr = backend_sin(half_roll);

    result.w = cr * cp * cy + sr * sp * sy;
    result.x = sr * cp * cy - cr * sp * sy;
    result.y = cr * sp * cy + sr * cp * sy;
    result.z = cr * cp * sy - sr * sp * cy;
    return normalize(result);
}

/**
 * @brief 将四元数转换为右手系 ZYX 欧拉角。
 * @param[in] quaternion 输入四元数，函数内部会归一化。
 * @param[out] result 偏航、俯仰、横滚角，单位 rad；失败时全部清零。
 * @return true 转换成功，false 输入四元数无效或模长接近零。
 * @note 欧拉角在俯仰角接近正负 pi/2 时存在固有万向节锁。
 */
bool to_euler_zyx(const Quaternion_F32 &quaternion, EulerZYX_F32 &result)
{
    result = {0.0f, 0.0f, 0.0f};
    Quaternion_F32 unit = quaternion;
    if (!normalize(unit))
        return false;

    result.yaw_rad = std::atan2(
        2.0f * (unit.w * unit.z + unit.x * unit.y),
        1.0f - 2.0f * (unit.y * unit.y + unit.z * unit.z));
    result.roll_rad = std::atan2(
        2.0f * (unit.w * unit.x + unit.y * unit.z),
        1.0f - 2.0f * (unit.x * unit.x + unit.y * unit.y));
    result.pitch_rad = std::asin(clamp(
        2.0f * (unit.w * unit.y - unit.z * unit.x), -1.0f, 1.0f));
    return finite_scalar(result.yaw_rad) &&
           finite_scalar(result.pitch_rad) &&
           finite_scalar(result.roll_rad);
}

/**
 * @brief 由机体系重力方向构造机体系到导航系姿态 q_nb。
 * @param[in] gravity_body 机体系重力向量，允许使用任意非零模长。
 * @param[in] yaw_rad 初始化偏航角；重力本身不能观测偏航。
 * @param[out] result 构造出的单位四元数；失败时写入单位四元数。
 * @return true 构造成功，false 输入无效或重力向量模长接近零。
 */
bool from_gravity_body(const float gravity_body[3],
                       float yaw_rad, Quaternion_F32 &result)
{
    result = identity();
    if (gravity_body == nullptr || !finite_scalar(yaw_rad) ||
        !finite_vector3(gravity_body))
    {
        return false;
    }

    const float horizontal_norm = std::hypot(gravity_body[1], gravity_body[2]);
    const float gravity_norm = std::hypot(gravity_body[0], horizontal_norm);
    if (!finite_scalar(gravity_norm) ||
        gravity_norm * gravity_norm <= NORM_SQUARE_EPSILON)
        return false;

    // 对 q_nb = Rz(yaw) * Ry(pitch) * Rx(roll)，有
    // R_nb^T * [0,0,1] = [-sin(pitch), sin(roll)cos(pitch),
    //                      cos(roll)cos(pitch)]。
    const EulerZYX_F32 euler = {
        yaw_rad,
        std::atan2(-gravity_body[0], horizontal_norm),
        std::atan2(gravity_body[1], gravity_body[2])
    };
    return from_euler_zyx(euler, result);
}

/**
 * @brief 将 3x3 主动旋转矩阵转换为单位四元数。
 * @param[in] rotation_matrix 行优先连续 9 个 float 的旋转矩阵。
 * @param[out] result 转换后的单位四元数；失败时写入单位四元数。
 * @return true 转换成功，false 矩阵包含无效值或转换发生奇异。
 * @note 调用者应保证输入矩阵正交且行列式为 +1。
 */
bool from_rotation_matrix(const float rotation_matrix[9], Quaternion_F32 &result)
{
    result = identity();
    if (!finite_matrix3(rotation_matrix))
        return false;

    const float trace = rotation_matrix[0] + rotation_matrix[4] + rotation_matrix[8];
    float scale = 0.0f;
    if (trace > 0.0f)
    {
        if (!backend_sqrt(trace + 1.0f, scale) || scale <= NORM_SQUARE_EPSILON)
            return false;
        scale *= 2.0f;
        result.w = 0.25f * scale;
        result.x = (rotation_matrix[7] - rotation_matrix[5]) / scale;
        result.y = (rotation_matrix[2] - rotation_matrix[6]) / scale;
        result.z = (rotation_matrix[3] - rotation_matrix[1]) / scale;
    }
    else if (rotation_matrix[0] > rotation_matrix[4] &&
             rotation_matrix[0] > rotation_matrix[8])
    {
        if (!backend_sqrt(1.0f + rotation_matrix[0] - rotation_matrix[4] - rotation_matrix[8], scale) ||
            scale <= NORM_SQUARE_EPSILON)
            return false;
        scale *= 2.0f;
        result.w = (rotation_matrix[7] - rotation_matrix[5]) / scale;
        result.x = 0.25f * scale;
        result.y = (rotation_matrix[1] + rotation_matrix[3]) / scale;
        result.z = (rotation_matrix[2] + rotation_matrix[6]) / scale;
    }
    else if (rotation_matrix[4] > rotation_matrix[8])
    {
        if (!backend_sqrt(1.0f + rotation_matrix[4] - rotation_matrix[0] - rotation_matrix[8], scale) ||
            scale <= NORM_SQUARE_EPSILON)
            return false;
        scale *= 2.0f;
        result.w = (rotation_matrix[2] - rotation_matrix[6]) / scale;
        result.x = (rotation_matrix[1] + rotation_matrix[3]) / scale;
        result.y = 0.25f * scale;
        result.z = (rotation_matrix[5] + rotation_matrix[7]) / scale;
    }
    else
    {
        if (!backend_sqrt(1.0f + rotation_matrix[8] - rotation_matrix[0] - rotation_matrix[4], scale) ||
            scale <= NORM_SQUARE_EPSILON)
            return false;
        scale *= 2.0f;
        result.w = (rotation_matrix[3] - rotation_matrix[1]) / scale;
        result.x = (rotation_matrix[2] + rotation_matrix[6]) / scale;
        result.y = (rotation_matrix[5] + rotation_matrix[7]) / scale;
        result.z = 0.25f * scale;
    }
    return normalize(result);
}

/**
 * @brief 将四元数转换为 3x3 主动旋转矩阵。
 * @param[in] quaternion 输入四元数，函数内部会归一化。
 * @param[out] rotation_matrix 行优先连续 9 个 float；失败时写入单位矩阵。
 * @return true 转换成功，false 输入四元数无效或模长接近零。
 */
bool to_rotation_matrix(const Quaternion_F32 &quaternion, float rotation_matrix[9])
{
    set_identity_matrix(rotation_matrix);
    if (rotation_matrix == nullptr)
        return false;

    Quaternion_F32 unit = quaternion;
    if (!normalize(unit))
        return false;

    const float xx = unit.x * unit.x;
    const float yy = unit.y * unit.y;
    const float zz = unit.z * unit.z;
    const float xy = unit.x * unit.y;
    const float xz = unit.x * unit.z;
    const float yz = unit.y * unit.z;
    const float wx = unit.w * unit.x;
    const float wy = unit.w * unit.y;
    const float wz = unit.w * unit.z;

    rotation_matrix[0] = 1.0f - 2.0f * (yy + zz);
    rotation_matrix[1] = 2.0f * (xy - wz);
    rotation_matrix[2] = 2.0f * (xz + wy);
    rotation_matrix[3] = 2.0f * (xy + wz);
    rotation_matrix[4] = 1.0f - 2.0f * (xx + zz);
    rotation_matrix[5] = 2.0f * (yz - wx);
    rotation_matrix[6] = 2.0f * (xz - wy);
    rotation_matrix[7] = 2.0f * (yz + wx);
    rotation_matrix[8] = 1.0f - 2.0f * (xx + yy);
    return finite_matrix3(rotation_matrix);
}

/**
 * @brief 使用四元数主动旋转三维向量。
 * @param[in] quaternion 主动旋转四元数，函数内部会归一化。
 * @param[in] input 长度为 3 的输入向量。
 * @param[out] output 长度为 3 的旋转后向量；失败时清零，可与 input 指向同一数组。
 * @return true 旋转成功，false 输入无效或四元数模长接近零。
 * @note 计算关系为 `output = q * input * conjugate(q)`。
 */
bool rotate_vector(const Quaternion_F32 &quaternion,
                   const float input[3], float output[3])
{
    set_zero_vector(output);
    if (!finite_vector3(input) || output == nullptr)
        return false;

    Quaternion_F32 unit = quaternion;
    if (!normalize(unit))
        return false;

    const float vx = input[0];
    const float vy = input[1];
    const float vz = input[2];
    const float tx = 2.0f * (unit.y * vz - unit.z * vy);
    const float ty = 2.0f * (unit.z * vx - unit.x * vz);
    const float tz = 2.0f * (unit.x * vy - unit.y * vx);

    output[0] = vx + unit.w * tx + unit.y * tz - unit.z * ty;
    output[1] = vy + unit.w * ty + unit.z * tx - unit.x * tz;
    output[2] = vz + unit.w * tz + unit.x * ty - unit.y * tx;
    return finite_vector3(output);
}

/**
 * @brief 使用四元数的逆旋转三维向量。
 * @param[in] quaternion 正向主动旋转四元数，函数内部会归一化。
 * @param[in] input 长度为 3 的输入向量。
 * @param[out] output 长度为 3 的逆旋转后向量；失败时清零，可与 input 指向同一数组。
 * @return true 旋转成功，false 输入无效或四元数模长接近零。
 */
bool inverse_rotate_vector(const Quaternion_F32 &quaternion,
                           const float input[3], float output[3])
{
    Quaternion_F32 unit = quaternion;
    if (!normalize(unit))
    {
        set_zero_vector(output);
        return false;
    }
    return rotate_vector(conjugate(unit), input, output);
}

/**
 * @brief 使用机体系角速度推进姿态四元数。
 * @param[in,out] quaternion 当前姿态，按 `q = q * Exp(omega*dt)` 右乘更新并归一化。
 * @param[in] angular_rate_rads 长度为 3 的机体系角速度，单位 rad/s。
 * @param[in] dt_s 积分周期，单位 s，必须大于或等于 0。
 * @return true 更新成功，false 输入无效或四元数模长接近零。
 */
bool integrate_body_rate(Quaternion_F32 &quaternion,
                         const float angular_rate_rads[3], float dt_s)
{
    if (!finite_vector3(angular_rate_rads) ||
        !finite_scalar(dt_s) || dt_s < 0.0f || !normalize(quaternion))
        return false;

    const float rotation_vector[3] = {
        angular_rate_rads[0] * dt_s,
        angular_rate_rads[1] * dt_s,
        angular_rate_rads[2] * dt_s
    };
    Quaternion_F32 increment = identity();
    if (!exp_map(rotation_vector, increment))
        return false;

    quaternion = multiply(quaternion, increment);
    return normalize(quaternion);
}

/**
 * @brief 使用导航系角速度推进姿态四元数。
 * @param[in,out] quaternion 当前姿态，按 `q = Exp(omega*dt) * q` 左乘更新并归一化。
 * @param[in] angular_rate_rads 长度为 3 的导航系角速度，单位 rad/s。
 * @param[in] dt_s 积分周期，单位 s，必须大于或等于 0。
 * @return true 更新成功，false 输入无效或四元数模长接近零。
 */
bool integrate_world_rate(Quaternion_F32 &quaternion,
                          const float angular_rate_rads[3], float dt_s)
{
    if (!finite_vector3(angular_rate_rads) ||
        !finite_scalar(dt_s) || dt_s < 0.0f || !normalize(quaternion))
        return false;

    const float rotation_vector[3] = {
        angular_rate_rads[0] * dt_s,
        angular_rate_rads[1] * dt_s,
        angular_rate_rads[2] * dt_s
    };
    Quaternion_F32 increment = identity();
    if (!exp_map(rotation_vector, increment))
        return false;

    quaternion = multiply(increment, quaternion);
    return normalize(quaternion);
}

/**
 * @brief 对两个姿态进行最短路径归一化线性插值。
 * @param[in] start 起始姿态四元数。
 * @param[in] end 结束姿态四元数。
 * @param[in] ratio 插值比例，范围为 `[0,1]`。
 * @param[out] result 插值后的单位四元数；失败时写入单位四元数。
 * @return true 插值成功，false 输入无效、四元数模长接近零或比例越界。
 */
bool nlerp(const Quaternion_F32 &start, const Quaternion_F32 &end,
           float ratio, Quaternion_F32 &result)
{
    result = identity();
    if (!finite_scalar(ratio) || ratio < 0.0f || ratio > 1.0f)
        return false;

    Quaternion_F32 first = start;
    Quaternion_F32 second = end;
    if (!normalize(first) || !normalize(second))
        return false;
    if (dot(first, second) < 0.0f)
        negate_quaternion(second);

    const float first_scale = 1.0f - ratio;
    result.w = first_scale * first.w + ratio * second.w;
    result.x = first_scale * first.x + ratio * second.x;
    result.y = first_scale * first.y + ratio * second.y;
    result.z = first_scale * first.z + ratio * second.z;
    return normalize(result);
}

/**
 * @brief 对两个姿态进行最短路径球面线性插值。
 * @param[in] start 起始姿态四元数。
 * @param[in] end 结束姿态四元数。
 * @param[in] ratio 插值比例，范围为 `[0,1]`。
 * @param[out] result 插值后的单位四元数；失败时写入单位四元数。
 * @return true 插值成功，false 输入无效、四元数模长接近零或比例越界。
 */
bool slerp(const Quaternion_F32 &start, const Quaternion_F32 &end,
           float ratio, Quaternion_F32 &result)
{
    result = identity();
    if (!finite_scalar(ratio) || ratio < 0.0f || ratio > 1.0f)
        return false;

    Quaternion_F32 first = start;
    Quaternion_F32 second = end;
    if (!normalize(first) || !normalize(second))
        return false;

    float cosine = dot(first, second);
    if (cosine < 0.0f)
    {
        negate_quaternion(second);
        cosine = -cosine;
    }
    cosine = clamp(cosine, -1.0f, 1.0f);
    if (cosine > SLERP_LINEAR_THRESHOLD)
        return nlerp(first, second, ratio, result);

    const float angle = std::acos(cosine);
    const float sine = backend_sin(angle);
    if (!finite_scalar(sine) || std::fabs(sine) <= NORM_SQUARE_EPSILON)
        return nlerp(first, second, ratio, result);

    const float first_scale = backend_sin((1.0f - ratio) * angle) / sine;
    const float second_scale = backend_sin(ratio * angle) / sine;
    result.w = first_scale * first.w + second_scale * second.w;
    result.x = first_scale * first.x + second_scale * second.x;
    result.y = first_scale * first.y + second_scale * second.y;
    result.z = first_scale * first.z + second_scale * second.z;
    return normalize(result);
}

/**
 * @brief 计算两个姿态之间的最小旋转夹角。
 * @param[in] lhs 第一个姿态四元数。
 * @param[in] rhs 第二个姿态四元数。
 * @param[out] angle_rad 最小夹角，单位 rad，范围为 `[0,pi]`；失败时写入 0。
 * @return true 计算成功，false 任一四元数无效或模长接近零。
 */
bool angular_distance(const Quaternion_F32 &lhs, const Quaternion_F32 &rhs,
                      float &angle_rad)
{
    angle_rad = 0.0f;
    Quaternion_F32 first = lhs;
    Quaternion_F32 second = rhs;
    if (!normalize(first) || !normalize(second))
        return false;

    const float cosine = clamp(std::fabs(dot(first, second)), 0.0f, 1.0f);
    angle_rad = 2.0f * std::acos(cosine);
    return finite_scalar(angle_rad);
}

/**
 * @brief 生成三维向量的叉乘反对称矩阵 `[v]x`。
 * @param[in] vector 长度为 3 的输入向量。
 * @param[out] matrix 行优先连续 9 个 float，使 `[v]x * u = v x u`；失败时写入单位矩阵。
 * @return true 生成成功，false 指针为空或输入包含无效值。
 */
bool skew_matrix(const float vector[3], float matrix[9])
{
    set_identity_matrix(matrix);
    if (!finite_vector3(vector) || matrix == nullptr)
        return false;

    matrix[0] = 0.0f;
    matrix[1] = -vector[2];
    matrix[2] = vector[1];
    matrix[3] = vector[2];
    matrix[4] = 0.0f;
    matrix[5] = -vector[0];
    matrix[6] = -vector[1];
    matrix[7] = vector[0];
    matrix[8] = 0.0f;
    return true;
}

/**
 * @brief 计算 SO(3) 右雅可比矩阵。
 * @param[in] rotation_vector 长度为 3 的旋转向量，单位 rad。
 * @param[out] matrix 行优先连续 9 个 float；失败时写入单位矩阵。
 * @return true 计算成功，false 输入或中间计算无效。
 */
bool so3_right_jacobian(const float rotation_vector[3], float matrix[9])
{
    return jacobian(rotation_vector, matrix, false, false);
}

/**
 * @brief 计算 SO(3) 左雅可比矩阵。
 * @param[in] rotation_vector 长度为 3 的旋转向量，单位 rad。
 * @param[out] matrix 行优先连续 9 个 float；失败时写入单位矩阵。
 * @return true 计算成功，false 输入或中间计算无效。
 */
bool so3_left_jacobian(const float rotation_vector[3], float matrix[9])
{
    return jacobian(rotation_vector, matrix, true, false);
}

/**
 * @brief 计算 SO(3) 右雅可比的解析逆矩阵。
 * @param[in] rotation_vector 长度为 3 的旋转向量，单位 rad。
 * @param[out] matrix 行优先连续 9 个 float；失败时写入单位矩阵。
 * @return true 计算成功，false 输入无效或旋转向量位于解析逆的奇异点。
 */
bool so3_right_jacobian_inverse(const float rotation_vector[3], float matrix[9])
{
    return jacobian(rotation_vector, matrix, false, true);
}

/**
 * @brief 计算 SO(3) 左雅可比的解析逆矩阵。
 * @param[in] rotation_vector 长度为 3 的旋转向量，单位 rad。
 * @param[out] matrix 行优先连续 9 个 float；失败时写入单位矩阵。
 * @return true 计算成功，false 输入无效或旋转向量位于解析逆的奇异点。
 */
bool so3_left_jacobian_inverse(const float rotation_vector[3], float matrix[9])
{
    return jacobian(rotation_vector, matrix, true, true);
}
}
