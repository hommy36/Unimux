#ifndef __QUATERNION_MATH_H__
#define __QUATERNION_MATH_H__

#ifndef QUATERNION_MATH_USE_CMSIS_DSP
#define QUATERNION_MATH_USE_CMSIS_DSP 0
#endif

struct Quaternion_F32
{
    float w;
    float x;
    float y;
    float z;
};

struct EulerZYX_F32
{
    float yaw_rad;
    float pitch_rad;
    float roll_rad;
};

namespace QuaternionMath
{
/** @brief 查询当前编译是否启用 CMSIS-DSP 数学后端 */
bool using_cmsis_dsp();

// ====================== 构造与基本运算 ======================
Quaternion_F32 identity();
bool is_finite(const Quaternion_F32 &quaternion);

/** @brief 计算两个四元数的四维点积，任一输入无效时返回 0 */
float dot(const Quaternion_F32 &lhs, const Quaternion_F32 &rhs);
/** @brief 计算欧几里得模长并写入 result，失败时写 0 */
bool norm(const Quaternion_F32 &quaternion, float &result);
/** @brief 原地归一化，输入无效或模长接近零时写回单位四元数并返回 false */
bool normalize(Quaternion_F32 &quaternion);
/** @brief 计算共轭 `[w, -x, -y, -z]`，输入无效时返回单位四元数 */
Quaternion_F32 conjugate(const Quaternion_F32 &quaternion);
/** @brief 计算乘法逆（不要求输入已归一化），失败时 result 写入单位四元数 */
bool inverse(const Quaternion_F32 &quaternion, Quaternion_F32 &result);
/** @brief 计算 Hamilton 乘积 `lhs * rhs`，任一输入无效时返回单位四元数 */
Quaternion_F32 multiply(const Quaternion_F32 &lhs, const Quaternion_F32 &rhs);

// ==================== 轴角与指数对数映射 ====================
/** @brief 由右手系轴角构造单位四元数，axis 内部归一化，angle_rad 单位 rad */
bool from_axis_angle(const float axis[3], float angle_rad, Quaternion_F32 &result);
/** @brief 四元数转最短路径轴角，axis 为单位转轴，angle_rad 单位 rad，范围 [0, pi] */
bool to_axis_angle(const Quaternion_F32 &quaternion, float axis[3], float &angle_rad);

/** @brief 指数映射，旋转向量（方向为转轴、模长为转角 rad）转单位四元数 */
bool exp_map(const float rotation_vector[3], Quaternion_F32 &result);
/** @brief 对数映射，四元数转旋转向量，方向为转轴、模长为转角 rad，范围 [0, pi] */
bool log_map(const Quaternion_F32 &quaternion, float rotation_vector[3]);

// =================== 欧拉角互转与重力对准 ===================
/** @brief 由 ZYX 欧拉角（偏航、俯仰、横滚，单位 rad）构造单位四元数，对应 Rz * Ry * Rx */
bool from_euler_zyx(const EulerZYX_F32 &euler, Quaternion_F32 &result);
/** @brief 四元数转 ZYX 欧拉角，三个角单位 rad；俯仰接近正负 pi/2 时存在万向节锁 */
bool to_euler_zyx(const Quaternion_F32 &quaternion, EulerZYX_F32 &result);

// 由机体系测得的重力方向初始化 q_nb；偏航角由调用者指定。
bool from_gravity_body(const float gravity_body[3],
                       float yaw_rad, Quaternion_F32 &result);

// ==================== 旋转矩阵与向量旋转 ====================
/** @brief 由行优先 3x3 主动旋转矩阵构造单位四元数，要求矩阵正交且行列式为 +1 */
bool from_rotation_matrix(const float rotation_matrix[9], Quaternion_F32 &result);
/** @brief 四元数转行优先 3x3 主动旋转矩阵，失败时写入单位矩阵 */
bool to_rotation_matrix(const Quaternion_F32 &quaternion, float rotation_matrix[9]);

/** @brief 用四元数主动旋转向量 output = q * input * conjugate(q)，input 与 output 可重叠 */
bool rotate_vector(const Quaternion_F32 &quaternion,
                   const float input[3], float output[3]);
/** @brief 用四元数的逆旋转向量，等价于共轭四元数做主动旋转，input 与 output 可重叠 */
bool inverse_rotate_vector(const Quaternion_F32 &quaternion,
                           const float input[3], float output[3]);

// ======================== 角速度积分 ========================
/** @brief 按机体系角速度（rad/s）与积分周期 dt_s（s）右乘推进姿态 q = q * Exp(omega * dt) */
bool integrate_body_rate(Quaternion_F32 &quaternion,
                         const float angular_rate_rads[3], float dt_s);
/** @brief 按导航系角速度（rad/s）与积分周期 dt_s（s）左乘推进姿态 q = Exp(omega * dt) * q */
bool integrate_world_rate(Quaternion_F32 &quaternion,
                          const float angular_rate_rads[3], float dt_s);

// ====================== 插值与姿态夹角 ======================
/** @brief 最短路径归一化线性插值，ratio 范围 [0, 1] */
bool nlerp(const Quaternion_F32 &start, const Quaternion_F32 &end,
           float ratio, Quaternion_F32 &result);
/** @brief 最短路径球面线性插值，ratio 范围 [0, 1]，夹角很小时退化为 nlerp */
bool slerp(const Quaternion_F32 &start, const Quaternion_F32 &end,
           float ratio, Quaternion_F32 &result);
/** @brief 计算两个姿态间的最小旋转夹角，输出 angle_rad 单位 rad，范围 [0, pi] */
bool angular_distance(const Quaternion_F32 &lhs, const Quaternion_F32 &rhs,
                      float &angle_rad);

// ================= 反对称矩阵与 SO(3) 雅可比 =================
/** @brief 生成三维向量的反对称矩阵 [v]x，使 [v]x * u = v x u，行优先 9 个 float */
bool skew_matrix(const float vector[3], float matrix[9]);
/** @brief 计算 SO(3) 右雅可比矩阵，rotation_vector 单位 rad，输出行优先 3x3 */
bool so3_right_jacobian(const float rotation_vector[3], float matrix[9]);
/** @brief 计算 SO(3) 左雅可比矩阵，rotation_vector 单位 rad，输出行优先 3x3 */
bool so3_left_jacobian(const float rotation_vector[3], float matrix[9]);
/** @brief 计算 SO(3) 右雅可比的解析逆，输入无效或位于奇异点时失败 */
bool so3_right_jacobian_inverse(const float rotation_vector[3], float matrix[9]);
/** @brief 计算 SO(3) 左雅可比的解析逆，输入无效或位于奇异点时失败 */
bool so3_left_jacobian_inverse(const float rotation_vector[3], float matrix[9]);
}

#endif /* __QUATERNION_MATH_H__ */
