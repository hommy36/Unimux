// Math 层验证:通用函数、向量、四元数与现有 ZYX 约定对照。
#include "unimux/algorithm/checksum/checksum.hpp"
#include "unimux/algorithm/controller/pid.hpp"
#include "unimux/algorithm/estimation/filter/attitude_eskf.hpp"
#include "unimux/algorithm/estimation/filter/kalman.hpp"
#include "unimux/algorithm/estimation/filter/vqf.hpp"
#include "unimux/algorithm/estimation/observer/mahony.hpp"
#include "unimux/algorithm/signal/accel_gate.hpp"
#include "unimux/algorithm/signal/filter/band_pass.hpp"
#include "unimux/algorithm/signal/filter/high_pass.hpp"
#include "unimux/algorithm/signal/filter/low_pass.hpp"
#include "unimux/algorithm/signal/filter/notch.hpp"
#include "unimux/algorithm/math/math.hpp"
#include "unimux/algorithm/math/matrix.hpp"
#include "unimux/algorithm/math/quaternion.hpp"
#include "unimux/algorithm/math/matrix.hpp"
#include "unimux/algorithm/math/vec3.hpp"
#include "unimux/algorithm/planner/motion.hpp"
#include "unimux/algorithm/planner/online.hpp"
#include "unimux/algorithm/planner/s_curve.hpp"
#include "unimux/algorithm/planner/quintic.hpp"
#include "unimux/algorithm/planner/trapezoidal.hpp"
#include "unimux/algorithm/statistics/fade.hpp"
#include "unimux/algorithm/statistics/full.hpp"
#include "unimux/algorithm/statistics/window.hpp"
#include "test_check.hpp"

#include <cmath>
#include <limits>

using namespace unimux::algorithm;
using unimux::core::ByteView;

namespace
{
bool near(float a, float b, float tolerance = 1e-5f)
{
    return std::fabs(a - b) < tolerance;
}

bool near_vec(Vec3 a, Vec3 b, float tolerance = 1e-5f)
{
    return near(a.x, b.x, tolerance) && near(a.y, b.y, tolerance) &&
           near(a.z, b.z, tolerance);
}
}    // namespace

// ---------- 编译期 ----------

static_assert(clamp(5.0f, 0.0f, 3.0f) == 3.0f);
static_assert(is_near_zero(0.0f));

// ---------- 标量函数 ----------

void test_scalar()
{
    CHECK(near(wrap_pi(3.0f * PI), PI, 1e-4f));
    CHECK(near(wrap_pi(-3.0f * PI), PI, 1e-4f));
    CHECK(near(wrap_pi(0.5f), 0.5f));
    CHECK(near(wrap_pi(2.0f * PI + 0.3f), 0.3f));

    // 大角度必须能立即返回:1e10f 的 ULP 是 1024,反复减 2*pi 不会改变数值
    CHECK(near(wrap_pi(1e10f), wrap_pi(1e10f)));
    CHECK(std::fabs(wrap_pi(1e10f)) <= PI);
    CHECK(near(wrap_pi(1000.0f * 2.0f * PI + 0.5f), 0.5f, 1e-2f));

    // 非有限输入返回 NaN,不进入循环
    CHECK(std::isnan(wrap_pi(std::numeric_limits<float>::quiet_NaN())));
    CHECK(std::isnan(wrap_pi(std::numeric_limits<float>::infinity())));

    CHECK(near(angle_diff(0.1f, -0.1f), -0.2f));
    CHECK(near(angle_diff(3.1f, -3.1f), wrap_pi(-6.2f)));

    CHECK(near(clamp(-1.0f, 0.0f, 2.0f), 0.0f));
    CHECK(near(clamp(5.0f, 0.0f, 2.0f), 2.0f));
    CHECK(near(clamp(1.0f, 0.0f, 2.0f), 1.0f));

    CHECK(near(lerp(2.0f, 4.0f, 0.5f), 3.0f));
    CHECK(near(lerp(2.0f, 4.0f, 0.0f), 2.0f));

    // 端点符号相反时,中间结果不能溢出
    CHECK(std::isfinite(lerp(-std::numeric_limits<float>::max(),
                             std::numeric_limits<float>::max(), 0.5f)));
    CHECK(near(lerp(-std::numeric_limits<float>::max(),
                    std::numeric_limits<float>::max(), 0.5f),
               0.0f, 1e6f));

    // 反插值:先由值算进度,再插值回去
    CHECK(near(inverse_lerp(0.0f, 100.0f, 25.0f), 0.25f));
    CHECK(near(inverse_lerp(0.0f, 100.0f, 0.0f), 0.0f));
    CHECK(near(inverse_lerp(0.0f, 100.0f, 100.0f), 1.0f));
    CHECK(near(inverse_lerp(0.0f, 100.0f, 150.0f), 1.5f));
    CHECK(near(inverse_lerp(10.0f, 20.0f, 12.0f), 0.2f));
    CHECK(near(inverse_lerp(5.0f, 5.0f, 7.0f), 0.0f));
    // 窄区间是合法区间,不能被当成退化
    CHECK(near(inverse_lerp(0.0f, 1e-7f, 1e-7f), 1.0f, 1e-3f));
    CHECK(near(inverse_lerp(0.0f, 1e-7f, 0.5e-7f), 0.5f, 1e-3f));
    CHECK(near(lerp(0.0f, 100.0f, inverse_lerp(0.0f, 100.0f, 37.0f)), 37.0f));

    CHECK(near(deadzone(0.4f, 0.5f), 0.0f));
    CHECK(near(deadzone(-0.49f, 0.5f), 0.0f));
    CHECK(near(deadzone(0.6f, 0.5f), 0.6f));
}

// ---------- 向量 ----------

void test_vec3()
{
    const Vec3 a{1.0f, 2.0f, 3.0f};
    const Vec3 b{4.0f, 5.0f, 6.0f};

    CHECK(near_vec(a + b, Vec3{5.0f, 7.0f, 9.0f}));
    CHECK(near_vec(b - a, Vec3{3.0f, 3.0f, 3.0f}));
    CHECK(near_vec(-a, Vec3{-1.0f, -2.0f, -3.0f}));
    CHECK(near_vec(a * 2.0f, Vec3{2.0f, 4.0f, 6.0f}));
    CHECK(near_vec(a / 2.0f, Vec3{0.5f, 1.0f, 1.5f}));
    CHECK(near_vec(a / -2.0f, Vec3{-0.5f, -1.0f, -1.5f}));
    // 小除数合法,只拒绝精确的零
    CHECK(near_vec(Vec3{1e-8f, 0.0f, 0.0f} / 1e-8f, Vec3{1.0f, 0.0f, 0.0f}, 1e-3f));

    CHECK(near(a.dot(b), 32.0f));
    CHECK(near_vec(a.cross(b), Vec3{-3.0f, 6.0f, -3.0f}));

    const Vec3 x{1.0f, 0.0f, 0.0f};
    const Vec3 y{0.0f, 1.0f, 0.0f};
    CHECK(near(x.cross(y).z, 1.0f));
    CHECK(near(x.length(), 1.0f));
    CHECK(near(a.length_squared(), 14.0f));

    const Vec3 unit = a.normalized();
    CHECK(near(unit.length(), 1.0f, 1e-4f));

    // 零向量与近零向量得到 NaN
    CHECK(std::isnan(Vec3{}.normalized().x));
    CHECK(std::isnan(Vec3{1e-9f, 0.0f, 0.0f}.normalized().x));

    // 极大值不能溢出成零向量
    const Vec3 huge = Vec3{1e20f, 0.0f, 0.0f}.normalized();
    CHECK(near_vec(huge, Vec3{1.0f, 0.0f, 0.0f}, 1e-4f));
    // 非有限输入统一传播 NaN,不触发断言
    const float nan_value = std::numeric_limits<float>::quiet_NaN();
    const float inf_value = std::numeric_limits<float>::infinity();
    CHECK(std::isnan(Vec3{nan_value, 1.0f, 0.0f}.normalized().x));
    CHECK(std::isnan(Vec3{inf_value, 1.0f, 0.0f}.normalized().x));
    CHECK(std::isnan(Vec3{nan_value, 1.0f, 0.0f}.length()));

    CHECK(std::isfinite(Vec3{1e20f, 0.0f, 0.0f}.length()));
    CHECK(near(Vec3{1e20f, 0.0f, 0.0f}.length(), 1e20f, 1e14f));

    CHECK(a.is_finite());
    CHECK(!(Vec3{std::nanf(""), 0.0f, 0.0f}.is_finite()));
}

// ---------- 四元数 ----------

void test_quaternion()
{
    const Quaternion identity;

    // 单位元
    const Quaternion yaw_90 = euler_to_quat(EulerZYX{0.5f * PI, 0.0f, 0.0f});
    const Quaternion product = identity * yaw_90;
    CHECK(near(product.w, yaw_90.w));
    CHECK(near(product.z, yaw_90.z));

    // Rz(+90°) 把 x 轴转到 y 轴
    const Vec3 rotated = yaw_90.rotate(Vec3{1.0f, 0.0f, 0.0f});
    CHECK(near_vec(rotated, Vec3{0.0f, 1.0f, 0.0f}, 1e-4f));

    // 共轭就是把旋转反过来
    const Vec3 back = yaw_90.conjugate().rotate(rotated);
    CHECK(near_vec(back, Vec3{1.0f, 0.0f, 0.0f}, 1e-4f));

    // 欧拉角往返
    const EulerZYX source{0.3f, 0.2f, -0.1f};
    const EulerZYX restored = quat_to_euler(euler_to_quat(source));
    CHECK(near(restored.yaw_rad, source.yaw_rad, 1e-4f));
    CHECK(near(restored.pitch_rad, source.pitch_rad, 1e-4f));
    CHECK(near(restored.roll_rad, source.roll_rad, 1e-4f));

    // 零模长得到 NaN,由调用方处理
    const Quaternion zero = Quaternion{0.0f, 0.0f, 0.0f, 0.0f}.normalized();
    CHECK(std::isnan(zero.w));
    CHECK(!zero.is_finite());

    // 极大模长不能溢出成零四元数
    const Quaternion huge = Quaternion{1e20f, 0.0f, 0.0f, 0.0f}.normalized();
    CHECK(near(huge.w, 1.0f, 1e-4f));
    CHECK(near(huge.x, 0.0f, 1e-4f));
    CHECK(std::isfinite(Quaternion{1e20f, 0.0f, 0.0f, 0.0f}.norm()));

    // 非有限输入同样传播 NaN,不停机
    const float nan_q = std::numeric_limits<float>::quiet_NaN();
    const float inf_q = std::numeric_limits<float>::infinity();
    CHECK(std::isnan(Quaternion{nan_q, 1.0f, 0.0f, 0.0f}.normalized().w));
    CHECK(std::isnan(Quaternion{inf_q, 1.0f, 0.0f, 0.0f}.normalized().w));

    // 俯仰接近 90° 时结果仍然有限
    const EulerZYX edge = quat_to_euler(euler_to_quat(EulerZYX{0.0f, 0.5f * PI, 0.0f}));
    CHECK(std::isfinite(edge.yaw_rad));
    CHECK(std::isfinite(edge.pitch_rad));
    CHECK(std::isfinite(edge.roll_rad));
    CHECK(near(edge.pitch_rad, 0.5f * PI, 1e-3f));

    // 万向节锁:yaw 与 roll 不唯一,但重新组合后必须是同一个旋转
    const EulerZYX lock_source{0.7f, 0.5f * PI, -0.2f};
    const Quaternion lock_q = euler_to_quat(lock_source);
    const EulerZYX lock_out = quat_to_euler(lock_q);
    CHECK(near(lock_out.pitch_rad, 0.5f * PI, 1e-3f));
    CHECK(near(lock_out.roll_rad, 0.0f));
    CHECK(near(lock_out.yaw_rad, 0.9f, 1e-2f));    // yaw - roll

    const Quaternion lock_back = euler_to_quat(lock_out);
    const float lock_dot = std::fabs(lock_q.w * lock_back.w + lock_q.x * lock_back.x +
                                     lock_q.y * lock_back.y + lock_q.z * lock_back.z);
    CHECK(lock_dot > 0.9999f);

    // 负向锁点
    const EulerZYX lock_neg{0.7f, -0.5f * PI, -0.2f};
    const Quaternion lock_neg_q = euler_to_quat(lock_neg);
    const EulerZYX lock_neg_out = quat_to_euler(lock_neg_q);
    const Quaternion lock_neg_back = euler_to_quat(lock_neg_out);
    const float lock_neg_dot = std::fabs(lock_neg_q.w * lock_neg_back.w +
                                         lock_neg_q.x * lock_neg_back.x +
                                         lock_neg_q.y * lock_neg_back.y +
                                         lock_neg_q.z * lock_neg_back.z);
    CHECK(lock_neg_dot > 0.9999f);
}

// ---------- 矩阵 ----------

void test_matrix()
{
    using Mat2 = Matrix<2, 2>;
    using Mat3 = Matrix<3, 3>;

    const Mat2 a{{1.0f, 2.0f,
                  3.0f, 4.0f}};
    const Mat2 b{{5.0f, 6.0f,
                  7.0f, 8.0f}};

    // 元素访问与逐元素运算
    CHECK(near(a(0, 1), 2.0f));
    CHECK(near(a(1, 0), 3.0f));
    CHECK(near((a + b)(0, 0), 6.0f));
    CHECK(near((a - b)(1, 1), -4.0f));
    CHECK(near((-a)(0, 1), -2.0f));
    CHECK(near((a * 2.0f)(1, 0), 6.0f));
    CHECK(near((2.0f * a)(1, 0), 6.0f));
    CHECK(near((a / 2.0f)(1, 0), 1.5f));

    // 单位矩阵与矩阵乘
    const Mat2 identity = Mat2::identity();
    CHECK(near((a * identity)(0, 1), 2.0f));
    CHECK(near((identity * a)(1, 1), 4.0f));

    const Matrix<2, 3> wide{{1.0f, 2.0f, 3.0f,
                             4.0f, 5.0f, 6.0f}};
    const Matrix<3, 2> tall{{7.0f, 8.0f,
                             9.0f, 10.0f,
                             11.0f, 12.0f}};
    const Matrix<2, 2> product = wide * tall;
    CHECK(near(product(0, 0), 58.0f));
    CHECK(near(product(0, 1), 64.0f));
    CHECK(near(product(1, 0), 139.0f));
    CHECK(near(product(1, 1), 154.0f));

    // 转置交换行列数
    const Matrix<3, 2> transposed = wide.transposed();
    CHECK(near(transposed(0, 0), 1.0f));
    CHECK(near(transposed(2, 1), 6.0f));

    // 短别名与原名等价
    const Matrix<3, 2> transposed_short = wide.T();
    CHECK(near(transposed_short(0, 0), 1.0f));
    CHECK(near(transposed_short(2, 1), 6.0f));
    const Mat2 identity_short = Mat2::I();
    CHECK(near(identity_short(0, 0), 1.0f));
    CHECK(near(identity_short(1, 1), 1.0f));
    CHECK(near(identity_short(0, 1), 0.0f));

    // 矩阵乘向量
    const Matrix<3, 1> x{{1.0f, 2.0f, 3.0f}};
    const Mat3 f{{1.0f, 0.0f, 0.0f,
                  0.0f, 2.0f, 0.0f,
                  0.0f, 0.0f, 3.0f}};
    const Matrix<3, 1> y = f * x;
    CHECK(near(y(0, 0), 1.0f));
    CHECK(near(y(1, 0), 4.0f));
    CHECK(near(y(2, 0), 9.0f));

    // 行列式
    CHECK(near(a.determinant(), -2.0f));
    const Mat3 m{{2.0f, 1.0f, 0.0f,
                  1.0f, 3.0f, 1.0f,
                  0.0f, 1.0f, 2.0f}};
    CHECK(near(m.determinant(), 8.0f));

    // 逆矩阵:a * a^-1 == I
    const Mat2 inverse = a.inverse();
    CHECK(near(inverse(0, 0), -2.0f));
    CHECK(near(inverse(0, 1), 1.0f));
    CHECK(near(inverse(1, 0), 1.5f));
    CHECK(near(inverse(1, 1), -0.5f));
    const Mat2 round_trip = a * inverse;
    CHECK(near(round_trip(0, 0), 1.0f));
    CHECK(near(round_trip(0, 1), 0.0f));
    CHECK(near(round_trip(1, 0), 0.0f));
    CHECK(near(round_trip(1, 1), 1.0f));

    const Mat3 round_trip3 = m * m.inverse();
    for (std::size_t row = 0; row < 3U; ++row)
    {
        for (std::size_t col = 0; col < 3U; ++col)
        {
            CHECK(near(round_trip3(row, col), row == col ? 1.0f : 0.0f));
        }
    }

    // 条件数有限但行列式很小,不能误判为奇异
    const Matrix<2, 2> scaled2{{1.0f, 0.0f, 0.0f, 0.005f}};
    const Matrix<2, 2> inverse2 = scaled2.inverse();
    CHECK(inverse2.is_finite());
    CHECK(near(inverse2(0, 0), 1.0f));
    CHECK(near(inverse2(1, 1), 200.0f, 1e-2f));

    const Mat3 scaled3{{1.0f, 0.0f, 0.0f,
                        0.0f, 0.005f, 0.0f,
                        0.0f, 0.0f, 0.005f}};
    const Mat3 inverse3 = scaled3.inverse();
    CHECK(inverse3.is_finite());
    CHECK(near(inverse3(1, 1), 200.0f, 1e-2f));
    CHECK(near(inverse3(2, 2), 200.0f, 1e-2f));

    const Matrix<4, 4> scaled4{{
        1.0f,
        0.0f,
        0.0f,
        0.0f,
        0.0f,
        0.005f,
        0.0f,
        0.0f,
        0.0f,
        0.0f,
        0.005f,
        0.0f,
        0.0f,
        0.0f,
        0.0f,
        0.005f,
    }};
    const Matrix<4, 4> inverse4 = scaled4.inverse();
    CHECK(inverse4.is_finite());
    CHECK(near(inverse4(0, 0), 1.0f));
    CHECK(near(inverse4(1, 1), 200.0f, 1e-2f));
    CHECK(near(inverse4(3, 3), 200.0f, 1e-2f));

    // 重复行和全零行仍然必须拒绝
    const Mat3 duplicated{{1.0f, 2.0f, 3.0f,
                           1.0f, 2.0f, 3.0f,
                           4.0f, 5.0f, 6.0f}};
    CHECK(!duplicated.inverse().is_finite());

    const Matrix<4, 4> zero_row{{
        1.0f,
        0.0f,
        0.0f,
        0.0f,
        0.0f,
        0.0f,
        0.0f,
        0.0f,
        0.0f,
        0.0f,
        1.0f,
        0.0f,
        0.0f,
        0.0f,
        0.0f,
        1.0f,
    }};
    CHECK(!zero_row.inverse().is_finite());

    // 整体缩放:条件数仍为 1,闭式路径不能因为行列式中途溢出而失败
    const Matrix<2, 2> tiny2{{1e-20f, 0.0f, 0.0f, 1e-20f}};
    const Matrix<2, 2> tiny2_inverse = tiny2.inverse();
    CHECK(tiny2_inverse.is_finite());
    CHECK(near(tiny2_inverse(0, 0) / 1e20f, 1.0f, 1e-5f));

    const Mat3 tiny3{{1e-13f, 0.0f, 0.0f,
                      0.0f, 1e-13f, 0.0f,
                      0.0f, 0.0f, 1e-13f}};
    const Mat3 tiny3_inverse = tiny3.inverse();
    CHECK(tiny3_inverse.is_finite());
    CHECK(near(tiny3_inverse(0, 0) / 1e13f, 1.0f, 1e-5f));

    const Matrix<4, 4> tiny4{{
        1e-10f,
        0.0f,
        0.0f,
        0.0f,
        0.0f,
        1e-10f,
        0.0f,
        0.0f,
        0.0f,
        0.0f,
        1e-10f,
        0.0f,
        0.0f,
        0.0f,
        0.0f,
        1e-10f,
    }};
    const Matrix<4, 4> tiny4_inverse = tiny4.inverse();
    CHECK(tiny4_inverse.is_finite());
    CHECK(near(tiny4_inverse(0, 0) / 1e10f, 1.0f, 1e-5f));

    const Matrix<4, 4> huge4{{
        1e10f,
        0.0f,
        0.0f,
        0.0f,
        0.0f,
        1e10f,
        0.0f,
        0.0f,
        0.0f,
        0.0f,
        1e10f,
        0.0f,
        0.0f,
        0.0f,
        0.0f,
        1e10f,
    }};
    const Matrix<4, 4> huge4_inverse = huge4.inverse();
    CHECK(huge4_inverse.is_finite());
    CHECK(near(huge4_inverse(0, 0) / 1e-10f, 1.0f, 1e-5f));

    // 非有限输入在所有尺寸上都必须返回 NaN,不能伪装成合法结果
    const float inf_value = std::numeric_limits<float>::infinity();
    const Matrix<1, 1> positive_infinite{{inf_value}};
    const Matrix<1, 1> negative_infinite{{-inf_value}};
    const Matrix<1, 1> not_a_number{{std::nanf("")}};
    CHECK(!positive_infinite.inverse().is_finite());
    CHECK(!negative_infinite.inverse().is_finite());
    CHECK(!not_a_number.inverse().is_finite());

    const Matrix<2, 2> infinite2{{1.0f, 0.0f, 0.0f, inf_value}};
    CHECK(!infinite2.inverse().is_finite());

    const Mat3 infinite3{{1.0f, 0.0f, 0.0f,
                          0.0f, 1.0f, 0.0f,
                          0.0f, 0.0f, inf_value}};
    CHECK(!infinite3.inverse().is_finite());

    // 混合负 NaN 和后续有限值,幅值扫描仍须拒绝整个输入。
    Matrix<4, 4> nonfinite4 = huge4;
    nonfinite4(0, 1) = std::copysign(std::numeric_limits<float>::quiet_NaN(), -1.0f);
    for (float value : nonfinite4.inverse().data)
    {
        CHECK(std::isnan(value));
    }

    const Matrix<5, 5> infinite5{{
        1.0f,
        0.0f,
        0.0f,
        0.0f,
        0.0f,
        0.0f,
        1.0f,
        0.0f,
        0.0f,
        0.0f,
        0.0f,
        0.0f,
        1.0f,
        0.0f,
        0.0f,
        0.0f,
        0.0f,
        0.0f,
        1.0f,
        0.0f,
        0.0f,
        0.0f,
        0.0f,
        0.0f,
        inf_value,
    }};
    CHECK(!infinite5.inverse().is_finite());

    // 1×1 闭式
    const Matrix<1, 1> single{{4.0f}};
    CHECK(near(single.inverse()(0, 0), 0.25f));
    const Matrix<1, 1> single_zero{{0.0f}};
    CHECK(!single_zero.inverse().is_finite());

    // 3×3 闭式:与手算结果逐项对照
    const Mat3 known{{1.0f, 2.0f, 3.0f,
                      0.0f, 1.0f, 4.0f,
                      5.0f, 6.0f, 0.0f}};
    const Mat3 expected{{-24.0f, 18.0f, 5.0f,
                         20.0f, -15.0f, -4.0f,
                         -5.0f, 4.0f, 1.0f}};
    const Mat3 known_inverse = known.inverse();
    for (std::size_t row = 0; row < 3U; ++row)
    {
        for (std::size_t col = 0; col < 3U; ++col)
        {
            CHECK(near(known_inverse(row, col), expected(row, col)));
        }
    }

    // 非对称 4×4 闭式:覆盖各余子式的符号和伴随矩阵的转置
    const Matrix<4, 4> dense4{{5.0f, 1.0f, -2.0f, 1.0f,
                              -1.0f, 6.0f, 1.0f, 2.0f,
                              2.0f, -1.0f, 7.0f, 1.0f,
                              1.0f, 2.0f, -1.0f, 8.0f}};
    const Matrix<4, 4> dense4_inverse = dense4.inverse();
    CHECK(dense4_inverse.is_finite());
    const Matrix<4, 4> dense4_round_trip = dense4 * dense4_inverse;
    for (std::size_t row = 0; row < 4U; ++row)
    {
        for (std::size_t col = 0; col < 4U; ++col)
        {
            CHECK(near(dense4_round_trip(row, col), row == col ? 1.0f : 0.0f, 1e-4f));
        }
    }

    // 3×3 奇异:第二行是第一行的两倍
    const Mat3 singular3{{1.0f, 2.0f, 3.0f,
                          2.0f, 4.0f, 6.0f,
                          1.0f, 1.0f, 1.0f}};
    CHECK(near(singular3.determinant(), 0.0f));
    CHECK(!singular3.inverse().is_finite());

    // 奇异矩阵:行列式为 0,逆返回 NaN
    const Mat2 singular{{1.0f, 2.0f,
                         2.0f, 4.0f}};
    CHECK(near(singular.determinant(), 0.0f));
    CHECK(!singular.inverse().is_finite());
    CHECK(std::isnan(singular.inverse()(0, 0)));

    // 非有限输入传播
    const float nan_value = std::numeric_limits<float>::quiet_NaN();
    const Mat2 broken{{nan_value, 0.0f,
                       0.0f, 1.0f}};
    CHECK(!broken.is_finite());

    // 非 4 倍数维度:验证多累加器的尾循环
    Matrix<5, 5> a5;
    Matrix<5, 5> ones5;
    for (std::size_t row = 0; row < 5U; ++row)
    {
        for (std::size_t col = 0; col < 5U; ++col)
        {
            a5(row, col) = static_cast<float>(row + col);
            ones5(row, col) = 1.0f;
        }
    }
    const Matrix<5, 5> row_sums5 = a5 * ones5;
    CHECK(near(row_sums5(0, 0), 10.0f));    // 0+1+2+3+4
    CHECK(near(row_sums5(4, 0), 30.0f));    // 4+5+6+7+8

    // 六维内核覆盖方阵和常见矩形乘法尺寸。
    Matrix<6, 6> a6;
    Matrix<6, 6> b6;
    Matrix<6, 3> a63;
    Matrix<3, 6> b36;
    for (std::size_t row = 0; row < 6U; ++row)
    {
        for (std::size_t column = 0; column < 6U; ++column)
        {
            a6(row, column) = 0.25f * static_cast<float>(row + 1U) - 0.1f * static_cast<float>(column);
            b6(row, column) = (row == column ? 1.0f : 0.0f) + 0.05f * static_cast<float>(row + column);
        }
        for (std::size_t column = 0; column < 3U; ++column)
        {
            a63(row, column) =
                0.1f * static_cast<float>(row + 1U) - 0.04f * static_cast<float>(column);
        }
    }
    for (std::size_t row = 0; row < 3U; ++row)
    {
        for (std::size_t column = 0; column < 6U; ++column)
        {
            b36(row, column) =
                0.2f * static_cast<float>(row + 1U) + 0.03f * static_cast<float>(column);
        }
    }
    const Matrix<6, 6> product66 = a6 * b6;
    const Matrix<6, 6> product636 = a63 * b36;
    const Matrix<6, 3> product663 = a6 * a63;
    const Matrix<3, 6> product366 = b36 * b6;
    for (std::size_t row = 0; row < 6U; ++row)
    {
        for (std::size_t column = 0; column < 6U; ++column)
        {
            float expected = 0.0f;
            for (std::size_t k = 0; k < 6U; ++k)
            {
                expected += a6(row, k) * b6(k, column);
            }
            CHECK(near(product66(row, column), expected, 1e-5f));

            expected = 0.0f;
            for (std::size_t k = 0; k < 3U; ++k)
            {
                expected += a63(row, k) * b36(k, column);
            }
            CHECK(near(product636(row, column), expected, 1e-5f));
        }
        for (std::size_t column = 0; column < 3U; ++column)
        {
            float expected = 0.0f;
            for (std::size_t k = 0; k < 6U; ++k)
            {
                expected += a6(row, k) * a63(k, column);
            }
            CHECK(near(product663(row, column), expected, 1e-5f));
        }
    }
    for (std::size_t row = 0; row < 3U; ++row)
    {
        for (std::size_t column = 0; column < 6U; ++column)
        {
            float expected = 0.0f;
            for (std::size_t k = 0; k < 6U; ++k)
            {
                expected += b36(row, k) * b6(k, column);
            }
            CHECK(near(product366(row, column), expected, 1e-5f));
        }
    }

    // 通用求逆需要多次换行,左右两侧必须使用相同的主元行。
    const Matrix<5, 5> pivoted5{{1.0f, 2.0f, 9.0f, -1.0f, 2.0f,
                                 8.0f, 1.0f, 2.0f, 1.0f, -1.0f,
                                 -1.0f, 1.0f, 1.0f, 2.0f, 9.0f,
                                 1.0f, 9.0f, -1.0f, 1.0f, 2.0f,
                                 2.0f, -1.0f, 1.0f, 9.0f, 1.0f}};
    const Matrix<5, 5> pivoted5_round_trip = pivoted5 * pivoted5.inverse();
    for (std::size_t row = 0; row < 5U; ++row)
    {
        for (std::size_t col = 0; col < 5U; ++col)
        {
            CHECK(near(pivoted5_round_trip(row, col), row == col ? 1.0f : 0.0f, 1e-4f));
        }
    }

    // 15 维:宽矩阵乘法
    Matrix<15, 15> a15;
    Matrix<15, 15> ones15;
    for (std::size_t row = 0; row < 15U; ++row)
    {
        for (std::size_t col = 0; col < 15U; ++col)
        {
            a15(row, col) = static_cast<float>(row + col);
            ones15(row, col) = 1.0f;
        }
    }
    const Matrix<15, 15> row_sums15 = a15 * ones15;
    CHECK(near(row_sums15(0, 0), 105.0f));     // 0+1+...+14
    CHECK(near(row_sums15(14, 0), 315.0f));    // 14*15 + 105
    CHECK(near(row_sums15(7, 9), 210.0f));     // 7*15 + 105

    // 15 维:对角占优矩阵求逆,整块往返误差
    Matrix<15, 15> dominant;
    for (std::size_t row = 0; row < 15U; ++row)
    {
        for (std::size_t col = 0; col < 15U; ++col)
        {
            dominant(row, col) = (row == col) ? 4.0f : 0.25f;
        }
    }
    const Matrix<15, 15> dominant_inverse = dominant.inverse();
    CHECK(dominant_inverse.is_finite());
    // A = 3.75*I + 0.25*J,逆为 (1/a)I - (b/(a(a+n*b)))J
    CHECK(near(dominant_inverse(0, 0), 0.2577778f, 1e-4f));
    CHECK(near(dominant_inverse(0, 1), -0.0088889f, 1e-4f));

    const Matrix<15, 15> large_round_trip = dominant * dominant_inverse;
    float large_error = 0.0f;
    for (std::size_t row = 0; row < 15U; ++row)
    {
        for (std::size_t col = 0; col < 15U; ++col)
        {
            const float expected_value = (row == col) ? 1.0f : 0.0f;
            large_error = std::fmax(large_error, std::fabs(large_round_trip(row, col) - expected_value));
        }
    }
    CHECK(large_error < 1e-2f);
}

// ---------- 姿态 ESKF ----------

void test_attitude_eskf()
{
    // 静止:重力与预测一致,残差为零,姿态不变
    AttitudeESKF still{AttitudeESKFParams{}, Quaternion{}};
    CHECK(still.predict(Vec3{}, 0.01f));
    CHECK(still.correct_accel(Vec3{0.0f, 0.0f, 9.80665f}));
    CHECK(near(still.q_.w, 1.0f, 1e-5f));
    CHECK(near(still.q_.z, 0.0f, 1e-5f));

    // 绕 y 轴倾斜 10°,持续修正后俯仰角收敛
    // 机体绕 y 轴正转 θ 时,机体系重力方向是 {-sinθ, 0, cosθ}
    AttitudeESKF tilted{AttitudeESKFParams{}, Quaternion{}};
    const float tilt = 10.0f * PI / 180.0f;
    const Vec3 accel{-std::sin(tilt) * 9.80665f, 0.0f, std::cos(tilt) * 9.80665f};
    for (int step = 0; step < 200; ++step)
    {
        CHECK(tilted.predict(Vec3{}, 0.01f));
        CHECK(tilted.correct_accel(accel));
    }
    const EulerZYX settled = quat_to_euler(tilted.q_);
    CHECK(near(settled.pitch_rad, tilt, 0.01f));

    // 陀螺积分:绕 z 轴 1 rad/s 积分 1 s
    AttitudeESKF gyro_only{AttitudeESKFParams{}, Quaternion{}};
    for (int step = 0; step < 100; ++step)
    {
        CHECK(gyro_only.predict(Vec3{0.0f, 0.0f, 1.0f}, 0.01f));
    }
    const EulerZYX integrated = quat_to_euler(gyro_only.q_);
    CHECK(near(integrated.yaw_rad, 1.0f, 0.01f));

    // 非有限输入拒绝,状态不变
    const float kept_w = gyro_only.q_.w;
    CHECK(!gyro_only.predict(
        Vec3{std::numeric_limits<float>::quiet_NaN(), 0.0f, 0.0f}, 0.01f));
    CHECK(!gyro_only.correct_accel(
        Vec3{std::numeric_limits<float>::quiet_NaN(), 0.0f, 0.0f}));
    CHECK(near(gyro_only.q_.w, kept_w));

    // Z 轴零偏可外部同步,且不进入 5 维误差状态
    gyro_only.set_z_gyro_bias(0.05f);
    CHECK(near(gyro_only.b_.z, 0.05f));
    CHECK(near(gyro_only.b_.x, 0.0f));

    // 磁航向修正:初始偏航 0.3 rad,磁场指向导航 x 轴
    AttitudeESKF mag_off{AttitudeESKFParams{},
                         euler_to_quat(EulerZYX{0.3f, 0.0f, 0.0f})};
    for (int step = 0; step < 50; ++step)
    {
        CHECK(mag_off.predict(Vec3{}, 0.01f));
        CHECK(mag_off.correct_mag(Vec3{1.0f, 0.0f, 0.0f}));
    }
    CHECK(std::fabs(quat_to_euler(mag_off.q_).yaw_rad) < 0.1f);
    // 默认不估计 Z 零偏:磁修正不能动 bz
    CHECK(near(mag_off.b_.z, 0.0f));

    // 打开 Z 零偏估计:磁航向仍收敛,第 6 维获得方差
    AttitudeESKFParams mag_params;
    mag_params.is_z_bias_estimated = true;
    AttitudeESKF mag_on{mag_params, euler_to_quat(EulerZYX{0.3f, 0.0f, 0.0f})};
    for (int step = 0; step < 50; ++step)
    {
        CHECK(mag_on.predict(Vec3{}, 0.01f));
        CHECK(mag_on.correct_mag(Vec3{1.0f, 0.0f, 0.0f}));
    }
    CHECK(std::fabs(quat_to_euler(mag_on.q_).yaw_rad) < 0.1f);
    CHECK(mag_on.P_(5, 5) > 0.0f);
}

void test_mahony()
{
    constexpr float dt = 0.001f;
    const Vec3 gravity{0.0f, 0.0f, 9.80665f};

    // 六轴:从单位姿态收敛到 10° 倾斜
    const Quaternion truth = euler_to_quat(EulerZYX{0.0f, 0.12f, 0.08f});
    const Vec3 tilted_accel =
        truth.conjugate().rotate(Vec3{0.0f, 0.0f, 1.0f}) * 9.80665f;

    Mahony six_axis{};
    bool ok = true;
    for (int step = 0; step < 5000; ++step)
    {
        ok = six_axis.update(Vec3{}, tilted_accel, dt) && ok;
    }
    CHECK(ok);

    const float tilt_dot = std::fabs(six_axis.q_.w * truth.w + six_axis.q_.x * truth.x +
                                     six_axis.q_.y * truth.y + six_axis.q_.z * truth.z);
    CHECK(tilt_dot > 0.9999f);

    // 零偏:陀螺恒定 0.02 rad/s,姿态静止,积分项收敛到该零偏
    Mahony biased{};
    ok = true;
    for (int step = 0; step < 30000; ++step)
    {
        ok = biased.update(Vec3{0.02f, 0.0f, 0.0f}, gravity, dt) && ok;
    }
    CHECK(ok);
    CHECK(near(biased.b_.x, 0.02f, 0.004f));

    // 九轴:初始偏航 0.4 rad,磁向量指向导航 x 轴
    const Quaternion yaw_truth = euler_to_quat(EulerZYX{0.4f, 0.0f, 0.0f});
    const Vec3 mag = yaw_truth.conjugate().rotate(Vec3{1.0f, 0.0f, 0.0f});

    Mahony nine_axis{};
    ok = true;
    for (int step = 0; step < 40000; ++step)
    {
        ok = nine_axis.update(Vec3{}, gravity, mag, dt) && ok;
    }
    CHECK(ok);

    const float yaw_dot = std::fabs(nine_axis.q_.w * yaw_truth.w +
                                    nine_axis.q_.x * yaw_truth.x +
                                    nine_axis.q_.y * yaw_truth.y +
                                    nine_axis.q_.z * yaw_truth.z);
    CHECK(yaw_dot > 0.9999f);

    // 门控关闭:只积分陀螺,1 s 后横滚约 1 rad
    Mahony gyro_only{};
    ok = true;
    for (int step = 0; step < 1000; ++step)
    {
        ok = gyro_only.update(Vec3{1.0f, 0.0f, 0.0f}, dt) && ok;
    }
    CHECK(ok);
    CHECK(near(quat_to_euler(gyro_only.q_).roll_rad, 1.0f, 0.01f));

    // 非有限输入拒绝,状态不变
    const float kept_w = gyro_only.q_.w;
    CHECK(!gyro_only.update(
        Vec3{std::numeric_limits<float>::quiet_NaN(), 0.0f, 0.0f}, dt));
    CHECK(!gyro_only.update(
        Vec3{}, Vec3{std::numeric_limits<float>::infinity(), 0.0f, 0.0f}, dt));
    CHECK(near(gyro_only.q_.w, kept_w));

    // 零加速度 / 零磁在带量测的重载里被拒绝
    CHECK(!six_axis.update(Vec3{}, Vec3{}, dt));
    CHECK(!six_axis.update(Vec3{}, gravity, Vec3{}, dt));
}

// ---------- VQF ----------

void test_vqf()
{
    constexpr float dt = 0.001f;
    const Vec3 gravity{0.0f, 0.0f, 9.80665f};

    // 纯陀螺积分:1 rad/s 绕 z 轴 1 s
    {
        VQF filter{dt};
        bool ok = true;
        for (int step = 0; step < 1000; ++step)
        {
            ok = filter.update_gyro(Vec3{0.0f, 0.0f, 1.0f}) && ok;
        }
        CHECK(ok);
        CHECK(near(quat_to_euler(filter.quat_6d()).yaw_rad, 1.0f, 0.01f));
    }

    // 六轴倾斜:真值绕 y 轴 10°,1 kHz 仿真 10 s
    {
        const float tilt = 10.0f * PI / 180.0f;
        const Quaternion truth = euler_to_quat(EulerZYX{0.0f, tilt, 0.0f});
        const Vec3 accel = truth.conjugate().rotate(gravity);

        VQF filter{dt};
        bool ok = true;
        for (int step = 0; step < 10000; ++step)
        {
            ok = filter.update_gyro(Vec3{}) && ok;
            ok = filter.update_accel(accel) && ok;
        }
        CHECK(ok);

        const Quaternion estimate = filter.quat_6d();
        const float dot = std::fabs(estimate.w * truth.w + estimate.x * truth.x +
                                    estimate.y * truth.y + estimate.z * truth.z);
        CHECK(dot > 0.999f);
    }

    // 九轴航向:初始偏航 0.3 rad,磁场指向导航 +y,200 Hz 仿真 40 s。
    // 关闭磁干扰拒绝:静止仿真没有角速度,新磁场参考不会建立,修正增益恒为 0。
    {
        VQFParams params{};
        params.magDistRejectionEnabled = false;
        const Quaternion truth = euler_to_quat(EulerZYX{0.3f, 0.0f, 0.0f});
        const Vec3 accel = truth.conjugate().rotate(gravity);
        const Vec3 mag = truth.conjugate().rotate(Vec3{0.0f, 1.0f, 0.0f});

        VQF filter{0.005f, params};
        bool ok = true;
        for (int step = 0; step < 8000; ++step)
        {
            ok = filter.update_gyro(Vec3{}) && ok;
            ok = filter.update_accel(accel) && ok;
            ok = filter.update_mag(mag) && ok;
        }
        CHECK(ok);

        const Quaternion estimate = filter.quat_9d();
        const float dot = std::fabs(estimate.w * truth.w + estimate.x * truth.x +
                                    estimate.y * truth.y + estimate.z * truth.z);
        CHECK(dot > 0.999f);
    }

    // 静止检测:静止数据持续 3 s 后置位
    {
        VQF filter{dt};
        bool ok = true;
        for (int step = 0; step < 3000; ++step)
        {
            ok = filter.update_gyro(Vec3{}) && ok;
            ok = filter.update_accel(gravity) && ok;
        }
        CHECK(ok);
        CHECK(filter.rest_detected());
    }

    // 非有限输入返回 false,姿态不变
    {
        VQF filter{dt};
        bool ok = filter.update_gyro(Vec3{0.0f, 0.0f, 1.0f});
        ok = filter.update_accel(gravity) && ok;
        CHECK(ok);

        const Quaternion before = filter.quat_6d();
        const float nan = std::numeric_limits<float>::quiet_NaN();
        const float inf = std::numeric_limits<float>::infinity();
        CHECK(!filter.update_gyro(Vec3{nan, 0.0f, 0.0f}));
        CHECK(!filter.update_accel(Vec3{0.0f, inf, 0.0f}));
        CHECK(!filter.update_mag(Vec3{0.0f, 0.0f, nan}));
        CHECK(filter.update_mag(Vec3{1.0e-9f, 0.0f, 0.0f}));    // 过小模长忽略

        const Quaternion after = filter.quat_6d();
        CHECK(near(before.w, after.w) && near(before.x, after.x) &&
              near(before.y, after.y) && near(before.z, after.z));
    }

    // 构造参数非法(采样率 <= 0、tau <= 0、sigma < 0)会触发 UNIMUX_ASSERT。
    // 测试框架没有进程级断言捕获,这里只记录约定,不做死亡测试。

    // reset 后回到单位四元数、零偏清零、静止标志复位
    {
        VQF filter{dt};
        for (int step = 0; step < 1000; ++step)
        {
            filter.update_gyro(Vec3{0.0f, 0.0f, 1.0f});
            filter.update_accel(gravity);
        }
        filter.reset();

        const Quaternion unit = filter.quat_6d();
        CHECK(near(unit.w, 1.0f));
        CHECK(near(unit.x, 0.0f));
        CHECK(near(unit.y, 0.0f));
        CHECK(near(unit.z, 0.0f));
        CHECK(near_vec(filter.bias(), Vec3{}));
        CHECK(!filter.rest_detected());
    }
}

// ---------- CRC ----------

constexpr std::array<std::byte, 9> kCheck{
    std::byte{0x31}, std::byte{0x32}, std::byte{0x33}, std::byte{0x34}, std::byte{0x35},
    std::byte{0x36}, std::byte{0x37}, std::byte{0x38}, std::byte{0x39}};    // "123456789"

// 标准校验值,与实现无关
static_assert(crc16_modbus(ByteView{kCheck}) == 0x4B37);
static_assert(crc8_dji(ByteView{kCheck}) == 0x0B);
static_assert(crc32(ByteView{kCheck}) == 0xCBF43926);
static_assert(crc32_mpeg2(ByteView{kCheck}) == 0x0376E6E7);
static_assert(sum8(ByteView{kCheck}) == 0xDD);    // 0x31 + ... + 0x39 = 0x1DD
static_assert(xor8(ByteView{kCheck}) == 0x31);
static_assert(count_ones(ByteView{kCheck}) == 33);
static_assert(even_parity_bit(ByteView{kCheck}) == 1);
static_assert(odd_parity_bit(ByteView{kCheck}) == 0);

void test_crc()
{
    const ByteView all{kCheck};

    // 空输入返回初值
    CHECK_EQ(crc8_dji(ByteView{}), std::uint8_t{0xFF});
    CHECK_EQ(crc16_modbus(ByteView{}), std::uint16_t{0xFFFF});
    CHECK_EQ(crc32(ByteView{}), std::uint32_t{0x00000000});
    CHECK_EQ(crc32_mpeg2(ByteView{}), std::uint32_t{0xFFFFFFFF});

    // 分段计算与一次计算等价(模板实参含逗号,先算到变量再用宏)
    const ByteView head{kCheck.data(), 4};
    const ByteView tail{kCheck.data() + 4, 5};
    const std::uint8_t crc8_partial = crc8_reflected<0x31, 0xFF>(tail, crc8_dji(head));
    const std::uint16_t crc16_partial = crc16_reflected<0x8005, 0xFFFF>(tail, crc16_modbus(head));
    const std::uint32_t crc32_partial =
        crc32_forward<0x04C11DB7U, 0xFFFFFFFFU>(tail, crc32_mpeg2(head));
    CHECK_EQ(crc8_partial, crc8_dji(all));
    CHECK_EQ(crc16_partial, crc16_modbus(all));
    CHECK_EQ(crc32_partial, crc32_mpeg2(all));
    CHECK(crc32(all) != crc32_mpeg2(all));

    // 不同校验方式对同一份数据给出不同结果
    CHECK(crc8_dji(all) != sum8(all));

    // 单字节改动必须改变结果
    std::array<std::byte, 9> mutated = kCheck;
    mutated[4] = std::byte{0x00};
    CHECK(crc8_dji(ByteView{mutated}) != crc8_dji(all));
    CHECK(crc16_modbus(ByteView{mutated}) != crc16_modbus(all));
    CHECK(crc32(ByteView{mutated}) != crc32(all));
    CHECK(crc32_mpeg2(ByteView{mutated}) != crc32_mpeg2(all));

    // 累加和:初值可接续,空输入为初值
    CHECK_EQ(sum8(ByteView{}), std::uint8_t{0x00});
    CHECK_EQ(sum8(tail, sum8(head)), sum8(all));
    CHECK_EQ(sum8(ByteView{mutated}), static_cast<std::uint8_t>(sum8(all) - 0x35));

    // 异或校验:初值可接续,空输入为初值,顺序无关但内容敏感
    CHECK_EQ(xor8(ByteView{}), std::uint8_t{0x00});
    CHECK_EQ(xor8(tail, xor8(head)), xor8(all));
    CHECK(xor8(ByteView{mutated}) != xor8(all));

    // 奇偶校验位:追加后整段 1 的个数满足要求
    const std::uint8_t even_bit = even_parity_bit(all);
    const std::uint8_t odd_bit = odd_parity_bit(all);
    CHECK_EQ(even_bit, std::uint8_t{1});
    CHECK_EQ(odd_bit, std::uint8_t{0});
    CHECK_EQ((count_ones(all) + even_bit) % 2, std::size_t{0});
    CHECK_EQ((count_ones(all) + odd_bit) % 2, std::size_t{1});

    // 空数据下两种校验位互补
    CHECK_EQ(count_ones(ByteView{}), std::size_t{0});
    CHECK_EQ(even_parity_bit(ByteView{}), std::uint8_t{0});
    CHECK_EQ(odd_parity_bit(ByteView{}), std::uint8_t{1});
}

// ---------- 滤波 ----------

void test_filter()
{
    const float dt = 0.001f;

    // 一阶低通:一个时间常数后到 63.2%
    const float low_cutoff = 1.0f / (2.0f * PI);    // tau = 1 s
    FirstOrderLowPass low{low_cutoff};
    for (int i = 0; i < 1000; ++i)
    {
        low.update(1.0f, dt);
    }
    CHECK(near(low.value_, 1.0f - std::exp(-1.0f), 5e-3f));
    for (int i = 0; i < 9000; ++i)
    {
        low.update(1.0f, dt);
    }
    CHECK(near(low.value_, 1.0f, 1e-3f));

    // 非有限输入直通,状态不变
    const float low_held = low.value_;
    CHECK(std::isnan(low.update(std::nanf(""), dt)));
    CHECK(near(low.value_, low_held));
    const float low_alpha = 1.0f - std::exp(-2.0f * PI * low_cutoff * dt);
    CHECK(near(low.update(0.0f, dt), low_held * (1.0f - low_alpha), 1e-5f));

    // 复位后立刻等于复位值
    low.reset(5.0f);
    CHECK(near(low.update(5.0f, dt), 5.0f));

    // 一阶高通:阶跃第一拍等于极点系数,随后衰减
    FirstOrderHighPass high{1.0f};
    const float first = high.update(1.0f, dt);
    CHECK(near(first, std::exp(-2.0f * PI * 1.0f * dt), 1e-5f));
    CHECK(std::fabs(high.update(1.0f, dt)) < first);

    // 长时恒定输入:输出趋于 0
    FirstOrderHighPass high_dc{1.0f};
    high_dc.reset(1.0f);
    float high_out = 0.0f;
    for (int i = 0; i < 5000; ++i)
    {
        high_out = high_dc.update(1.0f, dt);
    }
    CHECK(std::fabs(high_out) < 1e-3f);

    // 修改截止频率必须让缓存失效:1 Hz 稳态后切到 100 Hz
    FirstOrderLowPass tune_low{1.0f, 1.0f};
    tune_low.set_cutoff(100.0f);
    // alpha = 1 - exp(-0.6283) = 0.4665,输出应为 1 - alpha
    CHECK(near(tune_low.update(0.0f, dt), 0.5335f, 1e-2f));

    FirstOrderHighPass tune_high{1.0f, 0.0f};
    tune_high.set_cutoff(100.0f);
    // 极点 exp(-0.6283) = 0.5335
    CHECK(near(tune_high.update(1.0f, dt), 0.5335f, 1e-2f));

    // 极小 alpha:1 - exp(-x) 会舍入成 0,expm1 仍保留 2π·fc·dt
    FirstOrderLowPass tiny{1.0e-5f};
    CHECK(near(tiny.update(1.0f, 1.0e-3f), 6.2831853e-8f, 1e-9f));

    // 有限输入的中间溢出:状态必须复位,不能留下 NaN
    FirstOrderLowPass overflow_low{1.0f, -std::numeric_limits<float>::max()};
    CHECK(near(overflow_low.update(std::numeric_limits<float>::max(), dt),
               std::numeric_limits<float>::max()));
    CHECK(std::isfinite(overflow_low.value_));

    FirstOrderHighPass overflow_high{1.0f, -std::numeric_limits<float>::max()};
    CHECK(near(overflow_high.update(std::numeric_limits<float>::max(), dt), 0.0f));
    CHECK(std::isfinite(overflow_high.value_));

    // 带通:直流被滤掉,中频保留,高频衰减
    BandPass band_dc{5.0f, 50.0f};
    float band_out = 0.0f;
    for (int i = 0; i < 5000; ++i)
    {
        band_out = band_dc.update(1.0f, dt);
    }
    CHECK(std::fabs(band_out) < 1e-2f);

    // 带通从零输出开始:第二级低通不能拿原始输入当稳态
    BandPass band_preset{5.0f, 50.0f, 10.0f};
    CHECK(near(band_preset.update(10.0f, dt), 0.0f, 1e-5f));

    BandPass band_reset{5.0f, 50.0f};
    band_reset.reset(10.0f);
    CHECK(near(band_reset.update(10.0f, dt), 0.0f, 1e-5f));

    BandPass band_mid{5.0f, 50.0f};
    BandPass band_high{5.0f, 50.0f};
    float mid_peak = 0.0f;
    float fast_peak = 0.0f;
    for (int i = 0; i < 8000; ++i)
    {
        const float t = static_cast<float>(i) * dt;
        const float mid_y = band_mid.update(std::sin(2.0f * PI * 20.0f * t), dt);
        const float high_y = band_high.update(std::sin(2.0f * PI * 200.0f * t), dt);
        if (i > 6000)
        {
            mid_peak = std::fmax(mid_peak, std::fabs(mid_y));
            fast_peak = std::fmax(fast_peak, std::fabs(high_y));
        }
    }
    CHECK(mid_peak > 0.8f);
    CHECK(fast_peak < 0.4f);

    // 陷波:直流通过,中心频率被压掉,远离中心频率基本不衰减
    Notch notch_dc{1000.0f, 50.0f, 5.0f};
    float notch_out = 0.0f;
    for (int i = 0; i < 3000; ++i)
    {
        notch_out = notch_dc.update(1.0f);
    }
    CHECK(near(notch_out, 1.0f, 1e-2f));

    Notch notch_center{1000.0f, 50.0f, 5.0f};
    Notch notch_off{1000.0f, 50.0f, 5.0f};
    float center_peak = 0.0f;
    float off_peak = 0.0f;
    for (int i = 0; i < 8000; ++i)
    {
        const float t = static_cast<float>(i) * dt;
        const float center_y = notch_center.update(std::sin(2.0f * PI * 50.0f * t));
        const float off_y = notch_off.update(std::sin(2.0f * PI * 5.0f * t));
        if (i > 6000)
        {
            center_peak = std::fmax(center_peak, std::fabs(center_y));
            off_peak = std::fmax(off_peak, std::fabs(off_y));
        }
    }
    CHECK(center_peak < 0.1f);
    CHECK(off_peak > 0.9f);

    // 构造时给初值:第一个样本就处在稳态,不产生启动阶跃
    Notch notch_preset{1000.0f, 50.0f, 5.0f, 2.0f};
    CHECK(near(notch_preset.update(2.0f), 2.0f, 1e-3f));

    // 低频边界(1 Hz / 1 kHz):转置结构下状态不放大,恒定输入保持 1
    Notch notch_low{1000.0f, 1.0f, 5.0f, 1.0f};
    CHECK(near(notch_low.update(1.0f), 1.0f, 1e-4f));
    float notch_low_output = 0.0f;
    for (int i = 0; i < 3000; ++i)
    {
        notch_low_output = notch_low.update(1.0f);
    }
    // 1 Hz、Q=5 的建立时间约 5 s,3 s 内允许小量偏差,但不能跳到 0.75 / 1.25
    CHECK(near(notch_low_output, 1.0f, 0.01f));

    // 采样率变化必须走显式配置,直流增益仍为 1
    Notch notch_rate{1000.0f, 50.0f, 5.0f};
    for (int i = 0; i < 1000; ++i)
    {
        notch_rate.update(1.0f);
    }
    notch_rate.set_sample_rate(500.0f);
    CHECK(near(notch_rate.update(1.0f), 1.0f, 0.02f));

    // 大直流基线上的小阶跃必须正常衰减,不能被浮点抵消吃掉
    FirstOrderHighPass large_baseline{1.0f, 1'000'000.0f};
    float large_output = 0.0f;
    for (int i = 0; i < 1000; ++i)
    {
        large_output = large_baseline.update(1'000'001.0f, 0.001f);
    }
    // alpha = exp(-2*pi*1*0.001),1000 拍后约 exp(-6.283) = 0.00187
    CHECK(near(large_output, std::exp(-2.0f * PI * 1.0f * 0.001f * 1000.0f), 1e-3f));

    // 非有限输入直通且不改状态
    const float notch_held = notch_out;
    CHECK(std::isnan(notch_dc.update(std::nanf(""))));
    CHECK(near(notch_dc.update(1.0f), notch_held, 1e-3f));

    // ---------- 二阶巴特沃斯与切比雪夫 ----------

    // 巴特沃斯低通:直流增益为 1
    ButterworthLowPass butter_low{1000.0f, 10.0f};
    float butter_output = 0.0f;
    for (int i = 0; i < 3000; ++i)
    {
        butter_output = butter_low.update(1.0f);
    }
    CHECK(near(butter_output, 1.0f, 1e-3f));

    // 截止频率处幅度约 0.707
    ButterworthLowPass butter_sine{1000.0f, 10.0f};
    float butter_maximum = -1.0e9f;
    float butter_minimum = 1.0e9f;
    for (int i = 0; i < 4000; ++i)
    {
        const float t = static_cast<float>(i) * dt;
        const float value = butter_sine.update(std::sin(2.0f * PI * 10.0f * t));
        if (i > 3000)
        {
            butter_maximum = std::fmax(butter_maximum, value);
            butter_minimum = std::fmin(butter_minimum, value);
        }
    }
    CHECK(near(0.5f * (butter_maximum - butter_minimum), 0.707f, 0.03f));

    // 巴特沃斯高通:直流被阻断
    ButterworthHighPass butter_high{1000.0f, 10.0f};
    for (int i = 0; i < 3000; ++i)
    {
        butter_output = butter_high.update(1.0f);
    }
    CHECK(near(butter_output, 0.0f, 1e-3f));

    // 高通在截止频率处幅度也约 0.707
    ButterworthHighPass butter_high_sine{1000.0f, 10.0f};
    float high_maximum = -1.0e9f;
    float high_minimum = 1.0e9f;
    for (int i = 0; i < 4000; ++i)
    {
        const float t = static_cast<float>(i) * dt;
        const float value = butter_high_sine.update(std::sin(2.0f * PI * 10.0f * t));
        if (i > 3000)
        {
            high_maximum = std::fmax(high_maximum, value);
            high_minimum = std::fmin(high_minimum, value);
        }
    }
    CHECK(near(0.5f * (high_maximum - high_minimum), 0.707f, 0.03f));

    // 切比雪夫低通:直流增益为 1,高频明显衰减
    ChebyshevLowPass chebyshev_dc{1000.0f, 10.0f, 0.5f};
    float chebyshev_output = 0.0f;
    for (int i = 0; i < 3000; ++i)
    {
        chebyshev_output = chebyshev_dc.update(1.0f);
    }
    CHECK(near(chebyshev_output, 1.0f, 1e-2f));

    ChebyshevLowPass chebyshev_high{1000.0f, 10.0f, 0.5f};
    float chebyshev_high_peak = 0.0f;
    for (int i = 0; i < 4000; ++i)
    {
        const float t = static_cast<float>(i) * dt;
        const float value = chebyshev_high.update(std::sin(2.0f * PI * 100.0f * t));
        if (i > 3000)
        {
            chebyshev_high_peak = std::fmax(chebyshev_high_peak, std::fabs(value));
        }
    }
    CHECK(chebyshev_high_peak < 0.1f);

    // 二阶带通:中心频率增益接近 1,两侧明显衰减
    // 峰值频率是两个边界预畸变后的几何中点,不是 Hz 上的几何中点
    const float band_center_hz =
        std::atan(std::sqrt(std::tan(PI * 0.01f) * std::tan(PI * 0.1f))) * 1000.0f / PI;
    SecondOrderBandPass band2_center{1000.0f, 10.0f, 100.0f};
    float band2_center_peak = 0.0f;
    for (int i = 0; i < 4000; ++i)
    {
        const float t = static_cast<float>(i) * dt;
        const float value =
            band2_center.update(std::sin(2.0f * PI * band_center_hz * t));
        if (i > 3000)
        {
            band2_center_peak = std::fmax(band2_center_peak, std::fabs(value));
        }
    }
    CHECK(near(band2_center_peak, 1.0f, 0.03f));

    // 两个边界就是 -3 dB 点,不能只是名义上的“通带边界”
    SecondOrderBandPass band2_edge_low{1000.0f, 200.0f, 400.0f};
    SecondOrderBandPass band2_edge_high{1000.0f, 200.0f, 400.0f};
    float band2_edge_low_peak = 0.0f;
    float band2_edge_high_peak = 0.0f;
    for (int i = 0; i < 4000; ++i)
    {
        const float t = static_cast<float>(i) * dt;
        if (i > 3000)
        {
            band2_edge_low_peak = std::fmax(
                band2_edge_low_peak, std::fabs(band2_edge_low.update(
                                         std::sin(2.0f * PI * 200.0f * t))));
            band2_edge_high_peak = std::fmax(
                band2_edge_high_peak, std::fabs(band2_edge_high.update(
                                          std::sin(2.0f * PI * 400.0f * t))));
        }
        else
        {
            band2_edge_low.update(std::sin(2.0f * PI * 200.0f * t));
            band2_edge_high.update(std::sin(2.0f * PI * 400.0f * t));
        }
    }
    CHECK(near(band2_edge_low_peak, 0.707f, 0.03f));
    CHECK(near(band2_edge_high_peak, 0.707f, 0.03f));

    SecondOrderBandPass band2_low{1000.0f, 10.0f, 100.0f};
    float band2_low_peak = 0.0f;
    for (int i = 0; i < 4000; ++i)
    {
        const float t = static_cast<float>(i) * dt;
        const float value = band2_low.update(std::sin(2.0f * PI * 1.0f * t));
        if (i > 3000)
        {
            band2_low_peak = std::fmax(band2_low_peak, std::fabs(value));
        }
    }
    CHECK(band2_low_peak < 0.2f);

    SecondOrderBandPass band2_high{1000.0f, 10.0f, 100.0f};
    float band2_high_peak = 0.0f;
    for (int i = 0; i < 4000; ++i)
    {
        const float t = static_cast<float>(i) * dt;
        const float value = band2_high.update(std::sin(2.0f * PI * 300.0f * t));
        if (i > 3000)
        {
            band2_high_peak = std::fmax(band2_high_peak, std::fabs(value));
        }
    }
    // 上边界之外 3 倍频程附近仍有单节二阶的滚降尾巴,300 Hz 约 -13.6 dB
    CHECK(band2_high_peak < 0.25f);

    // 非有限输入直通
    CHECK(std::isnan(butter_low.update(std::numeric_limits<float>::quiet_NaN())));
    CHECK(std::isnan(butter_high.update(std::numeric_limits<float>::quiet_NaN())));

    // 接近奈奎斯特但极点仍在单位圆内:直流增益不能崩掉
    ButterworthLowPass near_nyquist{1000.0f, 490.0f};
    float near_nyquist_output = 0.0f;
    for (int i = 0; i < 200; ++i)
    {
        near_nyquist_output = near_nyquist.update(1.0f);
    }
    CHECK(near(near_nyquist_output, 1.0f, 1e-2f));

    // 低频直流增益:转置结构的状态是输出量级,1 Hz 下不能出现明显偏差
    ButterworthLowPass butter_low_dc{1000.0f, 1.0f, 1.0f};
    float butter_low_dc_output = 1.0f;
    for (int i = 0; i < 10000; ++i)
    {
        butter_low_dc_output = butter_low_dc.update(1.0f);
    }
    CHECK(near(butter_low_dc_output, 1.0f, 1e-3f));

    ChebyshevLowPass chebyshev_low_dc{1000.0f, 1.0f, 0.5f, 1.0f};
    float chebyshev_low_dc_output = 1.0f;
    for (int i = 0; i < 10000; ++i)
    {
        chebyshev_low_dc_output = chebyshev_low_dc.update(1.0f);
    }
    CHECK(near(chebyshev_low_dc_output, 1.0f, 1e-2f));

    // 低频高通:恒定输入的稳态残差必须衰减到 0
    ButterworthHighPass butter_high_dc{1000.0f, 1.0f};
    float butter_high_dc_output = 0.0f;
    for (int i = 0; i < 10000; ++i)
    {
        butter_high_dc_output = butter_high_dc.update(1.0f);
    }
    CHECK(std::fabs(butter_high_dc_output) < 1e-3f);

    // 非零基线:3.5 的基线上不能残留直流。
    // 最低支持频率比(fc/fs = 1e-3)下,近单位圆极点会把 float 舍入累积成小的固定偏置,
    // 约 4e-4 倍基线;远离这个下限时残差迅速减小(10 Hz / 1 kHz 约 1e-6)。
    ButterworthHighPass butter_high_baseline{1000.0f, 1.0f};
    float butter_high_baseline_output = 0.0f;
    for (int i = 0; i < 10000; ++i)
    {
        butter_high_baseline_output = butter_high_baseline.update(3.5f);
    }
    CHECK(std::fabs(butter_high_baseline_output) < 1e-3f * 3.5f);

    // 二阶带通的直流残差
    SecondOrderBandPass band2_dc{1000.0f, 10.0f, 100.0f};
    float band2_dc_output = 0.0f;
    for (int i = 0; i < 10000; ++i)
    {
        band2_dc_output = band2_dc.update(1.0f);
    }
    CHECK(std::fabs(band2_dc_output) < 1e-3f);

    // 显式重配不能跳变:恒定输入到稳态后改采样率,输出应保持在同一稳态附近
    ButterworthLowPass butter_reconfig{1000.0f, 10.0f};
    for (int i = 0; i < 3000; ++i)
    {
        butter_reconfig.update(1.0f);
    }
    const float before = butter_reconfig.update(1.0f);
    butter_reconfig.set_sample_rate(500.0f);
    CHECK(near(butter_reconfig.update(1.0f), before, 1e-3f));

    SecondOrderBandPass band2_reconfig{1000.0f, 10.0f, 100.0f};
    for (int i = 0; i < 3000; ++i)
    {
        band2_reconfig.update(0.0f);
    }
    band2_reconfig.set_parameters(1000.0f, 20.0f, 200.0f);
    CHECK(near(band2_reconfig.update(0.0f), 0.0f, 1e-4f));
}

// ---------- PID ----------

void test_pid()
{
    PID rejected_dt{1.0f, 1.0f, 0.0f, -1.0f, 1.0f};
    CHECK(std::isnan(rejected_dt.update(0.0f, 0.0f, std::numeric_limits<float>::infinity())));
    CHECK(near(rejected_dt.update(0.1f, 0.0f, 0.01f), 0.101f));

    const float dt = 0.001f;

    // 只有 P
    PID p_only{2.0f, 0.0f, 0.0f, -100.0f, 100.0f};
    CHECK(near(p_only.update(10.0f, 8.0f, dt), 4.0f));

    // 输出限幅
    PID p_limit{10.0f, 0.0f, 0.0f, -5.0f, 5.0f};
    CHECK(near(p_limit.update(10.0f, 0.0f, dt), 5.0f));

    // 积分限幅 + 饱和停止:输出停在限幅,积分不再增长
    PID integral{0.0f, 1.0f, 0.0f, -5.0f, 5.0f};
    for (int i = 0; i < 100; ++i)
    {
        integral.update(10.0f, 0.0f, 0.1f);
    }
    CHECK(near(integral.update(10.0f, 0.0f, 0.1f), 5.0f));
    // 误差反向后立刻离开限幅
    CHECK(integral.update(0.0f, 10.0f, 0.1f) < 5.0f);

    // 积分限幅可以单独收紧
    PID tight{0.0f, 1.0f, 0.0f, -100.0f, 100.0f};
    tight.set_integral_limit(-0.5f, 0.5f);
    for (int i = 0; i < 100; ++i)
    {
        tight.update(10.0f, 0.0f, 0.1f);
    }
    CHECK(near(tight.update(10.0f, 0.0f, 0.1f), 0.5f));

    // 微分先行:目标值阶跃不产生微分冲击
    PID d_target{0.0f, 0.0f, 1.0f, -5000.0f, 5000.0f};
    CHECK(near(d_target.update(0.0f, 0.0f, dt), 0.0f));
    CHECK(near(d_target.update(10.0f, 0.0f, dt), 0.0f));

    // 默认不滤波:测量值跳变得到完整的 -kd*delta/dt
    PID d_measure{0.0f, 0.0f, 1.0f, -5000.0f, 5000.0f};
    CHECK(near(d_measure.update(0.0f, 0.0f, dt), 0.0f));
    CHECK(near(d_measure.update(0.0f, 1.0f, dt), -1000.0f, 1.0f));

    // 打开微分滤波后,同一脉冲被明显削弱
    PID d_filtered{0.0f, 0.0f, 1.0f, -5000.0f, 5000.0f};
    d_filtered.update(0.0f, 0.0f, dt);
    d_filtered.set_derivative_filter(1.0f);
    CHECK(d_filtered.update(0.0f, 1.0f, dt) > -100.0f);

    // reset 清积分和微分历史
    PID reset_pid{1.0f, 1.0f, 1.0f, -100.0f, 100.0f};
    for (int i = 0; i < 100; ++i)
    {
        reset_pid.update(10.0f, 0.0f, 0.1f);
    }
    reset_pid.reset();
    CHECK(near(reset_pid.update(0.0f, 0.0f, dt), 0.0f));

    // 非有限输入返回 NaN,不改变状态
    CHECK(std::isnan(reset_pid.update(std::nanf(""), 0.0f, dt)));
    CHECK(near(reset_pid.update(0.0f, 0.0f, dt), 0.0f));
}

// ---------- 限变化率 ----------

void test_rate_limiter()
{
    const float dt = 0.1f;

    // 每拍最多变化 max_rate * dt
    RateLimiter limiter{2.0f};
    CHECK(near(limiter.update(10.0f, dt), 0.2f));
    CHECK(near(limiter.update(10.0f, dt), 0.4f));
    CHECK(near(limiter.update(-10.0f, dt), 0.2f));

    // 目标落在一步之内时直接到位
    RateLimiter snap{2.0f, 1.0f};
    CHECK(near(snap.update(1.05f, dt), 1.05f));

    // 到达目标后保持不动
    RateLimiter settle{10.0f, 0.0f};
    for (int i = 0; i < 100; ++i)
    {
        settle.update(1.0f, dt);
    }
    CHECK(near(settle.update(1.0f, dt), 1.0f));

    // 复位后从新值继续
    settle.reset(5.0f);
    CHECK(near(settle.update(0.0f, dt), 4.0f));

    // 修改速率后立即生效
    settle.set_max_rate(1.0f);
    CHECK(near(settle.max_rate(), 1.0f));
    CHECK(near(settle.update(0.0f, dt), 3.9f));

    // 非有限目标、非有限 dt、非正 dt 都返回 NaN 且不改状态
    const float held = settle.value();
    CHECK(std::isnan(settle.update(std::nanf(""), dt)));
    CHECK(near(settle.value(), held));
    CHECK(std::isnan(settle.update(0.0f, std::numeric_limits<float>::infinity())));
    CHECK(near(settle.value(), held));
    CHECK(std::isnan(settle.update(0.0f, 0.0f)));
    CHECK(near(settle.value(), held));
    CHECK(std::isnan(settle.update(0.0f, -dt)));
    CHECK(near(settle.value(), held));
}

// ---------- 分段恒 jerk ----------

void test_piecewise_trajectory()
{
    // 10 个单位、vmax=2、amax=1:加速 2 s、匀速 3 s、减速 2 s
    PiecewiseTrajectory<3> trajectory;
    CHECK(!trajectory.is_valid());

    trajectory.reset(MotionState{0.0f, 0.0f, 0.0f});
    CHECK(trajectory.is_valid());
    CHECK(trajectory.append(2.0f, 1.0f, 0.0f));
    CHECK(trajectory.append(3.0f, 0.0f, 0.0f));
    CHECK(trajectory.append(2.0f, -1.0f, 0.0f));
    CHECK_EQ(trajectory.segment_count(), 3U);
    CHECK(near(trajectory.duration(), 7.0f));

    // 加速段中点
    MotionSample sample = trajectory.sample(1.0f);
    CHECK(near(sample.state.position, 0.5f));
    CHECK(near(sample.state.velocity, 1.0f));
    CHECK(near(sample.state.acceleration, 1.0f));
    CHECK(near(sample.jerk, 0.0f));

    // 阶段边界取右侧段:位置和速度连续,加速度换成右段
    sample = trajectory.sample(2.0f);
    CHECK(near(sample.state.position, 2.0f));
    CHECK(near(sample.state.velocity, 2.0f));
    CHECK(near(sample.state.acceleration, 0.0f));

    // 匀速段与减速段中点(减速段从 t=5 开始)
    sample = trajectory.sample(4.5f);
    CHECK(near(sample.state.position, 7.0f));
    CHECK(near(sample.state.velocity, 2.0f));
    sample = trajectory.sample(6.0f);
    CHECK(near(sample.state.position, 9.5f));
    CHECK(near(sample.state.velocity, 1.0f));
    CHECK(near(sample.state.acceleration, -1.0f));

    // 终点取末段解析值;静止到静止的轨迹类会在终点把加速度和速度归零
    sample = trajectory.sample(7.0f);
    CHECK(near(sample.state.position, 10.0f));
    CHECK(near(sample.state.velocity, 0.0f));
    CHECK(near(sample.state.acceleration, -1.0f));
    CHECK(near(sample.jerk, 0.0f));
    sample = trajectory.sample(100.0f);
    CHECK(near(sample.state.position, 10.0f));
    CHECK(near(trajectory.end_state().position, 10.0f));

    // 负时间返回起点,非有限时间返回 NaN
    sample = trajectory.sample(-1.0f);
    CHECK(near(sample.state.position, 0.0f));
    CHECK(near(sample.state.velocity, 0.0f));
    CHECK(std::isnan(trajectory.sample(std::nanf("")).state.position));

    // 零时长段被跳过,非有限参数被拒绝且不修改
    PiecewiseTrajectory<3> sparse;
    sparse.reset(MotionState{0.0f, 0.0f, 0.0f});
    CHECK(sparse.append(0.0f, 1.0f, 0.0f));
    CHECK_EQ(sparse.segment_count(), 0U);
    CHECK(sparse.append(1.0f, 1.0f, 0.0f));
    CHECK(!sparse.append(-1.0f, 0.0f, 0.0f));
    CHECK(!sparse.append(std::nanf(""), 0.0f, 0.0f));
    CHECK(!sparse.append(1.0f, std::nanf(""), 0.0f));
    CHECK(!sparse.append(1.0f, 0.0f, std::numeric_limits<float>::infinity()));
    CHECK_EQ(sparse.segment_count(), 1U);
    CHECK(sparse.append(1.0f, 0.0f, 0.0f));
    CHECK(sparse.append(1.0f, 0.0f, 0.0f));
    CHECK(!sparse.append(1.0f, 0.0f, 0.0f));    // 第 4 段超出容量 3
    CHECK_EQ(sparse.segment_count(), 3U);

    // 零段轨迹是有效的保持轨迹
    PiecewiseTrajectory<3> hold;
    hold.reset(MotionState{3.0f, 0.0f, 0.0f});
    CHECK(hold.is_valid());
    CHECK(near(hold.duration(), 0.0f));
    sample = hold.sample(5.0f);
    CHECK(near(sample.state.position, 3.0f));
    CHECK(near(hold.end_state().position, 3.0f));
}

// ---------- 梯形 ----------

void test_trapezoidal()
{
    const KinematicLimits limits{2.0f, 1.0f};

    // 10 个单位:加速 2 s、匀速 3 s、减速 2 s
    TrapezoidalTrajectory trajectory;
    CHECK(!trajectory.is_valid());
    CHECK(TrapezoidalTrajectory::plan(0.0f, 10.0f, limits, trajectory) == PlanStatus::Ok);
    CHECK(trajectory.is_valid());
    CHECK(near(trajectory.duration(), 7.0f, 1e-4f));

    MotionSample sample = trajectory.sample(1.0f);
    CHECK(near(sample.state.position, 0.5f));
    CHECK(near(sample.state.velocity, 1.0f));
    CHECK(near(sample.state.acceleration, 1.0f));
    sample = trajectory.sample(2.0f);    // 匀速段起点
    CHECK(near(sample.state.position, 2.0f));
    CHECK(near(sample.state.velocity, 2.0f));
    CHECK(near(sample.state.acceleration, 0.0f));
    sample = trajectory.sample(3.5f);
    CHECK(near(sample.state.position, 5.0f));
    sample = trajectory.sample(5.0f);    // 减速段起点
    CHECK(near(sample.state.position, 8.0f));
    CHECK(near(sample.state.velocity, 2.0f));
    CHECK(near(sample.state.acceleration, -1.0f));
    sample = trajectory.sample(6.0f);
    CHECK(near(sample.state.position, 9.5f));
    CHECK(near(sample.state.velocity, 1.0f));

    // 终端保持:速度和加速度都归零,不继续输出末段加速度
    sample = trajectory.sample(7.0f);
    CHECK(near(sample.state.position, 10.0f));
    CHECK(near(sample.state.velocity, 0.0f));
    CHECK(near(sample.state.acceleration, 0.0f));
    sample = trajectory.sample(100.0f);
    CHECK(near(sample.state.position, 10.0f));
    CHECK(near(trajectory.end_state().position, 10.0f));
    CHECK(near(trajectory.end_state().velocity, 0.0f));

    // 反方向
    CHECK(TrapezoidalTrajectory::plan(0.0f, -10.0f, limits, trajectory) == PlanStatus::Ok);
    CHECK(near(trajectory.sample(1.0f).state.position, -0.5f));
    CHECK(near(trajectory.sample(7.0f).state.position, -10.0f));

    // 短距离退化为三角形:峰值速度 sqrt(A*L) = 1
    CHECK(TrapezoidalTrajectory::plan(0.0f, 1.0f, limits, trajectory) == PlanStatus::Ok);
    CHECK(near(trajectory.duration(), 2.0f, 1e-4f));
    CHECK(near(trajectory.sample(1.0f).state.velocity, 1.0f));

    // 零距离是有效的保持轨迹
    CHECK(TrapezoidalTrajectory::plan(3.0f, 3.0f, limits, trajectory) == PlanStatus::Ok);
    CHECK(near(trajectory.duration(), 0.0f));
    CHECK(near(trajectory.sample(10.0f).state.position, 3.0f));
    CHECK(near(trajectory.sample(10.0f).state.velocity, 0.0f));

    // 非零初速度同向:已在上限,直接匀速再减速
    CHECK(TrapezoidalTrajectory::plan(MotionState{0.0f, 2.0f, 0.0f}, 10.0f, limits,
                                      trajectory) == PlanStatus::Ok);
    CHECK(near(trajectory.duration(), 6.0f, 1e-4f));
    CHECK(near(trajectory.sample(2.0f).state.position, 4.0f));
    CHECK(near(trajectory.sample(6.0f).state.position, 10.0f));
    CHECK(near(trajectory.end_state().velocity, 0.0f));

    // 非零初速度且峰值不到上限:加速后立即减速
    CHECK(TrapezoidalTrajectory::plan(MotionState{0.0f, 1.0f, 0.0f}, 1.5f, limits,
                                      trajectory) == PlanStatus::Ok);
    CHECK(near(trajectory.sample(trajectory.duration()).state.position, 1.5f, 1e-4f));
    CHECK(near(trajectory.end_state().velocity, 0.0f));

    // 刹车距离超过剩余位移:不可行
    CHECK(TrapezoidalTrajectory::plan(MotionState{0.0f, 5.0f, 0.0f}, 2.0f, limits,
                                      trajectory) == PlanStatus::Infeasible);

    // 目标在身后:先冲出去刹停再折返,最终停在目标
    CHECK(TrapezoidalTrajectory::plan(MotionState{0.0f, 5.0f, 0.0f}, -1.0f, limits,
                                      trajectory) == PlanStatus::Ok);
    CHECK(near(trajectory.end_state().position, -1.0f, 1e-4f));
    CHECK(near(trajectory.end_state().velocity, 0.0f));
    CHECK(trajectory.sample(0.5f * trajectory.duration()).state.position > 0.0f);

    // 刹停:2 s 后停在 x+2
    CHECK(TrapezoidalTrajectory::plan_stop(MotionState{3.0f, 2.0f, 0.0f}, limits,
                                           trajectory) == PlanStatus::Ok);
    CHECK(near(trajectory.duration(), 2.0f, 1e-4f));
    CHECK(near(trajectory.end_state().position, 5.0f, 1e-4f));
    CHECK(near(trajectory.end_state().velocity, 0.0f));

    // 静止时刹停是零时长保持
    CHECK(TrapezoidalTrajectory::plan_stop(MotionState{3.0f, 0.0f, 0.0f}, limits,
                                           trajectory) == PlanStatus::Ok);
    CHECK(near(trajectory.duration(), 0.0f));
    CHECK(near(trajectory.end_state().position, 3.0f));

    // 非法参数
    CHECK(TrapezoidalTrajectory::plan(0.0f, 1.0f, KinematicLimits{0.0f, 1.0f},
                                      trajectory) == PlanStatus::InvalidArgument);
    CHECK(TrapezoidalTrajectory::plan(0.0f, 1.0f, KinematicLimits{2.0f, -1.0f},
                                      trajectory) == PlanStatus::InvalidArgument);
    CHECK(TrapezoidalTrajectory::plan(0.0f, std::nanf(""), limits,
                                      trajectory) == PlanStatus::InvalidArgument);
    CHECK(TrapezoidalTrajectory::plan(MotionState{0.0f, std::nanf(""), 0.0f}, 1.0f, limits,
                                      trajectory) == PlanStatus::InvalidArgument);
    CHECK(TrapezoidalTrajectory::plan_stop(MotionState{std::nanf(""), 0.0f, 0.0f}, limits,
                                           trajectory) == PlanStatus::InvalidArgument);

    // 失败不破坏已有轨迹
    CHECK(TrapezoidalTrajectory::plan(0.0f, 4.0f, limits, trajectory) == PlanStatus::Ok);
    const float held_duration = trajectory.duration();
    CHECK(TrapezoidalTrajectory::plan(MotionState{0.0f, 5.0f, 0.0f}, 2.0f, limits,
                                      trajectory) == PlanStatus::Infeasible);
    CHECK(near(trajectory.duration(), held_duration));
    CHECK(near(trajectory.end_state().position, 4.0f));
}

// ---------- 轨迹播放 ----------

void test_trajectory_runner()
{
    const KinematicLimits limits{2.0f, 1.0f};
    TrapezoidalTrajectory trajectory;
    CHECK(TrapezoidalTrajectory::plan(0.0f, 2.0f, limits, trajectory) == PlanStatus::Ok);

    TrajectoryRunner<TrapezoidalTrajectory> runner;
    CHECK(runner.state() == RunnerState::Idle);
    MotionSample sample{};
    CHECK(runner.advance(0.01f, sample) == PlanStatus::InvalidArgument);

    // 无效轨迹不能安装,原状态不变
    CHECK(runner.start(TrapezoidalTrajectory{}) == PlanStatus::InvalidArgument);
    CHECK(runner.state() == RunnerState::Idle);

    PlanStatus status = runner.start(trajectory);
    CHECK(status == PlanStatus::Ok);
    CHECK(runner.state() == RunnerState::Running);
    CHECK(near(runner.elapsed(), 0.0f));

    for (int i = 0; i < 400; ++i)
    {
        status = runner.advance(0.01f, sample);
    }
    CHECK(status == PlanStatus::Ok);
    CHECK(runner.is_finished());
    CHECK(runner.state() == RunnerState::Finished);
    CHECK(near(runner.current().state.position, 2.0f, 1e-4f));
    CHECK(near(runner.current().state.velocity, 0.0f));
    CHECK(near(runner.elapsed(), trajectory.duration()));

    // 完成后继续推进只保持终点
    CHECK(runner.advance(1.0f, sample) == PlanStatus::Ok);
    CHECK(near(sample.state.position, 2.0f));
    CHECK(near(sample.state.velocity, 0.0f));

    // 非法 dt 被拒绝
    CHECK(runner.advance(std::nanf(""), sample) == PlanStatus::InvalidArgument);
    CHECK(runner.advance(-0.01f, sample) == PlanStatus::InvalidArgument);
}

// ---------- 在线重规划 ----------

void test_online_planner()
{
    OnlinePlannerParams params;
    params.limits = KinematicLimits{2.0f, 1.0f};
    OnlinePlanner planner{params};
    MotionSample sample{};

    // 未设目标时保持锚定状态
    CHECK(planner.reset(MotionState{0.0f, 0.0f, 0.0f}) == PlanStatus::Ok);
    CHECK(planner.is_finished());
    CHECK(planner.update(0.01f, sample) == PlanStatus::Ok);
    CHECK(near(sample.state.position, 0.0f));
    CHECK(near(sample.state.velocity, 0.0f));

    // 10 个单位:加速 2 s、匀速 3 s、减速 2 s
    CHECK(planner.set_target(10.0f) == PlanStatus::Ok);
    CHECK(!planner.is_finished());
    PlanStatus status = PlanStatus::Ok;
    for (int i = 0; i < 800; ++i)
    {
        status = planner.update(0.01f, sample);
    }
    CHECK(status == PlanStatus::Ok);
    CHECK(planner.is_finished());
    CHECK(near(planner.current().state.position, 10.0f, 1e-4f));
    CHECK(near(planner.current().state.velocity, 0.0f));

    // 完成后换目标,从静止状态重建
    CHECK(planner.set_target(5.0f) == PlanStatus::Ok);
    for (int i = 0; i < 600; ++i)
    {
        status = planner.update(0.01f, sample);
    }
    CHECK(status == PlanStatus::Ok);
    CHECK(planner.is_finished());
    CHECK(near(planner.current().state.position, 5.0f, 1e-4f));

    // 容差内的目标抖动不触发重建
    CHECK(planner.set_target(5.00005f) == PlanStatus::Ok);
    CHECK(planner.is_finished());

    // 运动中目标移到身后:先刹停再折返
    OnlinePlanner reversal{params};
    CHECK(reversal.reset(MotionState{0.0f, 0.0f, 0.0f}) == PlanStatus::Ok);
    CHECK(reversal.set_target(10.0f) == PlanStatus::Ok);
    for (int i = 0; i < 200; ++i)
    {
        reversal.update(0.01f, sample);
    }
    CHECK(near(reversal.current().state.position, 2.0f, 0.05f));
    CHECK(near(reversal.current().state.velocity, 2.0f, 0.05f));
    CHECK(reversal.set_target(-2.0f) == PlanStatus::Ok);
    for (int i = 0; i < 1000; ++i)
    {
        status = reversal.update(0.01f, sample);
    }
    CHECK(status == PlanStatus::Ok);
    CHECK(reversal.is_finished());
    CHECK(near(reversal.current().state.position, -2.0f, 1e-3f));
    CHECK(near(reversal.current().state.velocity, 0.0f));

    // 速度过大且目标太近:direct_or_stop 先刹停再折返
    OnlinePlanner stopper{params};
    CHECK(stopper.reset(MotionState{0.0f, 5.0f, 0.0f}) == PlanStatus::Ok);
    CHECK(stopper.set_target(2.0f) == PlanStatus::Ok);
    for (int i = 0; i < 1500; ++i)
    {
        status = stopper.update(0.01f, sample);
    }
    CHECK(status == PlanStatus::Ok);
    CHECK(stopper.is_finished());
    CHECK(near(stopper.current().state.position, 2.0f, 1e-3f));

    // 新目标不可达时，控制周期继续执行已接受的轨迹。
    OnlinePlannerParams direct_params;
    direct_params.limits = KinematicLimits{2.0f, 1.0f};
    direct_params.policy = ReplanPolicy::DirectOnly;
    OnlinePlanner direct{direct_params};
    CHECK(direct.set_target(2.0f) == PlanStatus::Ok);
    CHECK(direct.update(0.8f, sample) == PlanStatus::Ok);
    CHECK(near(sample.state.position, 0.32f));
    CHECK(direct.set_target(0.42f) == PlanStatus::Infeasible);
    CHECK(!direct.is_finished());
    CHECK(direct.update(0.01f, sample) == PlanStatus::Ok);
    CHECK(near(sample.state.position, 0.32805f));
    CHECK(near(sample.state.velocity, 0.81f));

    // 非法输入
    CHECK(planner.reset(MotionState{std::nanf(""), 0.0f, 0.0f}) ==
          PlanStatus::InvalidArgument);
    CHECK(planner.set_target(std::nanf("")) == PlanStatus::InvalidArgument);
    CHECK(planner.update(std::nanf(""), sample) == PlanStatus::InvalidArgument);
    CHECK(planner.update(-0.01f, sample) == PlanStatus::InvalidArgument);
}

// ---------- S 曲线 ----------

void test_s_curve()
{
    static_assert(SCurveTrajectory::HAS_BOUNDED_JERK);
    const JerkLimits limits{2.0f, 1.0f, 4.0f};

    // 10 个单位:vmax=2、amax=1、jerk=4
    // tj=0.25、ta=1.75、tv=2.75,总时长 7.25
    SCurveTrajectory trajectory;
    CHECK(!trajectory.is_valid());
    CHECK(SCurveTrajectory::plan(0.0f, 10.0f, limits, trajectory) == PlanStatus::Ok);
    CHECK(trajectory.is_valid());
    CHECK(near(trajectory.duration(), 7.25f, 1e-3f));

    // 第一段 jerk 内
    MotionSample sample = trajectory.sample(0.125f);
    CHECK(near(sample.state.acceleration, 0.5f, 1e-4f));
    CHECK(near(sample.state.velocity, 0.03125f, 1e-5f));
    CHECK(near(sample.state.position, 0.001302f, 1e-6f));
    CHECK(near(sample.jerk, 4.0f));

    // 加速段末端:加速度达到上限,速度 J·tj²/2
    sample = trajectory.sample(0.25f);
    CHECK(near(sample.state.acceleration, 1.0f, 1e-4f));
    CHECK(near(sample.state.velocity, 0.125f, 1e-4f));
    CHECK(near(sample.state.position, 0.0104167f, 1e-5f));

    // 匀速段中点:速度上限,加速度为零
    sample = trajectory.sample(0.5f * trajectory.duration());
    CHECK(near(sample.state.position, 5.0f, 1e-3f));
    CHECK(near(sample.state.velocity, 2.0f, 1e-3f));
    CHECK(near(sample.state.acceleration, 0.0f, 1e-4f));

    // 终点及保持
    sample = trajectory.sample(trajectory.duration());
    CHECK(near(sample.state.position, 10.0f, 1e-3f));
    CHECK(near(sample.state.velocity, 0.0f, 1e-4f));
    CHECK(near(sample.state.acceleration, 0.0f, 1e-4f));
    sample = trajectory.sample(100.0f);
    CHECK(near(sample.state.position, 10.0f));

    // 反方向
    CHECK(SCurveTrajectory::plan(0.0f, -10.0f, limits, trajectory) == PlanStatus::Ok);
    CHECK(near(trajectory.end_state().position, -10.0f, 1e-3f));

    // 短行程,没有匀速段:tj=0.25、ta≈0.6328
    CHECK(SCurveTrajectory::plan(0.0f, 1.0f, limits, trajectory) == PlanStatus::Ok);
    CHECK(near(trajectory.duration(), 2.2656f, 1e-3f));
    sample = trajectory.sample(0.5f * trajectory.duration());
    CHECK(near(sample.state.velocity, 0.8828f, 1e-3f));
    CHECK(near(trajectory.end_state().position, 1.0f, 1e-3f));

    // 极短行程,加速度上限不起作用:tj = cbrt(L/(2J))
    CHECK(SCurveTrajectory::plan(0.0f, 0.01f, limits, trajectory) == PlanStatus::Ok);
    CHECK(near(trajectory.duration(), 0.4309f, 1e-3f));
    CHECK(near(trajectory.end_state().position, 0.01f, 1e-5f));

    // 零距离是有效保持
    CHECK(SCurveTrajectory::plan(3.0f, 3.0f, limits, trajectory) == PlanStatus::Ok);
    CHECK(near(trajectory.duration(), 0.0f));
    CHECK(near(trajectory.end_state().position, 3.0f));

    // 刹停:v=2、a=0,对称减速,位移 v·T/2 = 2.25
    CHECK(SCurveTrajectory::plan_stop(MotionState{0.0f, 2.0f, 0.0f}, limits,
                                      trajectory) == PlanStatus::Ok);
    CHECK(near(trajectory.duration(), 2.25f, 1e-3f));
    CHECK(near(trajectory.end_state().position, 2.25f, 1e-4f));
    CHECK(near(trajectory.end_state().velocity, 0.0f, 1e-4f));
    CHECK(near(trajectory.end_state().acceleration, 0.0f, 1e-4f));

    // 加速度无法瞬间归零，初速在上限且仍加速时，无可行解。
    CHECK(SCurveTrajectory::plan_stop(MotionState{0.0f, 2.0f, 1.0f}, limits,
                                      trajectory) == PlanStatus::Infeasible);
    CHECK(SCurveTrajectory::plan_stop(MotionState{0.0f, 2.0f, 1.0f}, {2.5f, 1.0f, 4.0f},
                                      trajectory) == PlanStatus::Ok);
    CHECK(near(trajectory.end_state().velocity, 0.0f, 1e-3f));
    CHECK(near(trajectory.end_state().acceleration, 0.0f, 1e-3f));
    CHECK(trajectory.end_state().position > 2.25f);

    // 静止时刹停是零时长保持
    CHECK(SCurveTrajectory::plan_stop(MotionState{3.0f, 0.0f, 0.0f}, limits,
                                      trajectory) == PlanStatus::Ok);
    CHECK(near(trajectory.duration(), 0.0f));
    CHECK(near(trajectory.end_state().position, 3.0f));

    // 初始加速度超过上限:不可行
    CHECK(SCurveTrajectory::plan_stop(MotionState{0.0f, 1.0f, 5.0f}, limits,
                                      trajectory) == PlanStatus::Infeasible);

    // 非法参数
    CHECK(SCurveTrajectory::plan(0.0f, 1.0f, JerkLimits{0.0f, 1.0f, 1.0f},
                                 trajectory) == PlanStatus::InvalidArgument);
    CHECK(SCurveTrajectory::plan(0.0f, 1.0f, JerkLimits{1.0f, 1.0f, -1.0f},
                                 trajectory) == PlanStatus::InvalidArgument);
    CHECK(SCurveTrajectory::plan(std::nanf(""), 1.0f, limits,
                                 trajectory) == PlanStatus::InvalidArgument);
    CHECK(SCurveTrajectory::plan(0.0f, std::nanf(""), limits,
                                 trajectory) == PlanStatus::InvalidArgument);

    // 失败不破坏已有轨迹
    CHECK(SCurveTrajectory::plan(0.0f, 2.0f, limits, trajectory) == PlanStatus::Ok);
    const float held_duration = trajectory.duration();
    CHECK(SCurveTrajectory::plan(0.0f, 1.0f, JerkLimits{1.0f, 0.0f, 1.0f},
                                 trajectory) == PlanStatus::InvalidArgument);
    CHECK(near(trajectory.duration(), held_duration));
    CHECK(near(trajectory.end_state().position, 2.0f, 1e-3f));
}

// ---------- 五次多项式 ----------

void test_quintic()
{
    // 静止到静止,时长 1 s、位移 1:峰值速度 1.875,峰值加速度 10/sqrt(3)
    QuinticTrajectory trajectory;
    CHECK(!trajectory.is_valid());
    CHECK(QuinticTrajectory::plan(MotionState{0.0f, 0.0f, 0.0f}, MotionState{1.0f, 0.0f, 0.0f},
                                  1.0f, trajectory) == PlanStatus::Ok);
    CHECK(trajectory.is_valid());
    CHECK(near(trajectory.duration(), 1.0f));

    MotionSample sample = trajectory.sample(0.0f);
    CHECK(near(sample.state.position, 0.0f));
    CHECK(near(sample.state.velocity, 0.0f));
    CHECK(near(sample.state.acceleration, 0.0f));
    sample = trajectory.sample(0.5f);
    CHECK(near(sample.state.position, 0.5f));
    CHECK(near(sample.state.velocity, 1.875f, 1e-3f));
    CHECK(near(sample.state.acceleration, 0.0f, 1e-4f));
    sample = trajectory.sample(1.0f);
    CHECK(near(sample.state.position, 1.0f));
    CHECK(near(sample.state.velocity, 0.0f));
    CHECK(near(sample.state.acceleration, 0.0f));
    CHECK(near(sample.jerk, 0.0f));

    // 加速度极值出现在 tau = (1 - 1/sqrt(3)) / 2
    const float tau = 0.5f * (1.0f - 1.0f / std::sqrt(3.0f));
    CHECK(near(trajectory.sample(tau).state.acceleration, 10.0f / std::sqrt(3.0f), 1e-3f));

    // 任意边界:两端状态精确满足
    CHECK(QuinticTrajectory::plan(MotionState{0.0f, 1.0f, 2.0f},
                                  MotionState{3.0f, -1.0f, 0.5f}, 2.0f,
                                  trajectory) == PlanStatus::Ok);
    sample = trajectory.sample(0.0f);
    CHECK(near(sample.state.position, 0.0f));
    CHECK(near(sample.state.velocity, 1.0f));
    CHECK(near(sample.state.acceleration, 2.0f));
    sample = trajectory.sample(2.0f);
    CHECK(near(sample.state.position, 3.0f, 1e-4f));
    CHECK(near(sample.state.velocity, -1.0f, 1e-4f));
    CHECK(near(sample.state.acceleration, 0.5f, 1e-4f));
    CHECK(near(trajectory.end_state().position, 3.0f, 1e-4f));
    CHECK(near(trajectory.end_state().velocity, -1.0f, 1e-4f));

    // 区间外截断
    sample = trajectory.sample(-1.0f);
    CHECK(near(sample.state.position, 0.0f));
    CHECK(near(sample.state.velocity, 1.0f));
    sample = trajectory.sample(10.0f);
    CHECK(near(sample.state.position, 3.0f));
    CHECK(near(sample.jerk, 0.0f));

    // 失败不破坏已有轨迹
    const float held_duration = trajectory.duration();
    CHECK(QuinticTrajectory::plan(MotionState{0.0f, 0.0f, 0.0f}, MotionState{1.0f, 0.0f, 0.0f},
                                  0.0f, trajectory) == PlanStatus::InvalidArgument);
    CHECK(near(trajectory.duration(), held_duration));
    CHECK(QuinticTrajectory::plan(MotionState{0.0f, 0.0f, 0.0f},
                                  MotionState{std::nanf(""), 0.0f, 0.0f}, 1.0f,
                                  trajectory) == PlanStatus::InvalidArgument);
    CHECK(QuinticTrajectory::plan(MotionState{0.0f, 0.0f, 0.0f}, MotionState{1.0f, 0.0f, 0.0f},
                                  std::nanf(""), trajectory) == PlanStatus::InvalidArgument);

    // 无效轨迹采样返回 NaN
    CHECK(std::isnan(QuinticTrajectory{}.sample(0.0f).state.position));
}

// ---------- 统计 ----------

void test_statistics()
{
    FullStatistics full;
    CHECK_EQ(full.sample_count(), 0U);
    CHECK(near(full.average(), 0.0f));
    CHECK(near(full.variance(), 0.0f));

    // 单个样本:均值即样本,方差无定义
    CHECK(full.update(1.0f));
    CHECK_EQ(full.sample_count(), 1U);
    CHECK(near(full.average(), 1.0f));
    CHECK(near(full.variance(), 0.0f));

    // 1..5:均值 3,样本方差 2.5,总体方差 2
    CHECK(full.update(2.0f));
    CHECK(full.update(3.0f));
    CHECK(full.update(4.0f));
    CHECK(full.update(5.0f));
    CHECK(near(full.average(), 3.0f));
    CHECK(near(full.variance(), 2.5f));
    CHECK(near(full.population_variance(), 2.0f));
    CHECK(near(full.standard_deviation(), std::sqrt(2.5f)));
    CHECK(near(full.average_standard_error(), std::sqrt(2.5f) / std::sqrt(5.0f)));

    // 非有限样本拒绝,且不改已有状态
    const std::uint32_t kept_count = full.sample_count();
    const float kept_average = full.average();
    CHECK(!full.update(std::numeric_limits<float>::quiet_NaN()));
    CHECK(!full.update(std::numeric_limits<float>::infinity()));
    CHECK_EQ(full.sample_count(), kept_count);
    CHECK(near(full.average(), kept_average));

    full.reset();
    CHECK_EQ(full.sample_count(), 0U);
    CHECK(near(full.average(), 0.0f));

    // 指数遗忘:首样本直接作为均值
    FadeStatistics fade{1.0f};
    CHECK_EQ(fade.sample_count(), 0U);
    CHECK(near(fade.time_constant_s(), 1.0f));
    CHECK(fade.update(10.0f, 0.01f));
    CHECK_EQ(fade.sample_count(), 1U);
    CHECK(near(fade.average(), 10.0f));
    CHECK(near(fade.variance(), 0.0f));

    // 恒定输入:均值不变,方差趋零
    for (int i = 0; i < 100; ++i)
    {
        CHECK(fade.update(10.0f, 0.001f));
    }
    CHECK(near(fade.average(), 10.0f, 1e-4f));
    CHECK(fade.variance() < 1e-6f);

    // tau=1, dt=1 的阶跃:alpha = 1 - exp(-1)
    FadeStatistics step{1.0f};
    CHECK(step.update(0.0f, 1.0f));
    CHECK(step.update(10.0f, 1.0f));
    const float alpha = 1.0f - std::exp(-1.0f);
    CHECK(near(step.average(), 10.0f * alpha, 1e-4f));
    CHECK(near(step.variance(), std::exp(-1.0f) * alpha * 100.0f, 1e-3f));

    // 非有限样本拒绝
    CHECK(!step.update(std::numeric_limits<float>::quiet_NaN(), 0.01f));
    step.reset();
    CHECK_EQ(step.sample_count(), 0U);
    CHECK(near(step.average(), 0.0f));

    // full 的极值:无样本为 NaN,加入后为实际峰谷
    FullStatistics extremes;
    CHECK(std::isnan(extremes.minimum()));
    CHECK(std::isnan(extremes.maximum()));
    CHECK(std::isnan(extremes.peak_to_peak()));
    CHECK(extremes.update(3.0f));
    CHECK(extremes.update(-1.0f));
    CHECK(extremes.update(5.0f));
    CHECK(near(extremes.minimum(), -1.0f));
    CHECK(near(extremes.maximum(), 5.0f));
    CHECK(near(extremes.peak_to_peak(), 6.0f));
    extremes.reset();
    CHECK(std::isnan(extremes.minimum()));

    // 滑窗:容量 3,加入 1..4 后窗口为 [2,3,4]
    WindowStatistics<3> window;
    CHECK_EQ(window.count(), std::size_t{0});
    CHECK(!window.is_full());
    CHECK(std::isnan(window.minimum()));
    CHECK(window.update(1.0f));
    CHECK_EQ(window.count(), std::size_t{1});
    CHECK(near(window.average(), 1.0f));
    CHECK(near(window.variance(), 0.0f));
    CHECK(near(window.minimum(), 1.0f));
    CHECK(near(window.maximum(), 1.0f));

    CHECK(window.update(2.0f));
    CHECK(window.update(3.0f));
    CHECK(window.is_full());
    CHECK(near(window.average(), 2.0f));
    CHECK(near(window.variance(), 2.0f / 3.0f));

    // 加入 4,移除最老的 1
    CHECK(window.update(4.0f));
    CHECK_EQ(window.count(), std::size_t{3});
    CHECK(near(window.average(), 3.0f));
    CHECK(near(window.variance(), 2.0f / 3.0f));
    CHECK(near(window.minimum(), 2.0f));
    CHECK(near(window.maximum(), 4.0f));
    CHECK(near(window.peak_to_peak(), 2.0f));
    CHECK(near(window.standard_deviation(), std::sqrt(2.0f / 3.0f)));

    // 非有限样本拒绝且不改状态
    CHECK(!window.update(std::numeric_limits<float>::quiet_NaN()));
    CHECK(near(window.average(), 3.0f));
    CHECK_EQ(window.count(), std::size_t{3});

    // 容量为 1 的边界
    WindowStatistics<1> single;
    CHECK(single.update(1.0f));
    CHECK(single.update(2.0f));
    CHECK_EQ(single.count(), std::size_t{1});
    CHECK(near(single.average(), 2.0f));
    CHECK(near(single.variance(), 0.0f));

    single.reset();
    CHECK_EQ(single.count(), std::size_t{0});
    CHECK(near(single.average(), 0.0f));
}

// ---------- 线性求解 ----------

void test_solve()
{
    const Matrix<2, 2> a{{2.0f, 1.0f, 1.0f, 3.0f}};
    const Matrix<2, 1> b{{3.0f, 5.0f}};

    // A x = b:解应为 [0.8, 1.4]
    const Matrix<2, 1> x = solve(a, b);
    CHECK(near(x(0, 0), 0.8f));
    CHECK(near(x(1, 0), 1.4f));

    // 多右端项:A * A^-1 = I
    const Matrix<2, 2> inverse_by_solve = solve(a, Matrix<2, 2>::identity());
    CHECK(near(inverse_by_solve(0, 0), 0.6f));
    CHECK(near(inverse_by_solve(0, 1), -0.2f));
    CHECK(near(inverse_by_solve(1, 0), -0.2f));
    CHECK(near(inverse_by_solve(1, 1), 0.4f));

    // 对称正定:Cholesky 与 LU 结果一致
    const Matrix<2, 1> x_spd = solve_spd(a, b);
    CHECK(near(x_spd(0, 0), 0.8f));
    CHECK(near(x_spd(1, 0), 1.4f));

    // 不定矩阵(特征值 3、-1):Cholesky 拒绝,LU 仍能解
    const Matrix<2, 2> indefinite{{1.0f, 2.0f, 2.0f, 1.0f}};
    CHECK(!solve_spd(indefinite, b).is_finite());
    CHECK(solve(indefinite, b).is_finite());

    // 奇异矩阵:两条路径都拒绝
    const Matrix<2, 2> singular{{1.0f, 2.0f, 2.0f, 4.0f}};
    CHECK(!solve(singular, b).is_finite());
    CHECK(!solve_spd(singular, b).is_finite());

    // 非有限输入
    const Matrix<2, 2> infinite{{1.0f, 0.0f, 0.0f,
                                 std::numeric_limits<float>::infinity()}};
    CHECK(!solve(infinite, b).is_finite());
    CHECK(!solve_spd(infinite, b).is_finite());
}

// ---------- Kalman ----------

void test_kalman()
{
    using Mat1 = Matrix<1, 1>;
    using Vec1 = Matrix<1, 1>;

    // 一维:预测保持,校正按 K = P/(P+R) 融合
    KalmanFilter<1, 1> filter{Vec1{{0.0f}}, Mat1::identity()};
    filter.A_ = Mat1{{1.0f}};
    filter.H_ = Mat1{{1.0f}};
    filter.Q_ = Mat1{{0.0f}};
    filter.R_ = Mat1{{1.0f}};

    CHECK(filter.predict());
    CHECK(near(filter.x_(0, 0), 0.0f));
    CHECK(near(filter.P_(0, 0), 1.0f));

    // P=1, R=1: K=0.5, x=1, P=(0.5)^2*1 + 0.5^2*1 = 0.5
    CHECK(filter.correct(Vec1{{2.0f}}));
    CHECK(near(filter.x_(0, 0), 1.0f));
    CHECK(near(filter.P_(0, 0), 0.5f));

    // P=0.5, R=1: K=1/3, x=1+1/3=4/3, P=(2/3)^2*0.5 + (1/3)^2 = 1/3
    CHECK(filter.correct(Vec1{{2.0f}}));
    CHECK(near(filter.x_(0, 0), 4.0f / 3.0f));
    CHECK(near(filter.P_(0, 0), 1.0f / 3.0f));

    // 二维常速模型的预测:A P A^T + Q
    using Mat2 = Matrix<2, 2>;
    using Vec2 = Matrix<2, 1>;
    KalmanFilter<2, 1> constant_velocity{Vec2{{0.0f, 0.0f}}, Mat2::identity()};
    constant_velocity.A_ = Mat2{{1.0f, 1.0f, 0.0f, 1.0f}};
    constant_velocity.Q_ = Mat2{{0.0f, 0.0f, 0.0f, 0.5f}};
    CHECK(constant_velocity.predict());
    CHECK(near(constant_velocity.P_(0, 0), 2.0f));
    CHECK(near(constant_velocity.P_(0, 1), 1.0f));
    CHECK(near(constant_velocity.P_(1, 0), 1.0f));
    CHECK(near(constant_velocity.P_(1, 1), 1.5f));

    // 速度在预测中传播到位置
    constant_velocity.x_ = Vec2{{1.0f, 2.0f}};
    CHECK(constant_velocity.predict());
    CHECK(near(constant_velocity.x_(0, 0), 3.0f));
    CHECK(near(constant_velocity.x_(1, 0), 2.0f));

    // 只传播协方差,状态不动:供 EKF 在非线性传播后调用
    KalmanFilter<2, 1> covariance_only{Vec2{{1.0f, 2.0f}}, Mat2::identity()};
    covariance_only.A_ = Mat2{{1.0f, 1.0f, 0.0f, 1.0f}};
    covariance_only.Q_ = Mat2{{0.0f, 0.0f, 0.0f, 0.5f}};
    CHECK(covariance_only.predict_covariance());
    CHECK(near(covariance_only.x_(0, 0), 1.0f));
    CHECK(near(covariance_only.x_(1, 0), 2.0f));
    CHECK(near(covariance_only.P_(0, 0), 2.0f));
    CHECK(near(covariance_only.P_(1, 1), 1.5f));

    // 控制量:B*u 直接进入预测
    KalmanFilter<1, 1, 1> driven{Vec1{{1.0f}}, Mat1::identity()};
    driven.A_ = Mat1{{1.0f}};
    driven.B_ = Mat1{{2.0f}};
    CHECK(driven.predict(Vec1{{3.0f}}));
    CHECK(near(driven.x_(0, 0), 7.0f));

    // 量测非有限时拒绝,状态不变
    KalmanFilter<1, 1> guarded{Vec1{{0.0f}}, Mat1::identity()};
    guarded.A_ = Mat1{{1.0f}};
    guarded.H_ = Mat1{{1.0f}};
    guarded.R_ = Mat1{{1.0f}};
    const float kept_state = guarded.x_(0, 0);
    const float kept_covariance = guarded.P_(0, 0);
    CHECK(!guarded.correct(Vec1{{std::numeric_limits<float>::quiet_NaN()}}));
    CHECK(near(guarded.x_(0, 0), kept_state));
    CHECK(near(guarded.P_(0, 0), kept_covariance));

    // H 和 R 都为零时 S 奇异,拒绝校正
    KalmanFilter<1, 1> singular{Vec1{{0.0f}}, Mat1::identity()};
    singular.A_ = Mat1{{1.0f}};
    singular.H_ = Mat1{{0.0f}};
    singular.R_ = Mat1{{0.0f}};
    CHECK(!singular.correct(Vec1{{1.0f}}));

    // Joseph 更新后协方差严格对称
    KalmanFilter<2, 1> symmetric{Vec2{{0.0f, 0.0f}}, Mat2{{1.0f, 0.3f, 0.3f, 2.0f}}};
    symmetric.A_ = Mat2{{1.0f, 1.0f, 0.0f, 1.0f}};
    symmetric.H_ = Matrix<1, 2>{{1.0f, 0.0f}};
    symmetric.R_ = Mat1{{0.5f}};
    CHECK(symmetric.predict());
    CHECK(symmetric.correct(Vec1{{3.0f}}));
    CHECK(near(symmetric.P_(0, 1), symmetric.P_(1, 0)));
}

void test_accel_gate()
{
    constexpr float dt = 0.001f;
    constexpr float g = 9.80665f;

    // 静止:开门
    {
        AccelGate gate{};
        CHECK(gate.update(g, dt));
        CHECK(gate.is_open());
        CHECK(near(gate.reject_ratio(), 0.0f));
    }

    // 1.5g:关门
    {
        AccelGate gate{};
        CHECK(!gate.update(1.5f * g, dt));
        CHECK(!gate.is_open());
    }

    // 竖直:0.20 m/s² 放行,0.25 m/s² 关门
    {
        AccelGate accepted{};
        CHECK(accepted.update(g + 0.20f, dt));
        AccelGate rejected{};
        CHECK(!rejected.update(g + 0.25f, dt));
    }

    // 水平:2.0 m/s² 放行,2.5 m/s² 关门
    {
        AccelGate accepted{};
        CHECK(accepted.update(std::sqrt(g * g + 2.0f * 2.0f), dt));
        AccelGate rejected{};
        CHECK(!rejected.update(std::sqrt(g * g + 2.5f * 2.5f), dt));
    }

    // 迟滞:关门后需要连续可信 0.3 s 才重开
    {
        AccelGate gate{};
        CHECK(!gate.update(1.5f * g, dt));
        for (int i = 0; i < 10; ++i)
        {
            CHECK(!gate.update(g, dt));
        }
        CHECK(!gate.is_open());

        bool reopened = false;
        for (int i = 0; i < 1000; ++i)
        {
            if (gate.update(g, dt))
            {
                reopened = true;
                break;
            }
        }
        CHECK(reopened);
        CHECK(gate.is_open());
    }

    // 零模长与非有限输入
    {
        AccelGate gate{};
        CHECK(!gate.update(0.0f, dt));
        CHECK(!gate.update(std::numeric_limits<float>::quiet_NaN(), dt));
        CHECK(!gate.update(std::numeric_limits<float>::infinity(), dt));
    }

    // 关闭开关后恒放行
    {
        AccelGateParams params{};
        params.is_enabled = false;
        AccelGate gate{params};
        CHECK(gate.update(0.0f, dt));
        CHECK(near(gate.reject_ratio(), 0.0f));
    }

    // 统计与复位
    {
        AccelGate gate{};
        CHECK(!gate.update(1.5f * g, dt));
        CHECK(!gate.update(g, dt));    // 迟滞等待帧也计入拒收
        CHECK(gate.reject_ratio() > 0.99f);
        gate.reset();
        CHECK(gate.is_open());
        CHECK(near(gate.reject_ratio(), 0.0f));
        CHECK(gate.update(g, dt));
    }
}

// dt 非法属于数据异常:不推进状态、返回上一拍或 false,而不是断言停机。
void test_invalid_dt_fallback()
{
    constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();
    constexpr float LOCAL_G = 9.80665f;

    // 一阶低通:保持上一拍输出
    {
        FirstOrderLowPass low{1000.0f, 0.0f};
        const float first = low.update(1.0f, 0.001f);
        CHECK(first > 0.0f);
        CHECK(near(low.update(0.0f, 0.0f), first));
        CHECK(near(low.update(0.0f, kNaN), first));
        CHECK(low.update(0.0f, 0.001f) < first);
    }

    // 一阶高通:同样保持上一拍
    {
        FirstOrderHighPass high{1000.0f, 0.0f};
        const float first = high.update(1.0f, 0.001f);
        CHECK(std::fabs(first) > 0.0f);
        CHECK(near(high.update(9.0f, 0.0f), first));
        CHECK(near(high.update(9.0f, kNaN), first));
    }

    // 加速度门限:dt 非法直接拒绝,且不计入统计
    {
        AccelGate gate{};
        CHECK(!gate.update(LOCAL_G, 0.0f));
        CHECK(!gate.update(LOCAL_G, kNaN));
        CHECK(near(gate.reject_ratio(), 0.0f));
        CHECK(gate.update(LOCAL_G, 0.002f));
    }

    // Mahony:dt 非法时不更新姿态
    {
        Mahony observer{};
        const float before = observer.q_.w;
        CHECK(!observer.update(Vec3{0.0f, 0.0f, 1.0f}, 0.0f));
        CHECK(!observer.update(Vec3{0.0f, 0.0f, 1.0f}, kNaN));
        CHECK(near(observer.q_.w, before));
    }

    // 统计:dt 非法直接拒绝样本,计数不变
    {
        FadeStatistics fade{1.0f};
        CHECK(!fade.update(1.0f, 0.0f));
        CHECK(!fade.update(1.0f, kNaN));
        CHECK_EQ(fade.sample_count(), 0U);
    }
}

void test_algorithm_regressions()
{
    // 1. ChebyshevLowPass: 通带边缘频率增益应接近 1/sqrt(1+eps^2) (~0.944 for 0.5 dB),
    // 不应被额外缩放因子压塌
    {
        ChebyshevLowPass cheby{1000.0f, 100.0f, 0.5f};
        float peak = 0.0f;
        for (int i = 0; i < 400; ++i)
        {
            const float x = std::sin(2.0f * PI * 100.0f * static_cast<float>(i) / 1000.0f);
            const float y = cheby.update(x);
            if (i >= 200)
            {
                peak = std::fmax(peak, std::fabs(y));
            }
        }
        CHECK(peak > 0.85f && peak < 1.05f);
    }

    // 2. Matrix: 3x3 浮点舍入近奇异矩阵必须被拒, determinant(NaN) 返回 NaN
    {
        Matrix<3, 3> rank2{{0.1f, 0.2f, 0.3f, 0.4f, 0.5f, 0.6f, 0.7f, 0.8f, 0.9f}};
        CHECK(!rank2.inverse().is_finite());

        Matrix<3, 3> bad = Matrix<3, 3>::identity();
        bad(1, 1) = std::numeric_limits<float>::quiet_NaN();
        CHECK(std::isnan(bad.determinant()));
    }

    // 3. WindowStatistics: 经历极大离群值(1e20 触发方差溢出 + 1e6 触发舍入消去)滑出窗口后均能精确恢复
    {
        WindowStatistics<8> win{};
        CHECK(win.update(1.0e20f));
        // 1e20 仍在窗口内时方差超过 FLT_MAX,返回 false 告知溢出;滑出窗口(第 8 次更新起)立即恢复
        for (int i = 0; i < 7; ++i)
        {
            CHECK(!win.update(2.0f));
        }
        for (int i = 0; i < 16; ++i)
        {
            CHECK(win.update(2.0f));
        }
        CHECK(near(win.average(), 2.0f, 1e-3f));
        CHECK(near(win.variance(), 0.0f, 1e-3f));

        // 不溢出但会令普通反向 Welford 丢失精度的离群脉冲(1e6)
        CHECK(win.update(1.0e6f));
        for (int i = 0; i < 16; ++i)
        {
            CHECK(win.update(2.0f));
        }
        CHECK(near(win.average(), 2.0f, 1e-4f));
        CHECK(near(win.variance(), 0.0f, 1e-4f));
    }

    // 4. QuinticTrajectory: 大位置偏置 + 短时长也能通过缩放后的端点容差检验
    {
        QuinticTrajectory traj;
        const MotionState start{1000.0f, 0.0f, 0.0f};
        const MotionState goal{1000.001f, 0.0f, 0.0f};
        CHECK(QuinticTrajectory::plan(start, goal, 0.05f, traj) == PlanStatus::Ok);
        CHECK(near(traj.sample(0.05f).state.position, 1000.001f, 1e-3f));
    }

    // 5. quat_to_euler: 万向锁下的 -q 仍返回 [-pi, pi] 内的欧拉角
    {
        const Quaternion q_gimbal = euler_to_quat(EulerZYX{0.3f, PI * 0.5f, 0.5f});
        const Quaternion q_neg{-q_gimbal.w, -q_gimbal.x, -q_gimbal.y, -q_gimbal.z};
        const EulerZYX e = quat_to_euler(q_neg);
        CHECK(e.roll_rad >= -PI - 1e-4f && e.roll_rad <= PI + 1e-4f);
        CHECK(e.yaw_rad >= -PI - 1e-4f && e.yaw_rad <= PI + 1e-4f);
    }

    // 6. wrap_pi: 边界一致性
    {
        CHECK(near(wrap_pi(PI), -PI, 1e-5f) || near(wrap_pi(PI), PI, 1e-5f));
        CHECK(std::fabs(wrap_pi(-PI)) <= PI + 1e-6f);
        CHECK(std::fabs(wrap_pi(PI)) <= PI + 1e-6f);
    }

    // 7. FadeStatistics: 极小 dt/tau 下 expm1 仍保持平滑演进
    {
        FadeStatistics fade{1000.0f};
        CHECK(fade.update(0.0f, 1.0e-4f));
        CHECK(fade.update(100.0f, 1.0e-4f));
        // alpha = -expm1(-1e-7) ≈ 1e-7 => average ≈ 1e-5
        CHECK(fade.average() > 5.0e-6f && fade.average() < 2.0e-5f);
    }

    // 8. AttitudeESKF: NED (gravity_direction = (0,0,-1)) 磁力计收敛且不破坏倾斜角
    {
        AttitudeESKFParams cfg{};
        cfg.gravity_direction = Vec3{0.0f, 0.0f, -1.0f};
        cfg.mag_direction = Vec3{1.0f, 0.0f, 0.4f};
        AttitudeESKF eskf{cfg, Quaternion{}};
        // 真实姿态: 偏航 60° (绕 Z 轴), 滚转/俯仰为 0
        const Quaternion truth = euler_to_quat(EulerZYX{1.04719755f, 0.0f, 0.0f});
        const Vec3 accel_body = truth.conjugate().rotate(Vec3{0.0f, 0.0f, -cfg.gravity});
        const Vec3 mag_body = truth.conjugate().rotate(cfg.mag_direction);
        for (int i = 0; i < 400; ++i)
        {
            CHECK(eskf.predict(Vec3{0.0f, 0.0f, 0.0f}, 0.01f));
            CHECK(eskf.correct_accel(accel_body));
            CHECK(eskf.correct_mag(mag_body));
        }
        const EulerZYX est = quat_to_euler(eskf.q_);
        CHECK(near(est.roll_rad, 0.0f, 0.05f));
        CHECK(near(est.pitch_rad, 0.0f, 0.05f));
        CHECK(near(wrap_pi(est.yaw_rad - 1.04719755f), 0.0f, 0.1f));

        // AttitudeESKF::predict 运行期拒绝 dt <= 0 或 NaN,不破坏姿态
        const Quaternion before = eskf.q_;
        CHECK(!eskf.predict(Vec3{1.0f, 0.0f, 0.0f}, 0.0f));
        CHECK(!eskf.predict(Vec3{1.0f, 0.0f, 0.0f}, -0.01f));
        CHECK(!eskf.predict(Vec3{1.0f, 0.0f, 0.0f}, std::numeric_limits<float>::quiet_NaN()));
        CHECK(near(eskf.q_.w, before.w, 1e-6f));
    }

    // 9. Mahony 9 轴: 强垂直地磁倾角下(1, 0, -5)只修正航向,不污染横滚/俯仰
    {
        Mahony mahony{};
        const Quaternion truth = euler_to_quat(EulerZYX{0.5f, 0.0f, 0.0f});
        const Vec3 accel_body = truth.conjugate().rotate(Vec3{0.0f, 0.0f, 9.80665f});
        const Vec3 dipped_mag = truth.conjugate().rotate(Vec3{1.0f, 0.0f, -5.0f});
        for (int i = 0; i < 40000; ++i)
        {
            CHECK(mahony.update(Vec3{}, accel_body, dipped_mag, 0.001f));
        }
        const EulerZYX est = quat_to_euler(mahony.q_);
        CHECK(near(est.roll_rad, 0.0f, 0.02f));
        CHECK(near(est.pitch_rad, 0.0f, 0.02f));
        CHECK(near(wrap_pi(est.yaw_rad - 0.5f), 0.0f, 0.05f));
    }

    // 10. Trapezoidal & SCurve: |start| >> |goal| (1000 -> 0) 不应因未计入 |start| 误报 NumericalFailure
    {
        TrapezoidalTrajectory trap;
        CHECK(TrapezoidalTrajectory::plan(1000.0f, 0.0f, KinematicLimits{10.0f, 5.0f}, trap) ==
              PlanStatus::Ok);
        SCurveTrajectory scurve;
        CHECK(SCurveTrajectory::plan(1000.0f, 0.0f, JerkLimits{10.0f, 5.0f, 20.0f}, scurve) ==
              PlanStatus::Ok);
    }
}

int main()
{
    TEST_SECTION("scalar");
    test_scalar();
    TEST_SECTION("vec3");
    test_vec3();
    TEST_SECTION("quaternion");
    test_quaternion();
    TEST_SECTION("matrix");
    test_matrix();
    TEST_SECTION("filter");
    test_filter();
    TEST_SECTION("pid");
    test_pid();
    TEST_SECTION("planner");
    test_rate_limiter();
    test_piecewise_trajectory();
    test_trapezoidal();
    test_trajectory_runner();
    test_online_planner();
    test_s_curve();
    test_quintic();
    TEST_SECTION("statistics");
    test_statistics();
    TEST_SECTION("solve");
    test_solve();
    TEST_SECTION("kalman");
    test_kalman();
    TEST_SECTION("attitude_eskf");
    test_attitude_eskf();
    TEST_SECTION("mahony");
    test_mahony();
    TEST_SECTION("vqf");
    test_vqf();
    TEST_SECTION("accel_gate");
    test_accel_gate();
    TEST_SECTION("invalid_dt");
    test_invalid_dt_fallback();
    TEST_SECTION("regressions");
    test_algorithm_regressions();
    TEST_SECTION("crc");
    test_crc();
    return thmtest::summary();
}
