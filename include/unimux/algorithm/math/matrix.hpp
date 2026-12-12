// ================================================================================
//
//           ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
//           ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
//           ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
//           ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
//           ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
//            ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
//
// ================================================================================

/**
 * @file matrix.hpp
 * @brief 提供定长矩阵,含行列式、转置、逆、LU 与 Cholesky 求解。
 * @date 2026-12-06
 */
#pragma once
#include "unimux/core/assert.hpp"
#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <utility>

// 定长矩阵:尺寸在编译期确定,行主序,元素一律 float,内联存储、无内部堆分配。
// 矩阵乘法、转置、逆、线性求解都靠编译器展开或固定次数循环,没有动态内存。
namespace unimux::algorithm
{
/// 判断矩阵奇异用的相对阈值:主元绝对值小于最大元素乘该值时视作奇异
inline constexpr float MATRIX_SINGULAR_TOLERANCE = 1.0e-6f;

template <std::size_t Rows, std::size_t Cols>
/**
 * @brief 定长矩阵
 * @tparam Rows 行数,编译期确定
 * @tparam Cols 列数,编译期确定
 * @details 行主序,元素一律 float,内联存储、无内部堆分配。
 *          乘法、转置、逆与线性求解都靠编译器展开或固定次数循环。
 */
struct Matrix
{
    static_assert(Rows > 0 && Cols > 0, "matrix dimensions must be positive");

    std::array<float, Rows * Cols> data{};    ///< 行主序存储的全部元素

/**
     * @brief 元素访问
     * @param row 行下标
     * @param col 列下标
     * @return 元素的可写引用
     * @note 越界触发断言。
     */
    constexpr float &operator()(std::size_t row, std::size_t col)
    {
        UNIMUX_ASSERT(row < Rows && col < Cols);
        return data[row * Cols + col];
    }

/**
     * @brief 元素访问,只读
     * @param row 行下标
     * @param col 列下标
     * @return 元素的副本
     * @note 越界触发断言。
     */
    constexpr float operator()(std::size_t row, std::size_t col) const
    {
        UNIMUX_ASSERT(row < Rows && col < Cols);
        return data[row * Cols + col];
    }

/**
     * @brief 逐元素相加
     * @param other 另一个同尺寸矩阵
     * @return 相加结果
     */
    constexpr Matrix operator+(const Matrix &other) const
    {
        Matrix result;
        for (std::size_t i = 0; i < data.size(); ++i)
        {
            result.data[i] = data[i] + other.data[i];
        }
        return result;
    }

/**
     * @brief 逐元素相减
     * @param other 另一个同尺寸矩阵
     * @return 相减结果
     */
    constexpr Matrix operator-(const Matrix &other) const
    {
        Matrix result;
        for (std::size_t i = 0; i < data.size(); ++i)
        {
            result.data[i] = data[i] - other.data[i];
        }
        return result;
    }

/**
     * @brief 逐元素取反
     * @return 取反结果
     */
    constexpr Matrix operator-() const
    {
        Matrix result;
        for (std::size_t i = 0; i < data.size(); ++i)
        {
            result.data[i] = -data[i];
        }
        return result;
    }

/**
     * @brief 就地相加
     * @param other 另一个同尺寸矩阵
     * @return 自身的引用
     */
    constexpr Matrix &operator+=(const Matrix &other)
    {
        for (std::size_t i = 0; i < data.size(); ++i)
        {
            data[i] += other.data[i];
        }
        return *this;
    }

/**
     * @brief 就地相减
     * @param other 另一个同尺寸矩阵
     * @return 自身的引用
     */
    constexpr Matrix &operator-=(const Matrix &other)
    {
        for (std::size_t i = 0; i < data.size(); ++i)
        {
            data[i] -= other.data[i];
        }
        return *this;
    }

/**
     * @brief 逐元素乘以标量
     * @param scale 缩放系数
     * @return 缩放结果
     */
    constexpr Matrix operator*(float scale) const
    {
        Matrix result;
        for (std::size_t i = 0; i < data.size(); ++i)
        {
            result.data[i] = data[i] * scale;
        }
        return result;
    }

/**
     * @brief 逐元素除以标量
     * @param divisor 除数
     * @return 相除结果
     * @note 只拒绝精确的零,小除数合法。
     */
    constexpr Matrix operator/(float divisor) const
    {
        UNIMUX_ASSERT(divisor != 0.0f);
        Matrix result;
        for (std::size_t i = 0; i < data.size(); ++i)
        {
            result.data[i] = data[i] / divisor;
        }
        return result;
    }

/**
     * @brief 就地缩放
     * @param scale 缩放系数
     * @return 自身的引用
     */
    constexpr Matrix &operator*=(float scale)
    {
        for (std::size_t i = 0; i < data.size(); ++i)
        {
            data[i] *= scale;
        }
        return *this;
    }

    // 矩阵乘。左侧列数必须等于右侧行数,不匹配在编译期报错。
    // 内部直接读写 data,不经过带断言的 operator(),避免热点循环里出现函数调用。
    // 小方阵按行展开输出列。通用路径用四个独立累加器打断乘加的串行依赖。
/**
     * @brief 矩阵乘法
     * @tparam OtherCols 右操作数的列数
     * @param other 右操作数
     * @return 尺寸为 Rows 乘 OtherCols 的乘积
     */
    template <std::size_t OtherCols>
    constexpr Matrix<Rows, OtherCols> operator*(const Matrix<Cols, OtherCols> &other) const
    {
        if constexpr (Rows == Cols && Cols == OtherCols && (Cols == 3 || Cols == 4))
        {
            Matrix<Rows, OtherCols> result;
            for (std::size_t row = 0; row < Rows; ++row)
            {
                const float *left = data.data() + row * Cols;
                const auto dot = [&](std::size_t col) {
                    const float first_pair = left[0] * other.data[col] + left[1] * other.data[Cols + col];
                    if constexpr (Cols == 3)
                    {
                        return first_pair + left[2] * other.data[2 * Cols + col];
                    }
                    else
                    {
                        const float last_pair = left[2] * other.data[2 * Cols + col] +
                                                left[3] * other.data[3 * Cols + col];
                        return first_pair + last_pair;
                    }
                };
                float *output = result.data.data() + row * OtherCols;
                output[0] = dot(0);
                output[1] = dot(1);
                output[2] = dot(2);
                if constexpr (OtherCols == 4)
                {
                    output[3] = dot(3);
                }
            }
            return result;
        }

        if constexpr (Rows <= 8 && Cols <= 8 && OtherCols <= 8 &&
                      (Cols == 6 || OtherCols == 6) &&
                      (OtherCols == 3 || OtherCols == 6))
        {
            // 固定输出列数并在 k 循环外保留累加器,减少小矩阵内核的索引与分块开销。
            Matrix<Rows, OtherCols> result;
            for (std::size_t row = 0; row < Rows; ++row)
            {
                const float *const left = data.data() + row * Cols;
                float *const output = result.data.data() + row * OtherCols;
                if constexpr (OtherCols == 6)
                {
                    float sum0 = 0.0f;
                    float sum1 = 0.0f;
                    float sum2 = 0.0f;
                    float sum3 = 0.0f;
                    float sum4 = 0.0f;
                    float sum5 = 0.0f;
                    for (std::size_t k = 0; k < Cols; ++k)
                    {
                        const float value = left[k];
                        const float *const right = other.data.data() + k * OtherCols;
                        sum0 += value * right[0];
                        sum1 += value * right[1];
                        sum2 += value * right[2];
                        sum3 += value * right[3];
                        sum4 += value * right[4];
                        sum5 += value * right[5];
                    }
                    output[0] = sum0;
                    output[1] = sum1;
                    output[2] = sum2;
                    output[3] = sum3;
                    output[4] = sum4;
                    output[5] = sum5;
                }
                else
                {
                    float sum0 = 0.0f;
                    float sum1 = 0.0f;
                    float sum2 = 0.0f;
                    for (std::size_t k = 0; k < Cols; ++k)
                    {
                        const float value = left[k];
                        const float *const right = other.data.data() + k * OtherCols;
                        sum0 += value * right[0];
                        sum1 += value * right[1];
                        sum2 += value * right[2];
                    }
                    output[0] = sum0;
                    output[1] = sum1;
                    output[2] = sum2;
                }
            }
            return result;
        }

        Matrix<Rows, OtherCols> result;
        for (std::size_t row = 0; row < Rows; ++row)
        {
            for (std::size_t col = 0; col < OtherCols; ++col)
            {
                float sum0 = 0.0f;
                float sum1 = 0.0f;
                float sum2 = 0.0f;
                float sum3 = 0.0f;

                std::size_t k = 0;
                for (; k + 3 < Cols; k += 4)
                {
                    sum0 += data[row * Cols + k] * other.data[k * OtherCols + col];
                    sum1 += data[row * Cols + k + 1] * other.data[(k + 1) * OtherCols + col];
                    sum2 += data[row * Cols + k + 2] * other.data[(k + 2) * OtherCols + col];
                    sum3 += data[row * Cols + k + 3] * other.data[(k + 3) * OtherCols + col];
                }
                for (; k < Cols; ++k)
                {
                    sum0 += data[row * Cols + k] * other.data[k * OtherCols + col];
                }
                result.data[row * OtherCols + col] = (sum0 + sum1) + (sum2 + sum3);
            }
        }
        return result;
    }

/**
     * @brief 求转置
     * @return 尺寸为 Cols 乘 Rows 的转置矩阵
     */
    constexpr Matrix<Cols, Rows> transposed() const
    {
        Matrix<Cols, Rows> result;
        for (std::size_t row = 0; row < Rows; ++row)
        {
            for (std::size_t col = 0; col < Cols; ++col)
            {
                result.data[col * Rows + row] = data[row * Cols + col];
            }
        }
        return result;
    }

    // 单位矩阵。仅方阵可用。
/**
     * @brief 构造单位阵
     * @return 对角线为 1、其余为 0 的矩阵
     */
    static constexpr Matrix identity()
        requires(Rows == Cols)
    {
        Matrix result;
        for (std::size_t i = 0; i < Rows; ++i)
        {
            result.data[i * Cols + i] = 1.0f;
        }
        return result;
    }

    // transposed() 的短别名,对应数学记号 Aᵀ
/**
     * @brief 求转置,与 transposed 等价
     * @return 转置矩阵
     */
    constexpr Matrix<Cols, Rows> T() const
    {
        return transposed();
    }

    // identity() 的短别名,对应数学记号 I。
    // 注意:C 的 <complex.h> 把 I 定义成宏(展开为 1.0fi),一旦进入本翻译单元,
    // 函数名会被预处理替换掉。本项目不包含该头;C++ 的 <complex> 与 GCC 的
    // C++ <complex.h> 包装也不定义它。调用方如果必须在同一 TU 里引入 C 的
    // <complex.h>,请在包含之后加 #undef I。
/**
     * @brief 构造单位阵,与 identity 等价
     * @return 单位阵
     */
    static constexpr Matrix I()
        requires(Rows == Cols)
    {
        return identity();
    }

    // 行列式,高斯消元。奇异矩阵返回 0。
/**
     * @brief 求行列式
     * @return 行列式
     * @note 带部分主元的消元,过程不改动自身;非方阵时行为未定义。
     */
    float determinant() const
        requires(Rows == Cols)
    {
        if (!is_finite())
        {
            return std::numeric_limits<float>::quiet_NaN();
        }
        std::array<float, Rows * Cols> work = data;
        float result = 1.0f;

        for (std::size_t col = 0; col < Rows; ++col)
        {
            std::size_t pivot = col;
            float best = std::fabs(work[col * Cols + col]);
            for (std::size_t row = col + 1; row < Rows; ++row)
            {
                const float value = std::fabs(work[row * Cols + col]);
                if (value > best)
                {
                    best = value;
                    pivot = row;
                }
            }
            if (best == 0.0f)
            {
                return 0.0f;
            }
            if (pivot != col)
            {
                for (std::size_t k = 0; k < Cols; ++k)
                {
                    std::swap(work[col * Cols + k], work[pivot * Cols + k]);
                }
                result = -result;
            }

            const float diagonal = work[col * Cols + col];
            result *= diagonal;
            for (std::size_t row = col + 1; row < Rows; ++row)
            {
                const float factor = work[row * Cols + col] / diagonal;
                for (std::size_t k = col; k < Cols; ++k)
                {
                    work[row * Cols + k] -= factor * work[col * Cols + k];
                }
            }
        }
        return result;
    }

    // 逆矩阵。1×1 到 4×4 用闭式公式,5×5 及以上用高斯-约当。
/**
     * @brief 求逆
     * @return 逆矩阵;输入奇异或含非有限元素时各元素为 NaN,由调用方用 is_finite 判断
     */
    Matrix inverse() const
        requires(Rows == Cols)
    {
        if constexpr (Rows <= 4)
        {
            return inverse_closed_form(data);
        }
        else
        {
            return inverse_gauss_jordan();
        }
    }

/**
     * @brief 判断全部元素是否都是有限值
     * @return true 表示有限
     */
    bool is_finite() const
    {
        for (float value : data)
        {
            if (!std::isfinite(value))
            {
                return false;
            }
        }
        return true;
    }

private:
    static Matrix singular_matrix()
    {
        Matrix result;
        result.data.fill(std::numeric_limits<float>::quiet_NaN());
        return result;
    }

    // 4×4 的行列式是 scale⁴,超出这个区间就可能溢出或下溢
    static constexpr float MIN_SAFE_SCALE = 1.0e-9f;
    static constexpr float MAX_SAFE_SCALE = 1.0e9f;

    // 常用尺度直接求逆,只在极端尺度下归一化。
    template <typename Float>
    Matrix inverse_closed_form(const std::array<Float, Rows * Cols> &values) const
        requires(Rows <= 4)
    {
        if constexpr (std::numeric_limits<Float>::is_iec559 &&
                      std::numeric_limits<Float>::digits == 24 &&
                      sizeof(Float) == sizeof(std::uint32_t) &&
                      (std::endian::native == std::endian::little || std::endian::native == std::endian::big))
        {
            // binary32 去掉符号位后,整数排序与幅值排序一致,Inf 和 NaN 排在所有有限值之后。
            constexpr std::uint32_t magnitude_mask = 0x7fff'ffffU;
            constexpr auto infinity_bits = std::bit_cast<std::uint32_t>(std::numeric_limits<Float>::infinity());
            std::uint32_t max_magnitude = 0;
            for (Float value : values)
            {
                const auto magnitude = std::bit_cast<std::uint32_t>(value) & magnitude_mask;
                if (magnitude > max_magnitude)
                {
                    max_magnitude = magnitude;
                }
            }
            constexpr auto min_safe_bits = std::bit_cast<std::uint32_t>(Float{MIN_SAFE_SCALE});
            constexpr auto max_safe_bits = std::bit_cast<std::uint32_t>(Float{MAX_SAFE_SCALE});
            if (max_magnitude > min_safe_bits && max_magnitude < max_safe_bits)
            {
                return inverse_unscaled();
            }
            if (max_magnitude >= infinity_bits)
            {
                return singular_matrix();
            }
            return inverse_normalized(std::bit_cast<Float>(max_magnitude));
        }
        else
        {
            Float scale = 0;
            for (Float value : values)
            {
                const Float magnitude = std::fabs(value);
                if (!std::isfinite(magnitude))
                {
                    return singular_matrix();
                }
                if (magnitude > scale)
                {
                    scale = magnitude;
                }
            }
            if (scale > MIN_SAFE_SCALE && scale < MAX_SAFE_SCALE)
            {
                return inverse_unscaled();
            }
            return inverse_normalized(scale);
        }
    }

    // 归一化需要临时矩阵,单独生成函数可缩小直接求逆路径的栈帧。
#if defined(__GNUC__) || defined(__clang__)
    [[gnu::noinline]]
#endif
    Matrix inverse_normalized(float scale) const
        requires(Rows <= 4)
    {
        if (!(scale > 0.0f))
        {
            return singular_matrix();
        }

        Matrix normalized;
        for (std::size_t index = 0; index < Rows * Cols; ++index)
        {
            normalized.data[index] = data[index] / scale;
        }
        Matrix result = normalized.inverse_unscaled();
        for (std::size_t index = 0; index < Rows * Cols; ++index)
        {
            result.data[index] /= scale;
        }
        return result.is_finite() ? result : singular_matrix();
    }

    Matrix inverse_unscaled() const
        requires(Rows <= 4)
    {
        if constexpr (Rows == 1)
        {
            return inverse_1x1();
        }
        else if constexpr (Rows == 2)
        {
            return inverse_2x2();
        }
        else if constexpr (Rows == 3)
        {
            return inverse_3x3();
        }
        else
        {
            return inverse_4x4();
        }
    }

    // 1×1 闭式逆:直接取倒数
    Matrix inverse_1x1() const
        requires(Rows == 1)
    {
        const float value = data[0];
        if (value == 0.0f)
        {
            return singular_matrix();
        }
        Matrix result;
        result.data[0] = 1.0f / value;
        return result;
    }

    // 2×2 闭式逆:1/det * [[d, -b], [-c, a]]
    Matrix inverse_2x2() const
        requires(Rows == 2)
    {
        const float a = data[0];
        const float b = data[1];
        const float c = data[2];
        const float d = data[3];

        const float max_abs = std::fmax(std::fmax(std::fabs(a), std::fabs(b)),
                                        std::fmax(std::fabs(c), std::fabs(d)));
        const float det = a * d - b * c;
        if (!std::isfinite(det) || !(max_abs > 0.0f) ||
            std::fabs(det) <= (max_abs * max_abs) * MATRIX_SINGULAR_TOLERANCE)
        {
            return singular_matrix();
        }

        Matrix result;
        const float inverse_det = 1.0f / det;
        result.data[0] = d * inverse_det;
        result.data[1] = -b * inverse_det;
        result.data[2] = -c * inverse_det;
        result.data[3] = a * inverse_det;
        return result.is_finite() ? result : singular_matrix();
    }

    // 3×3 闭式逆:伴随矩阵除以行列式
    Matrix inverse_3x3() const
        requires(Rows == 3)
    {
        const float a = data[0];
        const float b = data[1];
        const float c = data[2];
        const float d = data[3];
        const float e = data[4];
        const float f = data[5];
        const float g = data[6];
        const float h = data[7];
        const float i = data[8];

        float max_abs = 0.0f;
        for (float v : data)
        {
            max_abs = std::fmax(max_abs, std::fabs(v));
        }
        const float c00 = e * i - f * h;
        const float c01 = c * h - b * i;
        const float c02 = b * f - c * e;
        const float c10 = -(d * i - f * g);
        const float c11 = a * i - c * g;
        const float c12 = c * d - a * f;
        const float c20 = d * h - e * g;
        const float c21 = b * g - a * h;
        const float c22 = a * e - b * d;
        const float det = a * c00 + b * c10 + c * c20;
        const float adj_max = std::fmax(
            std::fmax(std::fmax(std::fabs(c00), std::fabs(c01)),
                      std::fmax(std::fabs(c02), std::fabs(c10))),
            std::fmax(std::fmax(std::fabs(c11), std::fabs(c12)),
                      std::fmax(std::fabs(c20), std::fmax(std::fabs(c21), std::fabs(c22)))));
        if (!std::isfinite(det) || !(max_abs > 0.0f) ||
            std::fabs(det) <= (max_abs * MATRIX_SINGULAR_TOLERANCE) * adj_max)
        {
            return singular_matrix();
        }

        Matrix result;
        const float inverse_det = 1.0f / det;
        result.data[0] = c00 * inverse_det;
        result.data[1] = c01 * inverse_det;
        result.data[2] = c02 * inverse_det;
        result.data[3] = c10 * inverse_det;
        result.data[4] = c11 * inverse_det;
        result.data[5] = c12 * inverse_det;
        result.data[6] = c20 * inverse_det;
        result.data[7] = c21 * inverse_det;
        result.data[8] = c22 * inverse_det;
        return result.is_finite() ? result : singular_matrix();
    }

    // 4×4 闭式逆:复用上下两对行的 2×2 子式,构造伴随矩阵
    Matrix inverse_4x4() const
        requires(Rows == 4)
    {
        const float a00 = data[0];
        const float a01 = data[1];
        const float a02 = data[2];
        const float a03 = data[3];
        const float a10 = data[4];
        const float a11 = data[5];
        const float a12 = data[6];
        const float a13 = data[7];
        const float a20 = data[8];
        const float a21 = data[9];
        const float a22 = data[10];
        const float a23 = data[11];
        const float a30 = data[12];
        const float a31 = data[13];
        const float a32 = data[14];
        const float a33 = data[15];

        const float lower01 = a20 * a31 - a21 * a30;
        const float lower02 = a20 * a32 - a22 * a30;
        const float lower03 = a20 * a33 - a23 * a30;
        const float lower12 = a21 * a32 - a22 * a31;
        const float lower13 = a21 * a33 - a23 * a31;
        const float lower23 = a22 * a33 - a23 * a32;

        const float c00 = a11 * lower23 - a12 * lower13 + a13 * lower12;
        const float c01 = -(a10 * lower23 - a12 * lower03 + a13 * lower02);
        const float c02 = a10 * lower13 - a11 * lower03 + a13 * lower01;
        const float c03 = -(a10 * lower12 - a11 * lower02 + a12 * lower01);

        float max_abs = 0.0f;
        for (float v : data)
        {
            max_abs = std::fmax(max_abs, std::fabs(v));
        }
        const float det = a00 * c00 + a01 * c01 + a02 * c02 + a03 * c03;
        if (!std::isfinite(det) || det == 0.0f || !(max_abs > 0.0f))
        {
            return singular_matrix();
        }

        const float c10 = -(a01 * lower23 - a02 * lower13 + a03 * lower12);
        const float c11 = a00 * lower23 - a02 * lower03 + a03 * lower02;
        const float c12 = -(a00 * lower13 - a01 * lower03 + a03 * lower01);
        const float c13 = a00 * lower12 - a01 * lower02 + a02 * lower01;

        const float upper01 = a00 * a11 - a01 * a10;
        const float upper02 = a00 * a12 - a02 * a10;
        const float upper03 = a00 * a13 - a03 * a10;
        const float upper12 = a01 * a12 - a02 * a11;
        const float upper13 = a01 * a13 - a03 * a11;
        const float upper23 = a02 * a13 - a03 * a12;

        const float c20 = a31 * upper23 - a32 * upper13 + a33 * upper12;
        const float c21 = -(a30 * upper23 - a32 * upper03 + a33 * upper02);
        const float c22 = a30 * upper13 - a31 * upper03 + a33 * upper01;
        const float c23 = -(a30 * upper12 - a31 * upper02 + a32 * upper01);
        const float c30 = -(a21 * upper23 - a22 * upper13 + a23 * upper12);
        const float c31 = a20 * upper23 - a22 * upper03 + a23 * upper02;
        const float c32 = -(a20 * upper13 - a21 * upper03 + a23 * upper01);
        const float c33 = a20 * upper12 - a21 * upper02 + a22 * upper01;

        const float adj_max0 = std::fmax(std::fmax(std::fabs(c00), std::fabs(c01)),
                                         std::fmax(std::fabs(c02), std::fabs(c03)));
        const float adj_max1 = std::fmax(std::fmax(std::fabs(c10), std::fabs(c11)),
                                         std::fmax(std::fabs(c12), std::fabs(c13)));
        const float adj_max2 = std::fmax(std::fmax(std::fabs(c20), std::fabs(c21)),
                                         std::fmax(std::fabs(c22), std::fabs(c23)));
        const float adj_max3 = std::fmax(std::fmax(std::fabs(c30), std::fabs(c31)),
                                         std::fmax(std::fabs(c32), std::fabs(c33)));
        const float adj_max = std::fmax(std::fmax(adj_max0, adj_max1), std::fmax(adj_max2, adj_max3));
        if (std::fabs(det) <= (max_abs * MATRIX_SINGULAR_TOLERANCE) * adj_max)
        {
            return singular_matrix();
        }

        const float inverse_det = 1.0f / det;
        Matrix result;
        result.data[0] = c00 * inverse_det;
        result.data[1] = c10 * inverse_det;
        result.data[2] = c20 * inverse_det;
        result.data[3] = c30 * inverse_det;
        result.data[4] = c01 * inverse_det;
        result.data[5] = c11 * inverse_det;
        result.data[6] = c21 * inverse_det;
        result.data[7] = c31 * inverse_det;
        result.data[8] = c02 * inverse_det;
        result.data[9] = c12 * inverse_det;
        result.data[10] = c22 * inverse_det;
        result.data[11] = c32 * inverse_det;
        result.data[12] = c03 * inverse_det;
        result.data[13] = c13 * inverse_det;
        result.data[14] = c23 * inverse_det;
        result.data[15] = c33 * inverse_det;
        return result.is_finite() ? result : singular_matrix();
    }

    // 通用路径:带部分主元的高斯-约当消元
    Matrix inverse_gauss_jordan() const
        requires(Rows == Cols)
    {
        std::array<float, Rows * Rows> work;
        float matrix_scale = 0.0f;

        for (std::size_t index = 0; index < data.size(); ++index)
        {
            const float value = data[index];
            const float magnitude = std::fabs(value);
            if (!std::isfinite(magnitude))
            {
                return singular_matrix();
            }
            if (magnitude > matrix_scale)
            {
                matrix_scale = magnitude;
            }
            work[index] = value;
        }

        if (!(matrix_scale > 0.0f))
        {
            return singular_matrix();
        }
        const float tolerance = matrix_scale * MATRIX_SINGULAR_TOLERANCE;
        Matrix result = identity();

        for (std::size_t col = 0; col < Rows; ++col)
        {
            std::size_t pivot = col;
            float *const pivot_row = work.data() + col * Rows;
            float *const output_pivot_row = result.data.data() + col * Rows;
            float best = std::fabs(pivot_row[col]);
            for (std::size_t row = col + 1; row < Rows; ++row)
            {
                const float value = std::fabs(work[row * Rows + col]);
                if (value > best)
                {
                    best = value;
                    pivot = row;
                }
            }
            if (!(best > tolerance))
            {
                return singular_matrix();
            }
            if (pivot != col)
            {
                float *const swap_row = work.data() + pivot * Rows;
                float *const output_swap_row = result.data.data() + pivot * Rows;
                for (std::size_t k = col; k < Rows; ++k)
                {
                    std::swap(pivot_row[k], swap_row[k]);
                }
                for (std::size_t k = 0; k < Rows; ++k)
                {
                    std::swap(output_pivot_row[k], output_swap_row[k]);
                }
            }

            const float inverse_diagonal = 1.0f / pivot_row[col];
            // 左侧只维护后续主元需要的列,右侧每行始终更新 Rows 个元素。
            for (std::size_t k = col + 1; k < Rows; ++k)
            {
                pivot_row[k] *= inverse_diagonal;
            }
            for (std::size_t k = 0; k < Rows; ++k)
            {
                output_pivot_row[k] *= inverse_diagonal;
            }
            for (std::size_t row = 0; row < Rows; ++row)
            {
                if (row == col)
                {
                    continue;
                }
                float *const work_row = work.data() + row * Rows;
                const float factor = work_row[col];
                if (factor == 0.0f)
                {
                    continue;
                }
                for (std::size_t k = col + 1; k < Rows; ++k)
                {
                    work_row[k] -= factor * pivot_row[k];
                }
                float *const output_row = result.data.data() + row * Rows;
                for (std::size_t k = 0; k < Rows; ++k)
                {
                    output_row[k] -= factor * output_pivot_row[k];
                }
            }
        }
        return result.is_finite() ? result : singular_matrix();
    }
};

// 标量在左的乘法,让 2.0f * m 和 m * 2.0f 一致。
template <std::size_t Rows, std::size_t Cols>
/**
 * @brief 标量在左的乘法
 * @param scale 缩放系数
 * @param matrix 被缩放的矩阵
 * @return 缩放结果
 */
constexpr Matrix<Rows, Cols> operator*(float scale, const Matrix<Rows, Cols> &matrix)
{
    return matrix * scale;
}

namespace detail
{
/**
 * @brief 构造各元素为 NaN 的矩阵
 * @tparam Rows 行数
 * @tparam Cols 列数
 * @return 全 NaN 矩阵
 */
template <std::size_t Rows, std::size_t Cols>
Matrix<Rows, Cols> nan_result()
{
    Matrix<Rows, Cols> result;
    result.data.fill(std::numeric_limits<float>::quiet_NaN());
    return result;
}
}    // namespace detail

/**
 * @brief 解线性方程组 A 乘 X 等于 B
 * @tparam N 系数矩阵的阶数
 * @tparam M 右端项的列数
 * @param a 系数矩阵,可为非对称
 * @param b 右端项
 * @return 解矩阵;输入非有限或奇异时返回全 NaN 矩阵
 * @note 带部分主元的 LU 分解,不假设对称性。
 */
template <std::size_t N, std::size_t M>
Matrix<N, M> solve(const Matrix<N, N> &a, const Matrix<N, M> &b)
{
    if (!a.is_finite() || !b.is_finite())
    {
        return detail::nan_result<N, M>();
    }

    float scale = 0.0f;
    for (float value : a.data)
    {
        scale = std::fmax(scale, std::fabs(value));
    }
    if (!(scale > 0.0f))
    {
        return detail::nan_result<N, M>();
    }
    const float tolerance = scale * MATRIX_SINGULAR_TOLERANCE;

    Matrix<N, N> lu = a;
    Matrix<N, M> result = b;

    for (std::size_t col = 0; col < N; ++col)
    {
        std::size_t pivot = col;
        float best = std::fabs(lu.data[col * N + col]);
        for (std::size_t row = col + 1; row < N; ++row)
        {
            const float value = std::fabs(lu.data[row * N + col]);
            if (value > best)
            {
                best = value;
                pivot = row;
            }
        }
        if (!(best > tolerance))
        {
            return detail::nan_result<N, M>();
        }
        if (pivot != col)
        {
            for (std::size_t k = 0; k < N; ++k)
            {
                std::swap(lu.data[col * N + k], lu.data[pivot * N + k]);
            }
            for (std::size_t k = 0; k < M; ++k)
            {
                std::swap(result.data[col * M + k], result.data[pivot * M + k]);
            }
        }

        const float inverse_diagonal = 1.0f / lu.data[col * N + col];
        for (std::size_t row = col + 1; row < N; ++row)
        {
            const float factor = lu.data[row * N + col] * inverse_diagonal;
            lu.data[row * N + col] = 0.0f;
            for (std::size_t k = col + 1; k < N; ++k)
            {
                lu.data[row * N + k] -= factor * lu.data[col * N + k];
            }
            for (std::size_t k = 0; k < M; ++k)
            {
                result.data[row * M + k] -= factor * result.data[col * M + k];
            }
        }
    }

    // 回代:原地消元,从最后一行往上把上三角清成单位矩阵
    for (std::size_t row = N; row-- > 0;)
    {
        const float inverse_diagonal = 1.0f / lu.data[row * N + row];
        for (std::size_t k = 0; k < M; ++k)
        {
            result.data[row * M + k] *= inverse_diagonal;
        }
        for (std::size_t r = 0; r < row; ++r)
        {
            const float factor = lu.data[r * N + row];
            if (factor == 0.0f)
            {
                continue;
            }
            for (std::size_t k = 0; k < M; ++k)
            {
                result.data[r * M + k] -= factor * result.data[row * M + k];
            }
        }
    }

    return result.is_finite() ? result : detail::nan_result<N, M>();
}

/**
 * @brief 解对称正定的线性方程组
 * @tparam N 系数矩阵的阶数
 * @tparam M 右端项的列数
 * @param a 系数矩阵,必须对称正定
 * @param b 右端项
 * @return 解矩阵;输入非正定或含非有限元素时返回全 NaN 矩阵
 * @note 用 Cholesky 分解,比通用 LU 更快也更稳定。
 */
template <std::size_t N, std::size_t M>
Matrix<N, M> solve_spd(const Matrix<N, N> &a, const Matrix<N, M> &b)
{
    if (!a.is_finite() || !b.is_finite())
    {
        return detail::nan_result<N, M>();
    }

    Matrix<N, N> lower;
    for (std::size_t i = 0; i < N; ++i)
    {
        for (std::size_t j = 0; j <= i; ++j)
        {
            float sum = a.data[i * N + j];
            for (std::size_t k = 0; k < j; ++k)
            {
                sum -= lower.data[i * N + k] * lower.data[j * N + k];
            }
            if (i == j)
            {
                // 非正定(含舍入造成的极小负值)直接失败,不做修正
                if (!(sum > 0.0f))
                {
                    return detail::nan_result<N, M>();
                }
                lower.data[i * N + j] = std::sqrt(sum);
            }
            else
            {
                lower.data[i * N + j] = sum / lower.data[j * N + j];
            }
        }
    }

    // 前代 L * Y = B
    Matrix<N, M> y;
    for (std::size_t i = 0; i < N; ++i)
    {
        for (std::size_t k = 0; k < M; ++k)
        {
            float sum = b.data[i * M + k];
            for (std::size_t j = 0; j < i; ++j)
            {
                sum -= lower.data[i * N + j] * y.data[j * M + k];
            }
            y.data[i * M + k] = sum / lower.data[i * N + i];
        }
    }

    // 回代 L^T * X = Y
    Matrix<N, M> result = y;
    for (std::size_t i = N; i-- > 0;)
    {
        for (std::size_t k = 0; k < M; ++k)
        {
            float sum = y.data[i * M + k];
            for (std::size_t j = i + 1; j < N; ++j)
            {
                sum -= lower.data[j * N + i] * result.data[j * M + k];
            }
            result.data[i * M + k] = sum / lower.data[i * N + i];
        }
    }

    return result.is_finite() ? result : detail::nan_result<N, M>();
}
}    // namespace unimux::algorithm
