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
 * @file checksum.hpp
 * @brief 提供校验算法:累加和、异或校验、奇偶校验位与 CRC-8 / CRC-16 / CRC-32。
 * @date 2026-12-06
 * @details 和校验与奇偶校验适合短帧,实现为 constexpr 便于编译期生成查找数据;
 *          CRC 由调用方给出参数模型,常用模型在文件末尾提供具名函数。
 * @note 和校验的检错能力弱于 CRC,只防偶发位错,不防多字节交换。
 */
#pragma once
#include "unimux/core/bytes.hpp"
#include <bit>
#include <cstddef>
#include <cstdint>

namespace unimux::algorithm
{
/**
 * @brief 8 位累加和
 * @param data 待校验数据
 * @param initial 累加初值,用于分段累加
 * @return 各字节相加后的低 8 位
 * @note Nooploop ToF 等简单协议使用该方式。
 */
constexpr std::uint8_t sum8(core::ByteView data, std::uint8_t initial = 0x00)
{
    std::uint8_t sum = initial;
    for (const std::byte raw : data)
    {
        sum = static_cast<std::uint8_t>(sum + std::to_integer<std::uint8_t>(raw));
    }
    return sum;
}

/**
 * @brief 8 位异或校验
 * @param data 待校验数据
 * @param initial 异或初值,通常为 0
 * @return 各字节逐次异或的结果
 */
constexpr std::uint8_t xor8(core::ByteView data, std::uint8_t initial = 0x00)
{
    std::uint8_t result = initial;
    for (const std::byte raw : data)
    {
        result ^= std::to_integer<std::uint8_t>(raw);
    }
    return result;
}

/**
 * @brief 统计整段数据里 1 的个数
 * @param data 待统计数据
 * @return 1 的个数
 * @note 奇偶校验的基础。
 */
constexpr std::size_t count_ones(core::ByteView data)
{
    std::size_t total = 0;
    for (const std::byte raw : data)
    {
        total += static_cast<std::size_t>(
            std::popcount(std::to_integer<unsigned int>(raw)));
    }
    return total;
}

/**
 * @brief 计算偶校验位
 * @param data 待校验数据
 * @return 校验位,把它追加到数据末尾后整段 1 的个数为偶数
 */
constexpr std::uint8_t even_parity_bit(core::ByteView data)
{
    return static_cast<std::uint8_t>(count_ones(data) & 1U);
}

/**
 * @brief 计算奇校验位
 * @param data 待校验数据
 * @return 校验位,把它追加到数据末尾后整段 1 的个数为奇数
 */
constexpr std::uint8_t odd_parity_bit(core::ByteView data)
{
    return static_cast<std::uint8_t>(1U - (count_ones(data) & 1U));
}

namespace detail
{
/**
 * @brief 按位反转一个字节
 * @param value 原值
 * @return 反转后的值
 */
constexpr std::uint8_t reflect8(std::uint8_t value)
{
    std::uint8_t result = 0;
    for (int bit = 0; bit < 8; ++bit)
    {
        result = static_cast<std::uint8_t>((result << 1) | (value & 0x01U));
        value = static_cast<std::uint8_t>(value >> 1);
    }
    return result;
}

/**
 * @brief 按位反转一个 16 位字
 * @param value 原值
 * @return 反转后的值
 */
constexpr std::uint16_t reflect16(std::uint16_t value)
{
    std::uint16_t result = 0;
    for (int bit = 0; bit < 16; ++bit)
    {
        result = static_cast<std::uint16_t>((result << 1) | (value & 0x0001U));
        value = static_cast<std::uint16_t>(value >> 1);
    }
    return result;
}

/**
 * @brief 按位反转一个 32 位字
 * @param value 原值
 * @return 反转后的值
 */
constexpr std::uint32_t reflect32(std::uint32_t value)
{
    std::uint32_t result = 0;
    for (int bit = 0; bit < 32; ++bit)
    {
        result = (result << 1) | (value & 0x00000001U);
        value >>= 1;
    }
    return result;
}
}    // namespace detail

/**
 * @brief 反射式 CRC-8
 * @tparam Polynomial 多项式,按未反射形式给出,内部自行转换
 * @tparam Initial 寄存器初值
 * @tparam XorOut 结果异或值,在最后应用
 * @param data 待校验数据
 * @param initial 本段寄存器的起点值,用于分段累加
 * @return 校验值
 * @note XorOut 非零时不能把上一段的结果直接当作下一段的初值。
 */
template <std::uint8_t Polynomial, std::uint8_t Initial, std::uint8_t XorOut = 0x00>
constexpr std::uint8_t crc8_reflected(core::ByteView data, std::uint8_t initial = Initial)
{
    constexpr std::uint8_t reflected_poly = detail::reflect8(Polynomial);
    std::uint8_t crc = initial;
    for (const std::byte raw : data)
    {
        crc ^= std::to_integer<std::uint8_t>(raw);
        for (int bit = 0; bit < 8; ++bit)
        {
            crc = (crc & 0x01U) ? static_cast<std::uint8_t>((crc >> 1) ^ reflected_poly)
                                : static_cast<std::uint8_t>(crc >> 1);
        }
    }
    return static_cast<std::uint8_t>(crc ^ XorOut);
}

/**
 * @brief 正向 CRC-8
 * @tparam Polynomial 多项式
 * @tparam Initial 寄存器初值
 * @tparam XorOut 结果异或值
 * @param data 待校验数据
 * @param initial 本段寄存器的起点值
 * @return 校验值
 */
template <std::uint8_t Polynomial, std::uint8_t Initial, std::uint8_t XorOut = 0x00>
constexpr std::uint8_t crc8_forward(core::ByteView data, std::uint8_t initial = Initial)
{
    std::uint8_t crc = initial;
    for (const std::byte raw : data)
    {
        crc ^= std::to_integer<std::uint8_t>(raw);
        for (int bit = 0; bit < 8; ++bit)
        {
            crc = (crc & 0x80U) ? static_cast<std::uint8_t>((crc << 1) ^ Polynomial)
                                : static_cast<std::uint8_t>(crc << 1);
        }
    }
    return static_cast<std::uint8_t>(crc ^ XorOut);
}

/**
 * @brief 反射式 CRC-16
 * @tparam Polynomial 多项式,按未反射形式给出,内部自行转换
 * @tparam Initial 寄存器初值
 * @tparam XorOut 结果异或值
 * @param data 待校验数据
 * @param initial 本段寄存器的起点值,用于分段累加
 * @return 校验值
 * @note XorOut 非零时不能把上一段的结果直接当作下一段的初值。
 */
template <std::uint16_t Polynomial, std::uint16_t Initial, std::uint16_t XorOut = 0x0000>
constexpr std::uint16_t crc16_reflected(core::ByteView data, std::uint16_t initial = Initial)
{
    constexpr std::uint16_t reflected_poly = detail::reflect16(Polynomial);
    std::uint16_t crc = initial;
    for (const std::byte raw : data)
    {
        crc ^= std::to_integer<std::uint8_t>(raw);
        for (int bit = 0; bit < 8; ++bit)
        {
            crc = (crc & 0x0001U) ? static_cast<std::uint16_t>((crc >> 1) ^ reflected_poly)
                                  : static_cast<std::uint16_t>(crc >> 1);
        }
    }
    return static_cast<std::uint16_t>(crc ^ XorOut);
}

/**
 * @brief 正向 CRC-16
 * @tparam Polynomial 多项式
 * @tparam Initial 寄存器初值
 * @tparam XorOut 结果异或值
 * @param data 待校验数据
 * @param initial 本段寄存器的起点值
 * @return 校验值
 */
template <std::uint16_t Polynomial, std::uint16_t Initial, std::uint16_t XorOut = 0x0000>
constexpr std::uint16_t crc16_forward(core::ByteView data, std::uint16_t initial = Initial)
{
    std::uint16_t crc = initial;
    for (const std::byte raw : data)
    {
        crc ^= static_cast<std::uint16_t>(std::to_integer<std::uint8_t>(raw)) << 8;
        for (int bit = 0; bit < 8; ++bit)
        {
            crc = (crc & 0x8000U) ? static_cast<std::uint16_t>((crc << 1) ^ Polynomial)
                                  : static_cast<std::uint16_t>(crc << 1);
        }
    }
    return static_cast<std::uint16_t>(crc ^ XorOut);
}

/**
 * @brief 大疆电机与裁判系统使用的 CRC-8
 * @param data 待校验数据
 * @return 校验值
 * @note 反射,多项式 0x31,初值 0xFF。
 */
constexpr std::uint8_t crc8_dji(core::ByteView data)
{
    return crc8_reflected<0x31, 0xFF>(data, 0xFF);
}

/**
 * @brief CRC-16/MODBUS
 * @param data 待校验数据
 * @return 校验值
 * @note 反射,多项式 0x8005,初值 0xFFFF,标准校验值 0x4B37。
 */
constexpr std::uint16_t crc16_modbus(core::ByteView data)
{
    return crc16_reflected<0x8005, 0xFFFF>(data, 0xFFFF);
}

/**
 * @brief 反射式 CRC-32
 * @tparam Polynomial 多项式,按未反射形式给出,内部自行转换
 * @tparam Initial 寄存器初值
 * @tparam XorOut 结果异或值,在最后应用
 * @param data 待校验数据
 * @param initial 本段寄存器的起点值,用于分段累加
 * @return 校验值
 * @note XorOut 非零时不能把上一段的结果直接当作下一段的初值。
 */
template <std::uint32_t Polynomial, std::uint32_t Initial, std::uint32_t XorOut = 0x00000000U>
constexpr std::uint32_t crc32_reflected(core::ByteView data, std::uint32_t initial = Initial)
{
    constexpr std::uint32_t reflected_poly = detail::reflect32(Polynomial);
    std::uint32_t crc = initial;
    for (const std::byte raw : data)
    {
        crc ^= std::to_integer<std::uint8_t>(raw);
        for (int bit = 0; bit < 8; ++bit)
        {
            crc = (crc & 0x00000001U) ? ((crc >> 1) ^ reflected_poly) : (crc >> 1);
        }
    }
    return crc ^ XorOut;
}

/**
 * @brief 正向 CRC-32
 * @tparam Polynomial 多项式
 * @tparam Initial 寄存器初值
 * @tparam XorOut 结果异或值
 * @param data 待校验数据
 * @param initial 本段寄存器的起点值
 * @return 校验值
 */
template <std::uint32_t Polynomial, std::uint32_t Initial, std::uint32_t XorOut = 0x00000000U>
constexpr std::uint32_t crc32_forward(core::ByteView data, std::uint32_t initial = Initial)
{
    std::uint32_t crc = initial;
    for (const std::byte raw : data)
    {
        crc ^= static_cast<std::uint32_t>(std::to_integer<std::uint8_t>(raw)) << 24U;
        for (int bit = 0; bit < 8; ++bit)
        {
            crc = (crc & 0x80000000U) ? ((crc << 1) ^ Polynomial) : (crc << 1);
        }
    }
    return crc ^ XorOut;
}

/**
 * @brief 标准 CRC-32(ISO-HDLC,与 zlib / 以太网一致)
 * @param data 待校验数据
 * @return 校验值
 * @note 反射,多项式 0x04C11DB7(反射值 0xEDB88320),初值与结果异或均为 0xFFFFFFFF,
 *       标准校验值 0xCBF43926。
 */
constexpr std::uint32_t crc32(core::ByteView data)
{
    return crc32_reflected<0x04C11DB7U, 0xFFFFFFFFU, 0xFFFFFFFFU>(data, 0xFFFFFFFFU);
}

/**
 * @brief CRC-32/MPEG-2(宇树舵机协议使用)
 * @param data 待校验数据
 * @return 校验值
 * @note 正向,多项式 0x04C11DB7,初值 0xFFFFFFFF,无结果异或,标准校验值 0x0376E6E7。
 */
constexpr std::uint32_t crc32_mpeg2(core::ByteView data)
{
    return crc32_forward<0x04C11DB7U, 0xFFFFFFFFU>(data, 0xFFFFFFFFU);
}
}    // namespace unimux::algorithm
