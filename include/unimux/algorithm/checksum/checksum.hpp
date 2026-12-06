/**
================================================================================

          ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
          ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
          ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
          ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
          ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
           ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
last update: 2026-12-06
================================================================================
 * @brief 校验算法:累加和、异或校验、奇偶校验位与 CRC-8 / CRC-16。
================================================================================
 */
#pragma once
#include "unimux/core/bytes.hpp"
#include <bit>
#include <cstddef>
#include <cstdint>

namespace unimux::algorithm
{
// ---- 和校验 ----
// 8 位和校验:累加和与异或校验。适合短帧,检错能力弱于 CRC。

// 各字节相加取低 8 位。
// Nooploop ToF 等简单协议使用该方式,只防偶发位错。
constexpr std::uint8_t sum8(core::ByteView data, std::uint8_t initial = 0x00)
{
    std::uint8_t sum = initial;
    for (const std::byte raw : data)
    {
        sum = static_cast<std::uint8_t>(sum + std::to_integer<std::uint8_t>(raw));
    }
    return sum;
}

// 各字节逐次异或,初值通常为 0。
constexpr std::uint8_t xor8(core::ByteView data, std::uint8_t initial = 0x00)
{
    std::uint8_t result = initial;
    for (const std::byte raw : data)
    {
        result ^= std::to_integer<std::uint8_t>(raw);
    }
    return result;
}

// ---- 奇偶校验 ----
// 奇偶校验位:统计数据中 1 的个数,只能发现奇数个位错。

// 数据中 1 的个数,奇偶校验的基础。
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

// 偶校验位:把这个 0/1 追加到数据末尾后,整段的 1 的个数为偶数。
constexpr std::uint8_t even_parity_bit(core::ByteView data)
{
    return static_cast<std::uint8_t>(count_ones(data) & 1U);
}

// 奇校验位:追加后整段 1 的个数为奇数。
constexpr std::uint8_t odd_parity_bit(core::ByteView data)
{
    return static_cast<std::uint8_t>(1U - (count_ones(data) & 1U));
}

// ---- CRC ----
// CRC 校验。参数模型由调用方给出,常用模型在文件末尾提供具名函数。

namespace detail
{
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
}    // namespace detail

// ---- CRC-8 ----
// Polynomial 按未反射形式给出,反射版本在内部转换。
// initial 是寄存器初值,可用于分段累加;XorOut 在最后应用,
// 因此 XorOut 非零时不能把上一段结果直接当作下一段初值。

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

// ---- CRC-16 ----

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

// ---- 常用模型 ----

// DJI 电机与裁判系统:反射,多项式 0x31,初值 0xFF
constexpr std::uint8_t crc8_dji(core::ByteView data)
{
    return crc8_reflected<0x31, 0xFF>(data, 0xFF);
}

// CRC-16/MODBUS:反射,多项式 0x8005,初值 0xFFFF,校验值 0x4B37
constexpr std::uint16_t crc16_modbus(core::ByteView data)
{
    return crc16_reflected<0x8005, 0xFFFF>(data, 0xFFFF);
}
}    // namespace unimux::algorithm
