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
 * @brief unimux 库文件:include/unimux/algorithm/checksum/crc.hpp
================================================================================
 */
#pragma once
#include "unimux/core/bytes.hpp"
#include <cstdint>

// CRC 校验。参数模型由调用方给出,常用模型在文件末尾提供具名函数。
namespace unimux::algorithm
{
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
