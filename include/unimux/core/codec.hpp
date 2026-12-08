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
 * @file codec.hpp
 * @brief 提供字节序编解码工具。
 * @date 2026-12-08
 * @details 协议里反复出现的两件事之一:按字节序把字节拼成整数、把整数拆成字节。
 *          原来解码散在设备层、编码散在各驱动里,改一处不会影响另一处;这里收成一份。
 * @note 全部 constexpr、不做边界检查:调用方保证缓冲至少有对应字节数。
 *       这里只管字节序,不管协议语义与量程量化——量化在 device::detail 里。
 */
#pragma once
#include <cstdint>

namespace unimux::core
{
/**
 * @brief 按小端拼出 16 位无符号整数
 * @param data 至少 2 字节
 * @return 拼出的值
 */
constexpr std::uint16_t decode_u16_le(const std::uint8_t *data) noexcept
{
    return static_cast<std::uint16_t>(static_cast<std::uint16_t>(data[0]) |
                                      (static_cast<std::uint16_t>(data[1]) << 8U));
}

/**
 * @brief 按小端拼出 16 位有符号整数
 * @param data 至少 2 字节
 * @return 拼出的值,补码解释
 */
constexpr std::int16_t decode_i16_le(const std::uint8_t *data) noexcept
{
    return static_cast<std::int16_t>(decode_u16_le(data));
}

/**
 * @brief 按大端拼出 16 位无符号整数
 * @param data 至少 2 字节
 * @return 拼出的值
 */
constexpr std::uint16_t decode_u16_be(const std::uint8_t *data) noexcept
{
    return static_cast<std::uint16_t>(static_cast<std::uint16_t>(data[0]) << 8U | data[1]);
}

/**
 * @brief 按小端拼出 32 位无符号整数
 * @param data 至少 4 字节
 * @return 拼出的值
 */
constexpr std::uint32_t decode_u32_le(const std::uint8_t *data) noexcept
{
    return static_cast<std::uint32_t>(data[0]) |
           (static_cast<std::uint32_t>(data[1]) << 8U) |
           (static_cast<std::uint32_t>(data[2]) << 16U) |
           (static_cast<std::uint32_t>(data[3]) << 24U);
}

/**
 * @brief 按小端拼出 32 位有符号整数
 * @param data 至少 4 字节
 * @return 拼出的值,补码解释
 */
constexpr std::int32_t decode_i32_le(const std::uint8_t *data) noexcept
{
    return static_cast<std::int32_t>(decode_u32_le(data));
}

/**
 * @brief 按小端拼出 24 位无符号整数
 * @param data 至少 3 字节
 * @return 拼出的值,高位不展开符号
 * @note 测距这类只取正值的字段用它;需要负值时由调用方自己判最高位。
 */
constexpr std::uint32_t decode_u24_le(const std::uint8_t *data) noexcept
{
    return static_cast<std::uint32_t>(data[0]) |
           (static_cast<std::uint32_t>(data[1]) << 8U) |
           (static_cast<std::uint32_t>(data[2]) << 16U);
}

/**
 * @brief 按小端写入 16 位无符号整数
 * @param data 至少 2 字节
 * @param value 要写入的值
 */
constexpr void encode_u16_le(std::uint8_t *data, std::uint16_t value) noexcept
{
    data[0] = static_cast<std::uint8_t>(value & 0xFFU);
    data[1] = static_cast<std::uint8_t>((value >> 8U) & 0xFFU);
}

/**
 * @brief 按小端写入 16 位有符号整数
 * @param data 至少 2 字节
 * @param value 要写入的值,按补码写入
 */
constexpr void encode_i16_le(std::uint8_t *data, std::int16_t value) noexcept
{
    encode_u16_le(data, static_cast<std::uint16_t>(value));
}

/**
 * @brief 按大端写入 16 位无符号整数
 * @param data 至少 2 字节
 * @param value 要写入的值
 */
constexpr void encode_u16_be(std::uint8_t *data, std::uint16_t value) noexcept
{
    data[0] = static_cast<std::uint8_t>((value >> 8U) & 0xFFU);
    data[1] = static_cast<std::uint8_t>(value & 0xFFU);
}

/**
 * @brief 按小端写入 32 位无符号整数
 * @param data 至少 4 字节
 * @param value 要写入的值
 */
constexpr void encode_u32_le(std::uint8_t *data, std::uint32_t value) noexcept
{
    data[0] = static_cast<std::uint8_t>(value & 0xFFU);
    data[1] = static_cast<std::uint8_t>((value >> 8U) & 0xFFU);
    data[2] = static_cast<std::uint8_t>((value >> 16U) & 0xFFU);
    data[3] = static_cast<std::uint8_t>((value >> 24U) & 0xFFU);
}

/**
 * @brief 按小端写入 32 位有符号整数
 * @param data 至少 4 字节
 * @param value 要写入的值,按补码写入
 */
constexpr void encode_i32_le(std::uint8_t *data, std::int32_t value) noexcept
{
    encode_u32_le(data, static_cast<std::uint32_t>(value));
}
}    // namespace unimux::core
