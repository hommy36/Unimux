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
 * @brief unimux 库文件:include/unimux/algorithm/checksum/sum.hpp
================================================================================
 */
#pragma once
#include "unimux/core/bytes.hpp"
#include <cstdint>

// 8 位和校验:累加和与异或校验。适合短帧,检错能力弱于 CRC。
namespace unimux::algorithm
{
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
}    // namespace unimux::algorithm
