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
 * @brief unimux 库文件:include/unimux/algorithm/checksum/parity.hpp
================================================================================
 */
#pragma once
#include "unimux/core/bytes.hpp"
#include <bit>
#include <cstddef>
#include <cstdint>

// 奇偶校验位:统计数据中 1 的个数,只能发现奇数个位错。
namespace unimux::algorithm
{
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
}    // namespace unimux::algorithm
