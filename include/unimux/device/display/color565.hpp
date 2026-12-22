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
 * @file color565.hpp
 * @brief 提供显示设备通用的 RGB565 色彩类型、打包/字节序工具与常用调色板。
 * @date 2026-12-22
 * @details 纯头文件零开销实现,供 ST7789 及后续其他彩屏/AMOLED 驱动共用。
 */
#pragma once
#include <cstdint>

namespace unimux::device
{
/// 主机字节序 16 位 RGB565 色彩类型(R:5 G:6 B:5)
using Color565 = std::uint16_t;

/**
 * @brief 将 8 位 RGB 分量打包为 RGB565
 * @param r 红色分量(0..255)
 * @param g 绿色分量(0..255)
 * @param b 蓝色分量(0..255)
 * @return RGB565 颜色值
 */
[[nodiscard]] constexpr Color565 rgb565(std::uint8_t r, std::uint8_t g, std::uint8_t b) noexcept
{
    return static_cast<Color565>((static_cast<std::uint16_t>(r & 0xF8U) << 8U) |
                                 (static_cast<std::uint16_t>(g & 0xFCU) << 3U) |
                                 static_cast<std::uint16_t>(b >> 3U));
}

/**
 * @brief 交换 RGB565 高低字节(主机小端 <-> SPI 大端传输序)
 * @param color 输入颜色值
 * @return 字节交换后的 16 位值
 */
[[nodiscard]] constexpr std::uint16_t swap_bytes_565(Color565 color) noexcept
{
    return static_cast<std::uint16_t>((color << 8U) | (color >> 8U));
}

/// 常用 RGB565 调色板常量
namespace color565
{
inline constexpr Color565 BLACK = rgb565(0U, 0U, 0U);
inline constexpr Color565 WHITE = rgb565(255U, 255U, 255U);
inline constexpr Color565 RED = rgb565(255U, 0U, 0U);
inline constexpr Color565 GREEN = rgb565(0U, 255U, 0U);
inline constexpr Color565 BLUE = rgb565(0U, 0U, 255U);
inline constexpr Color565 YELLOW = rgb565(255U, 255U, 0U);
inline constexpr Color565 CYAN = rgb565(0U, 255U, 255U);
inline constexpr Color565 MAGENTA = rgb565(255U, 0U, 255U);
inline constexpr Color565 ORANGE = rgb565(255U, 165U, 0U);
inline constexpr Color565 PURPLE = rgb565(128U, 0U, 128U);
inline constexpr Color565 DARK_GRAY = rgb565(64U, 64U, 64U);
inline constexpr Color565 GRAY = rgb565(128U, 128U, 128U);
inline constexpr Color565 LIGHT_GRAY = rgb565(192U, 192U, 192U);
inline constexpr Color565 NAVY = rgb565(0U, 0U, 128U);
inline constexpr Color565 DARK_GREEN = rgb565(0U, 128U, 0U);
}    // namespace color565
}    // namespace unimux::device
