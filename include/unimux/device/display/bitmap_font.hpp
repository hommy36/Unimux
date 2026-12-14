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
 * @file bitmap_font.hpp
 * @brief 提供显示设备通用的点阵字库与位图布局描述符。
 * @date 2026-12-14
 * @details 本头文件只定义描述符与字模查找方法,不包含任何点阵数组数据,
 *          零 Flash 开销;各显示驱动与上层绘制器均通过 BitmapFont 解耦字库数据。
 */
#pragma once
#include <cstdint>
#include <span>

namespace unimux::device
{
/**
 * @brief 单色点阵(字模或位图)的字节排布方式
 */
enum class BitmapFontLayout : std::uint8_t
{
    ColumnMajorLSB,    ///< 列行式,每列向上取整 ceil(height/8) 字节,低位在上方像素(SSD1306/SH1106 页扫描原生格式)
    RowMajorMSB,       ///< 行列式,每行向上取整 ceil(width/8) 字节,高位在左侧像素(常见 C 数组取模格式)
};

/**
 * @brief 等宽点阵字库描述符
 */
struct BitmapFont
{
    std::uint8_t width{0U};                                      ///< 单字宽度(像素)
    std::uint8_t height{0U};                                     ///< 单字高度(像素)
    std::uint8_t first_char{0x20U};                              ///< 起始字符编码
    std::uint8_t last_char{0x7EU};                               ///< 结束字符编码(含)
    std::uint8_t bytes_per_glyph{0U};                            ///< 单个字模占用的字节数
    BitmapFontLayout layout{BitmapFontLayout::ColumnMajorLSB};   ///< 点阵排布方式
    const std::uint8_t *data{nullptr};                           ///< 连续存放的字模数组指针

    /**
     * @brief 检查字库描述符是否合法可用
     * @return true 尺寸、编码区间、步长与数据指针均合法
     */
    [[nodiscard]] constexpr bool is_valid() const noexcept
    {
        return data != nullptr && width > 0U && height > 0U && bytes_per_glyph > 0U &&
               first_char <= last_char;
    }

    /**
     * @brief 查询指定字符的只读字模字节切片
     * @param ch 要查询的字符
     * @return 字模切片;描述符无效或字符越界时返回空 span
     */
    [[nodiscard]] constexpr std::span<const std::uint8_t> glyph(char ch) const noexcept
    {
        if (!is_valid())
        {
            return {};
        }
        const std::uint8_t code = static_cast<std::uint8_t>(ch);
        if (code < first_char || code > last_char)
        {
            return {};
        }
        const std::size_t offset =
            static_cast<std::size_t>(code - first_char) * bytes_per_glyph;
        return {data + offset, bytes_per_glyph};
    }
};
}    // namespace unimux::device
