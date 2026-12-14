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
 * @brief 提供显示设备通用的点阵字库、Unicode 索引字库与 UTF-8 解码工具。
 * @date 2026-12-14
 * @details 本头文件只定义描述符、查表方法与 UTF-8 解码器,不包含任何点阵数组数据,
 *          零 Flash 开销;各显示驱动与上层绘制器均通过字库描述符与字体数据解耦。
 */
#pragma once
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

namespace unimux::device
{
/// UTF-8 解码失败时的替换码点(U+FFFD)
inline constexpr char32_t UTF8_REPLACEMENT_CHAR = U'\uFFFD';

/**
 * @brief 单色点阵(字模或位图)的字节排布方式
 */
enum class BitmapFontLayout : std::uint8_t
{
    ColumnMajorLSB,    ///< 列行式,每列向上取整 ceil(height/8) 字节,低位在上方像素(SSD1306/SH1106 页扫描原生格式)
    RowMajorMSB,       ///< 行列式,每行向上取整 ceil(width/8) 字节,高位在左侧像素(常见 C 数组取模格式)
};

/**
 * @brief 从 UTF-8 字符串当前位置解码下一个 Unicode 码点并推进索引
 * @param text UTF-8 文本视图
 * @param index 当前字节偏移,函数返回时自动推进到下一字符起始位置
 * @return 解码得到的 Unicode 码点;若 index 已到达末尾返回 0;
 *         若遇到非法或截断的 UTF-8 序列则返回 UTF8_REPLACEMENT_CHAR 并推进 1 字节
 */
[[nodiscard]] constexpr char32_t decode_utf8_next(std::string_view text,
                                                  std::size_t &index) noexcept
{
    if (index >= text.size())
    {
        return 0U;
    }

    const auto b0 = static_cast<std::uint8_t>(text[index]);
    if (b0 < 0x80U)
    {
        ++index;
        return static_cast<char32_t>(b0);
    }

    if ((b0 & 0xE0U) == 0xC0U)
    {
        if (b0 >= 0xC2U && index + 1U < text.size())
        {
            const auto b1 = static_cast<std::uint8_t>(text[index + 1U]);
            if ((b1 & 0xC0U) == 0x80U)
            {
                index += 2U;
                return static_cast<char32_t>(
                    (static_cast<std::uint32_t>(b0 & 0x1FU) << 6U) |
                    static_cast<std::uint32_t>(b1 & 0x3FU));
            }
        }
        ++index;
        return UTF8_REPLACEMENT_CHAR;
    }

    if ((b0 & 0xF0U) == 0xE0U)
    {
        if (index + 2U < text.size())
        {
            const auto b1 = static_cast<std::uint8_t>(text[index + 1U]);
            const auto b2 = static_cast<std::uint8_t>(text[index + 2U]);
            if ((b1 & 0xC0U) == 0x80U && (b2 & 0xC0U) == 0x80U)
            {
                const std::uint32_t cp =
                    (static_cast<std::uint32_t>(b0 & 0x0FU) << 12U) |
                    (static_cast<std::uint32_t>(b1 & 0x3FU) << 6U) |
                    static_cast<std::uint32_t>(b2 & 0x3FU);
                if (cp >= 0x0800U && (cp < 0xD800U || cp > 0xDFFFU))
                {
                    index += 3U;
                    return static_cast<char32_t>(cp);
                }
            }
        }
        ++index;
        return UTF8_REPLACEMENT_CHAR;
    }

    if ((b0 & 0xF8U) == 0xF0U)
    {
        if (b0 <= 0xF4U && index + 3U < text.size())
        {
            const auto b1 = static_cast<std::uint8_t>(text[index + 1U]);
            const auto b2 = static_cast<std::uint8_t>(text[index + 2U]);
            const auto b3 = static_cast<std::uint8_t>(text[index + 3U]);
            if ((b1 & 0xC0U) == 0x80U && (b2 & 0xC0U) == 0x80U &&
                (b3 & 0xC0U) == 0x80U)
            {
                const std::uint32_t cp =
                    (static_cast<std::uint32_t>(b0 & 0x07U) << 18U) |
                    (static_cast<std::uint32_t>(b1 & 0x3FU) << 12U) |
                    (static_cast<std::uint32_t>(b2 & 0x3FU) << 6U) |
                    static_cast<std::uint32_t>(b3 & 0x3FU);
                if (cp >= 0x10000U && cp <= 0x10FFFFU)
                {
                    index += 4U;
                    return static_cast<char32_t>(cp);
                }
            }
        }
        ++index;
        return UTF8_REPLACEMENT_CHAR;
    }

    ++index;
    return UTF8_REPLACEMENT_CHAR;
}

/**
 * @brief 连续编码区间的等宽点阵字库描述符(如 ASCII 字体)
 */
struct BitmapFont
{
    std::uint8_t width{0U};                                      ///< 单字宽度(像素)
    std::uint8_t height{0U};                                     ///< 单字高度(像素)
    std::uint8_t first_char{0x20U};                              ///< 起始字符编码
    std::uint8_t last_char{0x7EU};                               ///< 结束字符编码(含)
    std::uint16_t bytes_per_glyph{0U};                           ///< 单个字模占用的字节数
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

/**
 * @brief 基于升序 Unicode 码点索引表的点阵字库描述符(用于中文/多语言字库)
 * @details codepoints 为严格升序排列的 BMP 码点数组(0x0000..0xFFFF),
 *          通过二分查找 O(log N) 定位字模下标,可附带可选半角 ASCII 回退字库实现中英混排。
 */
struct UnicodeBitmapFont
{
    std::uint8_t width{0U};                                      ///< 全角字符宽度(像素)
    std::uint8_t height{0U};                                     ///< 全角字符高度(像素)
    std::uint16_t bytes_per_glyph{0U};                           ///< 单个字模占用的字节数
    BitmapFontLayout layout{BitmapFontLayout::ColumnMajorLSB};   ///< 点阵排布方式
    const std::uint16_t *codepoints{nullptr};                    ///< 严格升序排列的 Unicode 码点表
    std::size_t glyph_count{0U};                                 ///< 码点表与字模条目总数
    const std::uint8_t *data{nullptr};                           ///< 与 codepoints 一一对应的连续字模数据
    const BitmapFont *ascii_fallback{nullptr};                   ///< 可选半角 ASCII 字体(nullptr 则全部按码点表查)

    /**
     * @brief 检查 Unicode 字库描述符是否合法可用
     * @return true 码点表、字模数据、条数、尺寸与步长均合法
     */
    [[nodiscard]] constexpr bool is_valid() const noexcept
    {
        return data != nullptr && codepoints != nullptr && glyph_count > 0U &&
               width > 0U && height > 0U && bytes_per_glyph > 0U;
    }

    /**
     * @brief 二分查找指定 Unicode 码点的只读字模字节切片
     * @param codepoint Unicode 码点(目前索引 BMP 0x0000..0xFFFF)
     * @return 字模切片;未收录或描述符无效时返回空 span
     */
    [[nodiscard]] constexpr std::span<const std::uint8_t> glyph(char32_t codepoint) const noexcept
    {
        if (!is_valid() || codepoint > 0xFFFFU)
        {
            return {};
        }

        const auto target = static_cast<std::uint16_t>(codepoint);
        std::size_t low = 0U;
        std::size_t high = glyph_count;
        while (low < high)
        {
            const std::size_t mid = low + (high - low) / 2U;
            const std::uint16_t cur = codepoints[mid];
            if (cur == target)
            {
                const std::size_t offset = mid * static_cast<std::size_t>(bytes_per_glyph);
                return {data + offset, bytes_per_glyph};
            }
            if (cur < target)
            {
                low = mid + 1U;
            }
            else
            {
                high = mid;
            }
        }
        return {};
    }
};
}    // namespace unimux::device
