#!/usr/bin/env python3
"""
Unimux 点阵字库生成工具 (支持等宽 ASCII 与 UTF-8/Unicode 中文字库)

用法示例:
1. 生成 16x16 GB2312 一级常用字库 + 常用中文标点(.hpp + .cpp):
   python tools/gen_font.py --mode unicode --preset gb2312-l1 \
       --font C:/Windows/Fonts/simsun.ttc --font-size 16 --width 16 --height 16 \
       --symbol FONT_CN_16X16 --ascii-fallback FONT_8X16 \
       --ascii-fallback-header unimux/device/display/font_8x16.hpp \
       --out-hpp include/unimux/device/display/font_cn_16x16.hpp \
       --out-cpp device/display/font_cn_16x16.cpp

2. 按业务实际字符串生成超轻子集单头文件(仅占几百~几千字节 Flash):
   python tools/gen_font.py --mode unicode --text "底盘功率电压电流温度正常异常" \
       --font C:/Windows/Fonts/simsun.ttc --font-size 12 --width 12 --height 12 --y-offset -1 \
       --symbol FONT_MY_UI --ascii-fallback FONT_6X12 \
       --ascii-fallback-header unimux/device/display/font_6x12.hpp \
       --header-only --out-hpp my_ui_font.hpp
"""

from __future__ import annotations

import argparse
from pathlib import Path
from typing import Iterable

from PIL import Image, ImageDraw, ImageFont

UNIMUX_BANNER = """// ================================================================================
//
//           ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
//           ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
//           ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
//           ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
//           ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
//            ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
//
// ================================================================================
"""

# 常用中文标点与电控工程单位符号
CJK_COMMON_SYMBOLS = (
    "、。，；：？！“”‘’（）【】《》—…·"
    "℃±°×÷Ωμ"
)


def gb2312_level1_codepoints() -> list[int]:
    """返回 GB2312 一级常用汉字 (3755 字) + 常用中文标点/工程符号的升序码点列表."""
    cps: set[int] = {ord(ch) for ch in CJK_COMMON_SYMBOLS}
    # GB2312 一级汉字区: 16~55 区 -> 区码 0xB0..0xD7, 位码 0xA1..0xFE; 55 区 0xFA..0xFE 为空
    for b1 in range(0xB0, 0xD8):
        for b2 in range(0xA1, 0xFF):
            if b1 == 0xD7 and b2 >= 0xFA:
                continue
            ch = bytes([b1, b2]).decode("gb2312")
            cps.add(ord(ch))
    return sorted(cps)


def collect_text_codepoints(text: str) -> list[int]:
    cps: set[int] = set()
    for ch in text:
        cp = ord(ch)
        if cp < 0x80 or cp > 0xFFFF or ch in ("\r", "\n"):
            continue
        cps.add(cp)
    return sorted(cps)


def render_glyph(
    font: ImageFont.FreeTypeFont,
    ch: str,
    width: int,
    height: int,
    x_offset: int,
    y_offset: int,
    layout: str,
) -> list[int]:
    """把单个字符渲染为单色点阵字节数组."""
    img = Image.new("1", (width, height), 0)
    draw = ImageDraw.Draw(img)
    draw.fontmode = "1"
    draw.text((x_offset, y_offset), ch, font=font, fill=1)

    pixels = img.load()
    out: list[int] = []
    if layout == "column":
        pages = (height + 7) // 8
        for x in range(width):
            for p in range(pages):
                byte = 0
                for b in range(8):
                    y = p * 8 + b
                    if y < height and pixels[x, y]:
                        byte |= 1 << b
                out.append(byte)
    else:
        bytes_per_row = (width + 7) // 8
        for y in range(height):
            for bx in range(bytes_per_row):
                byte = 0
                for b in range(8):
                    x = bx * 8 + b
                    if x < width and pixels[x, y]:
                        byte |= 0x80 >> b
                out.append(byte)
    return out


def format_hex_lines(data: Iterable[int], per_line: int = 16, indent: str = "    ") -> str:
    items = [f"0x{b:02X}U" for b in data]
    lines = []
    for i in range(0, len(items), per_line):
        lines.append(indent + ", ".join(items[i : i + per_line]) + ",")
    return "\n".join(lines)


def format_u16_lines(cps: list[int], per_line: int = 12, indent: str = "    ") -> str:
    items = [f"0x{cp:04X}U" for cp in cps]
    lines = []
    for i in range(0, len(items), per_line):
        lines.append(indent + ", ".join(items[i : i + per_line]) + ",")
    return "\n".join(lines)


def layout_enum(layout: str) -> str:
    return (
        "BitmapFontLayout::ColumnMajorLSB"
        if layout == "column"
        else "BitmapFontLayout::RowMajorMSB"
    )


def build_ascii_files(args: argparse.Namespace, font: ImageFont.FreeTypeFont) -> tuple[str, str]:
    bytes_per_glyph = (
        args.width * ((args.height + 7) // 8)
        if args.layout == "column"
        else args.height * ((args.width + 7) // 8)
    )
    all_bytes: list[int] = []
    for code in range(0x20, 0x7F):
        all_bytes.extend(
            render_glyph(font, chr(code), args.width, args.height, args.x_offset, args.y_offset, args.layout)
        )

    hpp_name = Path(args.out_hpp).name
    header_doc = (
        f"/**\n * @file {hpp_name}\n"
        f" * @brief 可选的 {args.width}x{args.height} 等宽 ASCII 点阵字体(由 tools/gen_font.py 自动生成)。\n"
        f" * @details 不引用时链接器会自动剔除,零 Flash 开销;总计 {len(all_bytes)} 字节。\n */\n"
    )

    if args.header_only:
        hpp = (
            UNIMUX_BANNER
            + header_doc
            + '#pragma once\n#include "unimux/device/display/bitmap_font.hpp"\n\n'
            + "namespace unimux::device\n{\n"
            + f"inline constexpr std::uint8_t {args.symbol}_DATA[{len(all_bytes)}] = {{\n"
            + format_hex_lines(all_bytes)
            + "\n};\n\n"
            + f"inline constexpr BitmapFont {args.symbol}{{\n"
            + f"    {args.width}U, {args.height}U, 0x20U, 0x7EU, {bytes_per_glyph}U,\n"
            + f"    {layout_enum(args.layout)}, {args.symbol}_DATA\n"
            + "};\n}    // namespace unimux::device\n"
        )
        return hpp, ""

    hpp = (
        UNIMUX_BANNER
        + header_doc
        + '#pragma once\n#include "unimux/device/display/bitmap_font.hpp"\n\n'
        + "namespace unimux::device\n{\n"
        + f"/// {args.width}x{args.height} 等宽 ASCII 点阵字库(0x20..0x7E, 共 95 字符, 占用约 {len(all_bytes)} B 只读 Flash)\n"
        + f"extern const BitmapFont {args.symbol};\n"
        + "}    // namespace unimux::device\n"
    )

    include_rel = args.hpp_include or f"unimux/device/display/{hpp_name}"
    cpp = (
        UNIMUX_BANNER
        + f'#include "{include_rel}"\n\n'
        + "namespace unimux::device\n{\nnamespace\n{\n"
        + f"constexpr std::uint8_t FONT_DATA[{len(all_bytes)}] = {{\n"
        + format_hex_lines(all_bytes)
        + "\n};\n}    // namespace\n\n"
        + f"const BitmapFont {args.symbol}{{\n"
        + f"    {args.width}U, {args.height}U, 0x20U, 0x7EU, {bytes_per_glyph}U,\n"
        + f"    {layout_enum(args.layout)}, FONT_DATA\n"
        + "};\n}    // namespace unimux::device\n"
    )
    return hpp, cpp


def build_unicode_files(
    args: argparse.Namespace, font: ImageFont.FreeTypeFont, codepoints: list[int]
) -> tuple[str, str]:
    bytes_per_glyph = (
        args.width * ((args.height + 7) // 8)
        if args.layout == "column"
        else args.height * ((args.width + 7) // 8)
    )
    all_bytes: list[int] = []
    for cp in codepoints:
        all_bytes.extend(
            render_glyph(font, chr(cp), args.width, args.height, args.x_offset, args.y_offset, args.layout)
        )

    total_kb = (len(codepoints) * 2 + len(all_bytes)) / 1024.0
    hpp_name = Path(args.out_hpp).name
    fallback_expr = f"&{args.ascii_fallback}" if args.ascii_fallback else "nullptr"
    fallback_inc = (
        f'#include "{args.ascii_fallback_header}"\n'
        if args.ascii_fallback and args.ascii_fallback_header
        else ""
    )

    header_doc = (
        f"/**\n * @file {hpp_name}\n"
        f" * @brief 可选的 {args.width}x{args.height} Unicode 点阵字库(由 tools/gen_font.py 自动生成)。\n"
        f" * @details 共收录 {len(codepoints)} 个字形(占约 {total_kb:.1f} KB 只读 Flash),不引用零 Flash 开销。\n */\n"
    )

    if args.header_only:
        hpp = (
            UNIMUX_BANNER
            + header_doc
            + '#pragma once\n#include "unimux/device/display/bitmap_font.hpp"\n'
            + fallback_inc
            + "\nnamespace unimux::device\n{\n"
            + f"inline constexpr std::uint16_t {args.symbol}_CODEPOINTS[{len(codepoints)}] = {{\n"
            + format_u16_lines(codepoints)
            + "\n};\n\n"
            + f"inline constexpr std::uint8_t {args.symbol}_DATA[{len(all_bytes)}] = {{\n"
            + format_hex_lines(all_bytes)
            + "\n};\n\n"
            + f"inline constexpr UnicodeBitmapFont {args.symbol}{{\n"
            + f"    {args.width}U, {args.height}U, {bytes_per_glyph}U,\n"
            + f"    {layout_enum(args.layout)}, {args.symbol}_CODEPOINTS, {len(codepoints)}U,\n"
            + f"    {args.symbol}_DATA, {fallback_expr}\n"
            + "};\n}    // namespace unimux::device\n"
        )
        return hpp, ""

    hpp = (
        UNIMUX_BANNER
        + header_doc
        + '#pragma once\n#include "unimux/device/display/bitmap_font.hpp"\n\n'
        + "namespace unimux::device\n{\n"
        + f"/// {args.width}x{args.height} Unicode 点阵字库(共 {len(codepoints)} 字, 占约 {total_kb:.1f} KB 只读 Flash)\n"
        + f"extern const UnicodeBitmapFont {args.symbol};\n"
        + "}    // namespace unimux::device\n"
    )

    include_rel = args.hpp_include or f"unimux/device/display/{hpp_name}"
    cpp = (
        UNIMUX_BANNER
        + f'#include "{include_rel}"\n'
        + fallback_inc
        + "\nnamespace unimux::device\n{\nnamespace\n{\n"
        + f"constexpr std::uint16_t CODEPOINTS[{len(codepoints)}] = {{\n"
        + format_u16_lines(codepoints)
        + "\n};\n\n"
        + f"constexpr std::uint8_t FONT_DATA[{len(all_bytes)}] = {{\n"
        + format_hex_lines(all_bytes)
        + "\n};\n}    // namespace\n\n"
        + f"const UnicodeBitmapFont {args.symbol}{{\n"
        + f"    {args.width}U, {args.height}U, {bytes_per_glyph}U,\n"
        + f"    {layout_enum(args.layout)}, CODEPOINTS, {len(codepoints)}U,\n"
        + f"    FONT_DATA, {fallback_expr}\n"
        + "};\n}    // namespace unimux::device\n"
    )
    return hpp, cpp


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="生成 Unimux 点阵字库头文件与数据源")
    parser.add_argument("--mode", choices=["ascii", "unicode"], required=True)
    parser.add_argument("--font", required=True, help="TTF/TTC/OTF 字体文件路径")
    parser.add_argument("--font-index", type=int, default=0, help="TTC 字体集索引")
    parser.add_argument("--font-size", type=int, default=0, help="字体渲染字号(默认等于 --height)")
    parser.add_argument("--width", type=int, required=True, help="输出单字宽度(像素)")
    parser.add_argument("--height", type=int, required=True, help="输出单字高度(像素)")
    parser.add_argument("--x-offset", type=int, default=0, help="水平绘制偏移(像素)")
    parser.add_argument("--y-offset", type=int, default=0, help="垂直绘制偏移(像素)")
    parser.add_argument("--layout", choices=["column", "row"], default="column")
    parser.add_argument("--preset", choices=["none", "gb2312-l1"], default="none")
    parser.add_argument("--text", default="", help="附加自定义字符串(按码点去重)")
    parser.add_argument("--text-file", default="", help="UTF-8 文本文件路径,提取其中所有非 ASCII 字符")
    parser.add_argument("--symbol", required=True, help="C++ 导出常量名")
    parser.add_argument("--ascii-fallback", default="", help="关联的半角 BitmapFont 变量名")
    parser.add_argument("--ascii-fallback-header", default="", help="半角字体头文件路径")
    parser.add_argument("--header-only", action="store_true", help="仅生成单个 inline constexpr 头文件")
    parser.add_argument("--hpp-include", default="", help=".cpp 中 include .hpp 的路径")
    parser.add_argument("--out-hpp", required=True, help="输出 .hpp 路径")
    parser.add_argument("--out-cpp", default="", help="输出 .cpp 路径(--header-only 时可不填)")
    return parser.parse_args()


def main() -> None:
    args = parse_args()
    if not args.header_only and not args.out_cpp:
        raise SystemExit("非 --header-only 模式必须指定 --out-cpp")

    font_size = args.font_size if args.font_size > 0 else args.height
    font = ImageFont.truetype(args.font, font_size, index=args.font_index)

    if args.mode == "ascii":
        hpp, cpp = build_ascii_files(args, font)
    else:
        cps: set[int] = set()
        if args.preset == "gb2312-l1":
            cps.update(gb2312_level1_codepoints())
        if args.text:
            cps.update(collect_text_codepoints(args.text))
        if args.text_file:
            cps.update(collect_text_codepoints(Path(args.text_file).read_text(encoding="utf-8")))
        if not cps:
            raise SystemExit("unicode 模式未收集到任何码点,请指定 --preset gb2312-l1 或 --text/--text-file")
        hpp, cpp = build_unicode_files(args, font, sorted(cps))

    out_hpp = Path(args.out_hpp)
    out_hpp.parent.mkdir(parents=True, exist_ok=True)
    out_hpp.write_text(hpp, encoding="utf-8")
    print(f"Generated {out_hpp}")

    if not args.header_only:
        out_cpp = Path(args.out_cpp)
        out_cpp.parent.mkdir(parents=True, exist_ok=True)
        out_cpp.write_text(cpp, encoding="utf-8")
        print(f"Generated {out_cpp}")


if __name__ == "__main__":
    main()
