// ================================================================================
//
//           ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
//           ██║   ██║  ████╗  ██║  ██║  ████║  ██║   ██║  ╚██╗██╔╝
//           ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
//           ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
//           ╚██████╔╝  ██║ ╚████║  ██║  ██║  ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
//            ╚═════╝   ╚═╝  ╚═══╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝  ╚═╝
//
// ================================================================================
/**
 * @file codec.hpp
 * @brief 设备层内部的字节序解码与定点量化工具。
 * @date 2026-12-07
 * @details 协议解析里反复出现两件事:按字节序把字节拼成整数,把浮点按量程量化成无符号整数
 *          再反算回来。原先每个驱动各写一份,同名不同义:达妙的量化带位宽参数并用 lround 取整,
 *          灵足的固定 16 位并用加 0.5 截断,字节解码在四个驱动里有四种名字与写法,
 *          改一处不会影响另一处。这里收成一份,驱动只 include 本头。
 * @note 不是对外契约:Device 层的公开头不 include 它,型号相关的常量也不放这里,
 *       那些属于各驱动自己的头文件。
 */
#pragma once
#include <cmath>
#include <cstdint>

namespace unimux::device::detail
{
/**
 * @brief 按小端拼出 16 位无符号整数
 * @param data 至少 2 字节
 * @return 拼出的值
 */
[[nodiscard]] constexpr std::uint16_t decode_u16_le(const std::uint8_t *data) noexcept
{
    return static_cast<std::uint16_t>(static_cast<std::uint16_t>(data[0]) |
                                      (static_cast<std::uint16_t>(data[1]) << 8U));
}

/**
 * @brief 按小端拼出 16 位有符号整数
 * @param data 至少 2 字节
 * @return 拼出的值,补码解释
 */
[[nodiscard]] constexpr std::int16_t decode_i16_le(const std::uint8_t *data) noexcept
{
    return static_cast<std::int16_t>(decode_u16_le(data));
}

/**
 * @brief 按大端拼出 16 位无符号整数
 * @param data 至少 2 字节
 * @return 拼出的值
 */
[[nodiscard]] constexpr std::uint16_t decode_u16_be(const std::uint8_t *data) noexcept
{
    return static_cast<std::uint16_t>(static_cast<std::uint16_t>(data[0]) << 8U | data[1]);
}

/**
 * @brief 按小端拼出 32 位无符号整数
 * @param data 至少 4 字节
 * @return 拼出的值
 */
[[nodiscard]] constexpr std::uint32_t decode_u32_le(const std::uint8_t *data) noexcept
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
[[nodiscard]] constexpr std::int32_t decode_i32_le(const std::uint8_t *data) noexcept
{
    return static_cast<std::int32_t>(decode_u32_le(data));
}

/**
 * @brief 按小端拼出 24 位无符号整数
 * @param data 至少 3 字节
 * @return 拼出的值,高位不展开符号
 * @note 测距这类只取正值的字段用它;需要负值时由调用方自己判最高位。
 */
[[nodiscard]] constexpr std::uint32_t decode_u24_le(const std::uint8_t *data) noexcept
{
    return static_cast<std::uint32_t>(data[0]) |
           (static_cast<std::uint32_t>(data[1]) << 8U) |
           (static_cast<std::uint32_t>(data[2]) << 16U);
}

/**
 * @brief 把浮点按量程量化成无符号整数
 * @param value 待量化的值,超出量程时钳位到边界
 * @param min_value 量程下限
 * @param max_value 量程上限
 * @param bits 量化位宽,决定满量程对应的原始值,有效范围 1 到 16
 * @return 量化后的整数值,四舍五入
 * @note 要求 max_value > min_value:span 为 0 时量化结果是 NaN,lround(NaN) 是未定义行为,
 *       调用方必须先校验量程(达妙与灵足都在 send() 里挡掉)。
 */
[[nodiscard]] inline std::uint16_t float_to_uint(float value, float min_value, float max_value,
                                                 std::uint8_t bits) noexcept
{
    if (value > max_value)
    {
        value = max_value;
    }
    else if (value < min_value)
    {
        value = min_value;
    }
    const float span = max_value - min_value;
    return static_cast<std::uint16_t>(
        std::lround((value - min_value) * static_cast<float>((1UL << bits) - 1U) / span));
}

/**
 * @brief float_to_uint 的逆运算
 * @param value 量化后的整数值
 * @param min_value 量程下限
 * @param max_value 量程上限
 * @param bits 量化位宽,与量化时一致,有效范围 1 到 16
 * @return 反算出的浮点值
 * @note 同样要求 max_value > min_value。
 */
[[nodiscard]] inline float uint_to_float(std::uint16_t value, float min_value, float max_value,
                                         std::uint8_t bits) noexcept
{
    const float span = max_value - min_value;
    return static_cast<float>(value) * span / static_cast<float>((1UL << bits) - 1U) + min_value;
}
}    // namespace unimux::device::detail
