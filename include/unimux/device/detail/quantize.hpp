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
 * @file quantize.hpp
 * @brief 设备层内部的定点量化工具。
 * @date 2026-12-08
 * @details 把浮点按量程量化成无符号整数、再反算回来。量程是型号相关的,所以留在设备层;
 *          字节序是通用问题,已经上移到 unimux/core/codec.hpp。
 * @note 不是对外契约:Device 层的公开头不 include 它,型号相关的常量也不放这里,
 *       那些属于各驱动自己的头文件。
 */
#pragma once
#include <cmath>
#include <cstdint>

namespace unimux::device::detail
{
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
    if (!std::isfinite(value))
    {
        value = (min_value <= 0.0f && max_value >= 0.0f) ? 0.0f : min_value;
    }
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
