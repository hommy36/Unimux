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
 * @file time.hpp
 * @brief 提供统一的时钟支持。
 * @date 2026-11-27
 */
#pragma once
#include <chrono>
#include <cstdint>
#include <limits>

namespace unimux::core
{
/**
 * @brief 系统单调时钟，微秒级计数
 */
struct SteadyClock
{
    using duration = std::chrono::microseconds;                           ///< 时间单位
    using rep = duration::rep;                                            ///< 时间单位的表示类型
    using period = duration::period;                                      ///< 时间单位的周期
    using time_point = std::chrono::time_point<SteadyClock, duration>;    ///< 时间点
    static constexpr bool is_steady = true;                               ///< 是否单调
};

using Duration = SteadyClock::duration;      ///< 时间长度，微秒
using TimePoint = SteadyClock::time_point;   ///< 时间点，微秒

// 短别名:core::ms{5} 等价于 std::chrono::milliseconds{5}
using sec = std::chrono::seconds;            ///< 秒，短别名
using ms = std::chrono::milliseconds;        ///< 毫秒，短别名
using us = std::chrono::microseconds;        ///< 微秒，短别名，与 core::Duration 是同一个类型

/**
 * @brief 检查时间戳是否过期
 * @param stamp 时间戳
 * @param now 当前时刻
 * @param max_age 最大允许年龄
 * @return true 过期 false 未过期
 */
constexpr bool is_stale(TimePoint stamp, TimePoint now, Duration max_age)
{
    return now < stamp || (now - stamp) > max_age;
}

/**
 * @brief 将微秒转换为毫秒,向上取整
 * @param duration_us 微秒时间
 * @return std::uint32_t 毫秒时间；上限约 49.7 天
 */
constexpr std::uint32_t to_ms(Duration duration_us) noexcept
{
    if (duration_us <= Duration::zero())
    {
        return 0;
    }
    // 在 uint32_t 范围内向上取整，超过上限则返回最大值
    const auto duration_ms = std::chrono::ceil<ms>(duration_us).count();
    if (duration_ms > static_cast<std::int64_t>(std::numeric_limits<std::uint32_t>::max()))
    {
        return std::numeric_limits<std::uint32_t>::max();
    }
    else
    {
        return duration_ms;
    }
}

/**
 * @brief 将毫秒转换为微秒
 * @param duration_ms 毫秒时间
 * @return Duration 微秒时间
 */
constexpr Duration from_ms(std::uint32_t duration_ms) noexcept
{
    return std::chrono::milliseconds{duration_ms};
}
}    // namespace unimux::core
