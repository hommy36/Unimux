/**
================================================================================

          ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
          ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
          ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
          ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
          ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
           ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
last update: 2026-11-27
================================================================================
 * @brief 提供统一的时钟支持。
================================================================================
 */
#pragma once
#include <chrono>
#include <cstdint>

namespace unimux::core
{
/**
 * @brief 系统单调时钟，微秒级计数
 */
struct SteadyClock
{
    using duration = std::chrono::microseconds;                           // 时间单位
    using rep = duration::rep;                                            // 时间单位的表示类型
    using period = duration::period;                                      // 时间单位的周期
    using time_point = std::chrono::time_point<SteadyClock, duration>;    // 时间点
    static constexpr bool is_steady = true;                               // 是否单调
};

using Duration = SteadyClock::duration;
using TimePoint = SteadyClock::time_point;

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
    return std::chrono::ceil<std::chrono::milliseconds>(duration_us).count();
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

// 短别名:core::ms{5} 等价于 std::chrono::milliseconds{5}
using sec = std::chrono::seconds;
using ms = std::chrono::milliseconds;
}    // namespace unimux::core
