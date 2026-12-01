#pragma once
#include "time.hpp"
#include <cstdint>

// 单调时钟端口:提供上电后的时间与短延时。
// 时间只用于测量间隔,不表示日历时间;单位固定为微秒。
namespace unimux::csp
{
class Clock
{
public:
    virtual ~Clock() = default;

    // 当前时间,只增不减。允许在任务和中断中调用。
    virtual core::TimePoint now() noexcept = 0;

    // 忙等指定微秒数,不让出 CPU。
    // 仅启动和任务上下文调用;中断里只用于很短的硬件延时。
    virtual void delay_us(std::uint32_t microseconds) noexcept = 0;
};
}    // namespace unimux::csp
