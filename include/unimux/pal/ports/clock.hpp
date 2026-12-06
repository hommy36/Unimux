/**
================================================================================

          ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
          ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
          ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
          ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
          ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
           ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
last update: 2026-12-04
================================================================================
 * @brief 提供公共单调时钟端口接口。
================================================================================
 */
#pragma once
#include "unimux/core/status.hpp"
#include "unimux/core/time.hpp"
#include <cstdint>

// 单调时钟端口:提供上电后的时间与短延时。
// 时间只用于测量间隔,不表示日历时间;单位固定为微秒。
namespace unimux::pal
{
class Clock
{
public:
    virtual ~Clock() = default;

    /**
     * @brief 初始化时钟源
     * @note 与其它端口不同:时钟使能属于框架职责(CubeMX 不管 DWT),
     *       所以 Clock 的生命周期由本接口自己实现。
     * @return core::Status 状态
     */
    [[nodiscard]] virtual core::Status init() noexcept
    {
        return {core::StatusCode::Unsupported, core::Source::Pal};
    }

    /**
     * @brief 时钟源是否可用
     * @return true 可用
     * @return false 未初始化
     */
    [[nodiscard]] virtual bool is_ready() const noexcept
    {
        return false;
    }

    // 当前时间,只增不减。允许在任务和中断中调用。
    virtual core::TimePoint now() noexcept = 0;

    // 忙等指定微秒数,不让出 CPU。
    // 仅启动和任务上下文调用;中断里只用于很短的硬件延时。
    virtual void delay_us(std::uint32_t microseconds) noexcept = 0;
};
}    // namespace unimux::pal
