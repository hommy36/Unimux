/**
================================================================================

          ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
          ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
          ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
          ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
          ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
           ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
last update: 2026-12-06
================================================================================
 * @brief 提供公共看门狗端口接口。
================================================================================
 */
/**
 * @file watchdog.hpp
 * @brief 提供公共看门狗端口接口。
 * @note 独立看门狗(IWDG)的计数器不可读,所以契约只给 init / kick / is_running,
 *       没有 has_expired():「是否已到期」只有窗口看门狗这类硬件能回答。
 */
#pragma once
#include "unimux/core/status.hpp"
#include "unimux/core/time.hpp"

namespace unimux::pal
{
/**
 * @brief 看门狗端口
 * @note 典型用法:启动时 init(超时),之后在主循环里周期性 kick();
 *       一旦主循环卡死,超时后硬件复位。
 */
class WatchdogPort
{
public:
    virtual ~WatchdogPort() = default;

    /**
     * @brief 启动看门狗
     * @note timeout 是「多久不喂狗就复位」的上限,由后端换算成硬件重装值。
     * @param timeout 超时时间
     * @return core::Status 状态
     */
    [[nodiscard]] virtual core::Status init(core::Duration timeout) noexcept = 0;

    /**
     * @brief 喂狗(重装计数器)
     * @return core::Status 状态
     */
    [[nodiscard]] virtual core::Status kick() noexcept = 0;

    /**
     * @brief 看门狗是否在运行
     * @return true 在运行
     * @return false 未启动
     */
    [[nodiscard]] virtual bool is_running() const noexcept = 0;
};
}    // namespace unimux::pal
