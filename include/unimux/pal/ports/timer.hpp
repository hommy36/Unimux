/**
================================================================================

          ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
          ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
          ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
          ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
          ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
           ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
last update: 2026-12-07
================================================================================
 * @brief 提供公共硬件定时器端口接口。
================================================================================
 */
/**
 * @file timer.hpp
 * @brief 提供公共硬件定时器端口接口。
 * @note 存在的理由:1 kHz 控制环靠 RTOS tick 唤醒时抖动受 tick 限制(1 kHz tick 下没有余量);
 *       硬件定时器 + 高优先级更新中断是机器人控制的常规做法,框架应该提供而不是让每个工程
 *       自己去摸 TIM。不上 RTOS 的裸机工程也用它做周期基准。
 */
#pragma once
#include "unimux/core/callback.hpp"
#include "unimux/core/status.hpp"
#include "unimux/core/time.hpp"

namespace unimux::pal
{
/**
 * @brief 硬件定时器周期中断端口
 * @note 只负责「按固定周期触发回调」,不负责 PWM 输出(那是 PWMPort)也不负责计时读秒
 *       (那是 ClockPort)。
 */
class TimerPort
{
public:
    /**
     * @brief 周期中断回调
     * @note in_isr 由后端现场判定,不硬编码;签名带 noexcept,异常穿过中断边界没有兜底。
     * @note 回调在后端的临界区外触发,因此可能被更高优先级中断重入;目标必须可重入。
     */
    using Callback = core::Callback<void(bool in_isr) noexcept>;

    virtual ~TimerPort() = default;

    /**
     * @brief 以 period 为周期启动更新中断
     * @note 周期由后端换算成重装值;超出硬件能表达的范围内时返回 OutOfRange,
     *       不要静默钳位到边界值(那会让控制环的节拍悄悄变成别的值)。
     * @param period 周期
     * @return core::Status 状态
     */
    [[nodiscard]] virtual core::Status start(core::Duration period) noexcept = 0;

    /**
     * @brief 停止周期中断
     * @return core::Status 状态
     */
    [[nodiscard]] virtual core::Status stop() noexcept
    {
        return {core::StatusCode::Unsupported, core::Source::Pal};
    }

    /**
     * @brief 绑定周期回调
     * @note 运行期改绑由后端保证安全:改绑与触发不会互相看到半份回调,
     *       旧回调可能仍在执行最后一次调用。
     * @param callback 回调,空回调表示不通知
     */
    virtual void set_callback(Callback callback) noexcept
    {
        (void)callback;
    }

    /**
     * @brief 定时器是否在产生周期中断
     * @return true 在运行
     * @return false 未启动
     */
    [[nodiscard]] virtual bool is_running() const noexcept
    {
        return false;
    }
};
}    // namespace unimux::pal
