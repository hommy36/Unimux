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
 * @brief 提供 STM32 中断屏蔽与上下文判断工具。
================================================================================
 */
#pragma once
#include "Platform/STM32/stm32_series.hpp"
#include <cstdint>

namespace unimux::pal::stm32
{
// 短暂关闭全部中断,用于保护与中断共享的索引或总线状态。
// 只允许包住几条指令,不能嵌套长操作。
class InterruptMask
{
public:
    InterruptMask() noexcept
        : primask_{__get_PRIMASK()}
    {
        __disable_irq();
    }
    ~InterruptMask() noexcept
    {
        __set_PRIMASK(primask_);
    }

    InterruptMask(const InterruptMask &) = delete;
    InterruptMask &operator=(const InterruptMask &) = delete;

private:
    std::uint32_t primask_;
};

/**
 * @brief 判断当前是否处于不能做阻塞轮询的上下文
 * @details ISR 内、PRIMASK 关中断、或 BASEPRI 屏蔽了 SysTick 时都算。
 *          HAL_GetTick() 依赖 SysTick 递增,在上面这些上下文里超时循环永远不会退出。
 * @note M0/M0+ 没有 BASEPRI,PRIMASK 已经涵盖它的语义。
 * @return true 不能阻塞
 * @return false 可以阻塞
 */
[[nodiscard]] inline bool is_blocking_forbidden_context() noexcept
{
#if defined(__ARM_ARCH_6M__)
    if (__get_IPSR() != 0U || __get_PRIMASK() != 0U)
        return true;
#else
    if (__get_IPSR() != 0U || __get_PRIMASK() != 0U || __get_BASEPRI() != 0U)
        return true;
#endif
    return false;
}
}    // namespace unimux::pal::stm32
