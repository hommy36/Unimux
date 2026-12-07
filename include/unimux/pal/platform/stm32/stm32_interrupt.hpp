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
 * @file stm32_interrupt.hpp
 * @brief 提供 STM32 中断屏蔽与上下文判断工具。
 * @date 2026-12-05
 */
#pragma once
#include "unimux/pal/platform/stm32/stm32_series.hpp"
#include <cstdint>

namespace unimux::pal::stm32
{
/**
 * @brief 短暂关闭全部中断的 RAII 守卫
 * @details 用于保护与中断共享的索引或总线状态。构造时保存 PRIMASK 并关中断,
 *          析构时恢复。SPI 与 I2C 的提交路径从抢占总线一直持有到 DMA 启动,
 *          窗口内最多几百字节的拷贝。
 * @note 窗口内不得等待、不得阻塞:只允许寄存器写入、有界的内存拷贝与缓存维护。
 * @note 嵌套安全:内层再取一个掩码只会保存并恢复同一个 PRIMASK。
 */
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
 * @brief 判断当前是否处于中断 / 异常上下文
 * @details 只看「在不在中断里」,不含 PRIMASK / BASEPRI 屏蔽——那是
 *          is_blocking_forbidden_context() 的语义,两者不要混用。
 * @return true 在中断 / 异常里
 * @return false 在任务上下文
 */
[[nodiscard]] inline bool in_interrupt_context() noexcept
{
    return __get_IPSR() != 0U;
}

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
    if (in_interrupt_context())
    {
        return true;
    }

#if defined(__ARM_ARCH_6M__)
    return __get_PRIMASK() != 0U;
#else
    return __get_PRIMASK() != 0U || __get_BASEPRI() != 0U;
#endif
}
}    // namespace unimux::pal::stm32
