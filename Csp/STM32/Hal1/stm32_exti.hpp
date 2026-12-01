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
 * @brief 提供 STM32 HAL1 EXTI 端口的具体实现。
================================================================================
 */
#pragma once
#include "Ports/exti.hpp"
#include <cstdint>

namespace unimux::csp::stm32
{
/**
 * @brief STM32 HAL1 的 EXTI 端口实现
 * @note 16 条 EXTI 线，同一条线只能绑定一个引脚
 */
class Stm32Exti final : public Exti
{
public:
    /**
     * @brief 绑定引脚中断,并把引脚配置为带中断的输入
     * @param pin 引脚
     * @param edge 触发边沿
     * @param pull 引脚上拉下拉模式
     * @param callback 回调函数
     * @return true 成功
     * @return false 失败
     */
    bool attach(Pin pin, Edge edge, PinPull pull, ExtiCallback callback) noexcept override;

    /**
     * @brief 解除绑定并恢复引脚状态
     * @param pin 引脚
     * @return true 成功
     * @return false 失败
     */
    bool detach(Pin pin) noexcept override;
};

/**
 * @brief 供hal回调入口使用
 * @param pin_mask 引脚掩码
 */
void dispatch_exti(std::uint16_t pin_mask) noexcept;
}    // namespace unimux::csp::stm32
