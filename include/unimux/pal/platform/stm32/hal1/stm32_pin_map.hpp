/**
================================================================================

          ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
          ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
          ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
          ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
          ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
           ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
last update: 2026-12-03
================================================================================
 * @brief 提供 STM32 引脚编码到 HAL1 编码转换的具体实现。
================================================================================
 */
#pragma once
#include "unimux/pal/platform/stm32/hal1/stm32_hal.hpp"
#include "unimux/pal/platform/stm32/stm32_pin_codec.hpp"

// 经典 HAL 的引脚换算，Pin 编码 -> 端口寄存器基址
namespace unimux::pal::stm32::detail
{
/**
 * @brief 将 Pin 编码转换为对应的端口寄存器基址
 * @param pin Pin 编码
 * @return GPIO_TypeDef* 端口寄存器基址
 */
inline GPIO_TypeDef *to_port(Pin pin) noexcept
{
    if (pin.raw > MAX_PIN.raw)
    {
        return nullptr;
    }

    switch (pin_port(pin))
    {
        case Port::A:
            return GPIOA;
#if defined(GPIOB)
        case Port::B:
            return GPIOB;
#endif
#if defined(GPIOC)
        case Port::C:
            return GPIOC;
#endif
#if defined(GPIOD)
        case Port::D:
            return GPIOD;
#endif
#if defined(GPIOE)
        case Port::E:
            return GPIOE;
#endif
#if defined(GPIOF)
        case Port::F:
            return GPIOF;
#endif
#if defined(GPIOG)
        case Port::G:
            return GPIOG;
#endif
#if defined(GPIOH)
        case Port::H:
            return GPIOH;
#endif
#if defined(GPIOI)
        case Port::I:
            return GPIOI;
#endif
#if defined(GPIOJ)
        case Port::J:
            return GPIOJ;
#endif
#if defined(GPIOK)
        case Port::K:
            return GPIOK;
#endif
        default:
            return nullptr;
    }
}

/**
 * @brief 将 PinPull 枚举转换为对应的 HAL 枚举
 * @param pull PinPull 枚举
 * @return std::uint32_t HAL 枚举
 */
inline std::uint32_t to_hal_pull(PinPull pull) noexcept
{
    switch (pull)
    {
        case PinPull::None:
            return GPIO_NOPULL;
        case PinPull::Up:
            return GPIO_PULLUP;
        case PinPull::Down:
            return GPIO_PULLDOWN;
    }
    return GPIO_NOPULL;
}
}    // namespace unimux::pal::stm32::detail
