#pragma once
#include "STM32/Hal1/stm32_hal.hpp"
#include "STM32/stm32_pin.hpp"

// 经典 HAL 的引脚换算:Pin 编码 → 端口寄存器基址。
namespace unimux::csp::stm32::detail
{
inline GPIO_TypeDef *to_port(Pin pin) noexcept
{
    if (pin > MAX_PIN)
    {
        return nullptr;
    }

    switch (static_cast<Port>(pin >> 4U))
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
}    // namespace unimux::csp::stm32::detail
