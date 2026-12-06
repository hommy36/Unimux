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
 * @brief 提供 STM32 HAL2 引脚编码到 HAL 句柄的转换。
================================================================================
 */
#pragma once
#include "unimux/pal/platform/stm32/hal2/stm32_hal.hpp"
#include "unimux/pal/platform/stm32/stm32_pin_codec.hpp"

#if USE_HAL_GPIO_MODULE
namespace unimux::pal::stm32::detail
{
// HAL2 的 GPIO 句柄是端口基地址枚举,与经典 HAL 的 GPIO_TypeDef* 不是同一类型。
inline hal_gpio_t to_hal2_port(Pin pin) noexcept
{
    if (pin.raw > MAX_PIN.raw)
    {
        return static_cast<hal_gpio_t>(0);
    }

    switch (pin_port(pin))
    {
        case Port::A:
            return static_cast<hal_gpio_t>(reinterpret_cast<std::uintptr_t>(GPIOA));
#if defined(GPIOB)
        case Port::B:
            return static_cast<hal_gpio_t>(reinterpret_cast<std::uintptr_t>(GPIOB));
#endif
#if defined(GPIOC)
        case Port::C:
            return static_cast<hal_gpio_t>(reinterpret_cast<std::uintptr_t>(GPIOC));
#endif
#if defined(GPIOD)
        case Port::D:
            return static_cast<hal_gpio_t>(reinterpret_cast<std::uintptr_t>(GPIOD));
#endif
#if defined(GPIOE)
        case Port::E:
            return static_cast<hal_gpio_t>(reinterpret_cast<std::uintptr_t>(GPIOE));
#endif
#if defined(GPIOF)
        case Port::F:
            return static_cast<hal_gpio_t>(reinterpret_cast<std::uintptr_t>(GPIOF));
#endif
#if defined(GPIOG)
        case Port::G:
            return static_cast<hal_gpio_t>(reinterpret_cast<std::uintptr_t>(GPIOG));
#endif
#if defined(GPIOH)
        case Port::H:
            return static_cast<hal_gpio_t>(reinterpret_cast<std::uintptr_t>(GPIOH));
#endif
#if defined(GPIOI)
        case Port::I:
            return static_cast<hal_gpio_t>(reinterpret_cast<std::uintptr_t>(GPIOI));
#endif
#if defined(GPIOJ)
        case Port::J:
            return static_cast<hal_gpio_t>(reinterpret_cast<std::uintptr_t>(GPIOJ));
#endif
#if defined(GPIOK)
        case Port::K:
            return static_cast<hal_gpio_t>(reinterpret_cast<std::uintptr_t>(GPIOK));
#endif
        default:
            return static_cast<hal_gpio_t>(0);
    }
}
}    // namespace unimux::pal::stm32::detail
#endif
