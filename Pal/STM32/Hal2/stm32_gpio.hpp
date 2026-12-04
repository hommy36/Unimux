/**
================================================================================

          ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
          ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
          ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
          ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
          ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
           ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝

last update: 2026-12-01
================================================================================
 * @brief 提供 STM32 HAL2 GPIO 的具体实现。
================================================================================
 */
#pragma once
#include "Ports/gpio.hpp"
#include "STM32/Hal2/stm32_hal.hpp"

#if USE_HAL_GPIO_MODULE
namespace unimux::csp::stm32
{
// STM32 GPIO 端口。构造前由板级初始化开启对应端口时钟。
class Stm32Gpio final : public csp::Gpio
{
public:
    bool set_input(Pin pin, PinPull pull) noexcept override;
    bool set_output(Pin pin, PinOutputType type, bool initial_high = false,
                    PinSpeed speed = PinSpeed::Low) noexcept override;
    void write(Pin pin, bool high) noexcept override;
    std::optional<bool> read(Pin pin) const noexcept override;
};
}    // namespace unimux::csp::stm32
#endif
