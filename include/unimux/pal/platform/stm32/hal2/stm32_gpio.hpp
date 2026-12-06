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
#include "unimux/pal/ports/gpio.hpp"
#include "unimux/pal/platform/stm32/hal2/stm32_hal.hpp"

#if USE_HAL_GPIO_MODULE
namespace unimux::pal::stm32
{
// STM32 GPIO 端口。构造前由板级初始化开启对应端口时钟。
class STM32GPIO final : public pal::GPIO
{
public:
    [[nodiscard]] core::Status set_input(Pin pin, PinPull pull) noexcept override;
    [[nodiscard]] core::Status set_output(Pin pin, PinOutputType type, bool initial_high = false,
                                           PinSpeed speed = PinSpeed::Low) noexcept override;
    void write(Pin pin, bool high) noexcept override;
    [[nodiscard]] core::Result<bool> read(Pin pin) const noexcept override;
};
}    // namespace unimux::pal::stm32
#endif
