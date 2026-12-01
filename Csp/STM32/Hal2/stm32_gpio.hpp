#pragma once
#include "Ports/gpio.hpp"
#include "STM32/Hal2/stm32_hal.hpp"

#if USE_HAL_GPIO_MODULE
namespace unimx::csp::stm32
{
// STM32 GPIO 端口。构造前由板级初始化开启对应端口时钟。
class Stm32Gpio final : public csp::Gpio
{
public:
    bool configure_input(Pin pin, PinPull pull) noexcept override;
    bool configure_output(Pin pin, PinOutputType type, PinSpeed speed) noexcept override;
    void write(Pin pin, bool high) noexcept override;
    bool read(Pin pin, bool &high) const noexcept override;
};
}    // namespace unimx::csp::stm32
#endif
