#pragma once
#include "STM32/stm32_pin.hpp"

namespace unimx::csp::stm32
{
// 基于 HAL GPIO 的实现。引脚编号在运行期校验,端口不存在时返回 false。
class Stm32Gpio final : public Gpio
{
public:
    bool configure_input(Pin pin, PinPull pull) noexcept override;

    bool configure_output(Pin pin, PinOutputType type, PinSpeed speed) noexcept override;

    void write(Pin pin, bool high) noexcept override;

    bool read(Pin pin, bool &high) const noexcept override;
};
}    // namespace unimx::csp::stm32
