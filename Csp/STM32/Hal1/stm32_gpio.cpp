#include "STM32/Hal1/stm32_gpio.hpp"
#include "STM32/Hal1/stm32_pin.hpp"
#include "assert.hpp"

namespace unimx::csp::stm32
{
namespace
{
std::uint32_t to_hal_output_mode(PinOutputType type) noexcept
{
    switch (type)
    {
        case PinOutputType::PushPull:
            return GPIO_MODE_OUTPUT_PP;
        case PinOutputType::OpenDrain:
            return GPIO_MODE_OUTPUT_OD;
    }
    return GPIO_MODE_OUTPUT_PP;
}

std::uint32_t to_hal_speed(PinSpeed speed) noexcept
{
    switch (speed)
    {
        case PinSpeed::Low:
            return GPIO_SPEED_FREQ_LOW;
        case PinSpeed::Medium:
            return GPIO_SPEED_FREQ_MEDIUM;
        case PinSpeed::High:
            return GPIO_SPEED_FREQ_HIGH;
        case PinSpeed::VeryHigh:
            return GPIO_SPEED_FREQ_VERY_HIGH;
    }
    return GPIO_SPEED_FREQ_LOW;
}
}    // namespace

bool Stm32Gpio::configure_input(Pin pin, PinPull pull) noexcept
{
    GPIO_TypeDef *port = detail::to_port(pin);
    if (port == nullptr)
    {
        return false;
    }

    GPIO_InitTypeDef init{};
    init.Pin = detail::to_pin_mask(pin);
    init.Mode = GPIO_MODE_INPUT;
    init.Pull = detail::to_hal_pull(pull);
    init.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(port, &init);
    return true;
}

bool Stm32Gpio::configure_output(Pin pin, PinOutputType type, PinSpeed speed) noexcept
{
    GPIO_TypeDef *port = detail::to_port(pin);
    if (port == nullptr)
    {
        return false;
    }

    GPIO_InitTypeDef init{};
    init.Pin = detail::to_pin_mask(pin);
    init.Mode = to_hal_output_mode(type);
    init.Pull = GPIO_NOPULL;
    init.Speed = to_hal_speed(speed);
    // 先清输出锁存器,重配后不会残留上一个状态的高电平。
    HAL_GPIO_WritePin(port, init.Pin, GPIO_PIN_RESET);
    HAL_GPIO_Init(port, &init);
    return true;
}

void Stm32Gpio::write(Pin pin, bool high) noexcept
{
    GPIO_TypeDef *port = detail::to_port(pin);
    UNIMX_ASSERT(port != nullptr);
    if (port == nullptr)
    {
        return;
    }
    HAL_GPIO_WritePin(port, detail::to_pin_mask(pin), high ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

bool Stm32Gpio::read(Pin pin, bool &high) const noexcept
{
    GPIO_TypeDef *port = detail::to_port(pin);
    if (port == nullptr)
    {
        return false;
    }
    high = HAL_GPIO_ReadPin(port, detail::to_pin_mask(pin)) == GPIO_PIN_SET;
    return true;
}
}    // namespace unimx::csp::stm32
