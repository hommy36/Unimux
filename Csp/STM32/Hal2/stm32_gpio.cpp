#include "STM32/Hal2/stm32_gpio.hpp"
#include "STM32/Hal2/stm32_pin.hpp"
#include <array>

#if USE_HAL_GPIO_MODULE
namespace unimx::csp::stm32
{
namespace
{
hal_gpio_pull_t pull_of(PinPull pull) noexcept
{
    switch (pull)
    {
        case PinPull::Up:
            return HAL_GPIO_PULL_UP;
        case PinPull::Down:
            return HAL_GPIO_PULL_DOWN;
        default:
            return HAL_GPIO_PULL_NO;
    }
}
}    // namespace

bool Stm32Gpio::configure_input(Pin pin, PinPull pull) noexcept
{
    if (!detail::to_hal2_port(pin))
    {
        return false;
    }
    hal_gpio_config_t config{};
    config.mode = HAL_GPIO_MODE_INPUT;
    config.pull = pull_of(pull);
    return HAL_GPIO_Init(detail::to_hal2_port(pin), detail::to_pin_mask(pin), &config) == HAL_OK;
}

bool Stm32Gpio::configure_output(Pin pin, PinOutputType type, PinSpeed speed) noexcept
{
    constexpr std::array speeds{HAL_GPIO_SPEED_FREQ_LOW, HAL_GPIO_SPEED_FREQ_MEDIUM,
                                HAL_GPIO_SPEED_FREQ_HIGH, HAL_GPIO_SPEED_FREQ_VERY_HIGH};
    const auto index = static_cast<std::size_t>(speed);
    if (!detail::to_hal2_port(pin) || index >= speeds.size())
    {
        return false;
    }
    write(pin, false);
    hal_gpio_config_t config{};
    config.mode = HAL_GPIO_MODE_OUTPUT;
    config.pull = HAL_GPIO_PULL_NO;
    config.output_type =
        type == PinOutputType::OpenDrain ? HAL_GPIO_OUTPUT_OPENDRAIN : HAL_GPIO_OUTPUT_PUSHPULL;
    config.speed = speeds[index];
    return HAL_GPIO_Init(detail::to_hal2_port(pin), detail::to_pin_mask(pin), &config) == HAL_OK;
}

void Stm32Gpio::write(Pin pin, bool high) noexcept
{
    if (const auto port = detail::to_hal2_port(pin))
    {
        HAL_GPIO_WritePin(port, detail::to_pin_mask(pin),
                          high ? HAL_GPIO_PIN_SET : HAL_GPIO_PIN_RESET);
    }
}

bool Stm32Gpio::read(Pin pin, bool &high) const noexcept
{
    const auto port = detail::to_hal2_port(pin);
    if (!port)
    {
        return false;
    }
    high = HAL_GPIO_ReadPin(port, detail::to_pin_mask(pin)) == HAL_GPIO_PIN_SET;
    return true;
}
}    // namespace unimx::csp::stm32
#endif
