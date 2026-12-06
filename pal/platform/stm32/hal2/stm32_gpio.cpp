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
#include "unimux/pal/platform/stm32/hal2/stm32_gpio.hpp"
#include "unimux/pal/platform/stm32/hal2/stm32_pin_map.hpp"
#include "unimux/core/assert.hpp"

#if USE_HAL_GPIO_MODULE
namespace unimux::pal::stm32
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

// HAL2 没有极低档,VeryLow 映射到最低可用档位。
hal_gpio_speed_freq_t speed_of(PinSpeed speed) noexcept
{
    switch (speed)
    {
        case PinSpeed::VeryLow:
        case PinSpeed::Low:
            return HAL_GPIO_SPEED_FREQ_LOW;
        case PinSpeed::Medium:
            return HAL_GPIO_SPEED_FREQ_MEDIUM;
        case PinSpeed::High:
            return HAL_GPIO_SPEED_FREQ_HIGH;
        case PinSpeed::VeryHigh:
            return HAL_GPIO_SPEED_FREQ_VERY_HIGH;
    }
    return HAL_GPIO_SPEED_FREQ_LOW;
}
}    // namespace

core::Status STM32GPIO::set_input(Pin pin, PinPull pull) noexcept
{
    if (!detail::to_hal2_port(pin))
    {
        return {core::StatusCode::InvalidArgument, core::Source::Pal};
    }
    hal_gpio_config_t config{};
    config.mode = HAL_GPIO_MODE_INPUT;
    config.pull = pull_of(pull);
    if (HAL_GPIO_Init(detail::to_hal2_port(pin), detail::to_pin_mask(pin), &config) != HAL_OK)
    {
        return {core::StatusCode::PlatformError, core::Source::Pal};
    }
    return core::Ok;
}

core::Status STM32GPIO::set_output(Pin pin, PinOutputType type, bool initial_high, PinSpeed speed) noexcept
{
    if (!detail::to_hal2_port(pin))
    {
        return {core::StatusCode::InvalidArgument, core::Source::Pal};
    }
    // 先把输出锁存器写成目标电平,再切到输出模式,避免切换瞬间产生毛刺。
    write(pin, initial_high);
    hal_gpio_config_t config{};
    config.mode = HAL_GPIO_MODE_OUTPUT;
    config.pull = HAL_GPIO_PULL_NO;
    config.output_type =
        type == PinOutputType::OpenDrain ? HAL_GPIO_OUTPUT_OPENDRAIN : HAL_GPIO_OUTPUT_PUSHPULL;
    config.speed = speed_of(speed);
    if (HAL_GPIO_Init(detail::to_hal2_port(pin), detail::to_pin_mask(pin), &config) != HAL_OK)
    {
        return {core::StatusCode::PlatformError, core::Source::Pal};
    }
    return core::Ok;
}

void STM32GPIO::write(Pin pin, bool high) noexcept
{
    const auto port = detail::to_hal2_port(pin);
    UNIMUX_ASSERT(port != 0);
    if (port)
    {
        HAL_GPIO_WritePin(port, detail::to_pin_mask(pin),
                          high ? HAL_GPIO_PIN_SET : HAL_GPIO_PIN_RESET);
    }
}

core::Result<bool> STM32GPIO::read(Pin pin) const noexcept
{
    const auto port = detail::to_hal2_port(pin);
    if (!port)
    {
        return core::Status{core::StatusCode::InvalidArgument, core::Source::Pal};
    }
    return HAL_GPIO_ReadPin(port, detail::to_pin_mask(pin)) == HAL_GPIO_PIN_SET;
}
}    // namespace unimux::pal::stm32
#endif
