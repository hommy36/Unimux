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
 * @brief 提供 STM32 HAL1 GPIO 的具体实现。
================================================================================
 */
#include "unimux/pal/platform/stm32/hal1/stm32_gpio.hpp"
#include "unimux/pal/platform/stm32/hal1/stm32_pin_map.hpp"
#include "unimux/core/assert.hpp"

namespace unimux::pal::stm32
{
namespace
{
/**
 * @brief 转换输出类型为 HAL 的编码方式
 * @param type 输出类型
 * @return HAL::GPIO_MODE_OUTPUT_PP 输出模式
 */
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
/**
 * @brief 转换输出速度为 HAL 的编码方式
 * @param speed 输出速度
 * @return HAL::GPIO_SPEED_FREQ_LOW 输出速度
 */
std::uint32_t to_hal_speed(PinSpeed speed) noexcept
{
    switch (speed)
    {
#if defined(GPIO_SPEED_FREQ_VERY_LOW)
        case PinSpeed::VeryLow:
            return GPIO_SPEED_FREQ_VERY_LOW;
#endif
        case PinSpeed::Low:
            return GPIO_SPEED_FREQ_LOW;
        case PinSpeed::Medium:
            return GPIO_SPEED_FREQ_MEDIUM;
        case PinSpeed::High:
            return GPIO_SPEED_FREQ_HIGH;

#if defined(GPIO_SPEED_FREQ_VERY_HIGH)
        case PinSpeed::VeryHigh:
            return GPIO_SPEED_FREQ_VERY_HIGH;
#else
        case PinSpeed::VeryHigh:
            return GPIO_SPEED_FREQ_HIGH;
#endif
        default:
            return GPIO_SPEED_FREQ_LOW;
    }
    return GPIO_SPEED_FREQ_LOW;
}
/**
 * @brief 转换引脚状态为 HAL 的编码方式
 * @param high 引脚状态
 * @return GPIO_PinState HAL 的引脚电平枚举
 */
GPIO_PinState to_hal_level(bool high) noexcept
{
    return high ? GPIO_PIN_SET : GPIO_PIN_RESET;
}
}    // namespace

/**
 * @brief 设置引脚为输入模式
 * @param pin 引脚
 * @param pull 上下拉
 * @return core::Status 状态,引脚非法返回 InvalidArgument
 */
core::Status STM32GPIO::set_input(Pin pin, PinPull pull) noexcept
{
    GPIO_TypeDef *port = detail::to_port(pin);
    if (port == nullptr)
    {
        return {core::StatusCode::InvalidArgument, core::Source::Pal};
    }

    GPIO_InitTypeDef init{};
    init.Pin = detail::to_pin_mask(pin);      // 要初始化的引脚
    init.Mode = GPIO_MODE_INPUT;              // 输入模式
    init.Pull = detail::to_hal_pull(pull);    // 上下拉
    init.Speed = GPIO_SPEED_FREQ_LOW;         // 输出速度
    HAL_GPIO_Init(port, &init);
    return core::Ok;
}

/**
 * @brief 设置引脚为输出模式
 * @param pin 引脚
 * @param type 输出类型
 * @param speed 输出速度
 * @return core::Status 状态,引脚非法返回 InvalidArgument
 */
core::Status STM32GPIO::set_output(Pin pin, PinOutputType type, bool initial_high, PinSpeed speed) noexcept
{
    GPIO_TypeDef *port = detail::to_port(pin);
    if (port == nullptr)
    {
        return {core::StatusCode::InvalidArgument, core::Source::Pal};
    }

    GPIO_InitTypeDef init{};
    init.Pin = detail::to_pin_mask(pin);     // 要初始化的引脚
    init.Mode = to_hal_output_mode(type);    // 输出模式
    init.Pull = GPIO_NOPULL;                 // 无上拉下拉
    init.Speed = to_hal_speed(speed);        // 输出速度

    // 先把输出锁存器写成目标电平,再切到输出模式,避免切换瞬间产生毛刺。
    HAL_GPIO_WritePin(port, init.Pin, to_hal_level(initial_high));
    HAL_GPIO_Init(port, &init);
    return core::Ok;
}

/**
 * @brief 写引脚
 * @param pin 引脚
 * @param high 高电平
 */
void STM32GPIO::write(Pin pin, bool high) noexcept
{
    GPIO_TypeDef *port = detail::to_port(pin);
    UNIMUX_ASSERT(port != nullptr);
    if (port == nullptr)
    {
        return;
    }
    HAL_GPIO_WritePin(port, detail::to_pin_mask(pin), to_hal_level(high));
}

core::Result<bool> STM32GPIO::read(Pin pin) const noexcept
{
    GPIO_TypeDef *port = detail::to_port(pin);
    if (port == nullptr)
    {
        return core::Status{core::StatusCode::InvalidArgument, core::Source::Pal};
    }
    return HAL_GPIO_ReadPin(port, detail::to_pin_mask(pin)) == GPIO_PIN_SET;
}
}    // namespace unimux::pal::stm32
