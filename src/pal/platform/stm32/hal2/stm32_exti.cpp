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
 * @brief 提供 STM32 HAL2 EXTI 端口的具体实现。
================================================================================
 */
#include "unimux/pal/platform/stm32/hal2/stm32_exti.hpp"
#include "unimux/pal/platform/stm32/hal2/stm32_gpio.hpp"
#include "unimux/pal/platform/stm32/hal2/stm32_pin_map.hpp"
#include "unimux/pal/platform/stm32/stm32_interrupt.hpp"
#include <algorithm>

#if USE_HAL_EXTI_MODULE && USE_HAL_GPIO_MODULE && USE_HAL_EXTI_REGISTER_CALLBACKS && \
    USE_HAL_EXTI_USER_DATA
namespace unimux::pal::stm32
{
STM32EXTI::STM32EXTI(std::span<hal_exti_handle_t *const> handles) noexcept
{
    for (auto *handle : handles)
    {
        if (!handle || HAL_EXTI_GetState(handle) == HAL_EXTI_STATE_RESET)
        {
            continue;
        }
        const auto instance = HAL_EXTI_GetInstance(handle);
        constexpr std::array ids{
            HAL_EXTI_LINE_0, HAL_EXTI_LINE_1, HAL_EXTI_LINE_2, HAL_EXTI_LINE_3,
            HAL_EXTI_LINE_4, HAL_EXTI_LINE_5, HAL_EXTI_LINE_6, HAL_EXTI_LINE_7,
            HAL_EXTI_LINE_8, HAL_EXTI_LINE_9, HAL_EXTI_LINE_10, HAL_EXTI_LINE_11,
            HAL_EXTI_LINE_12, HAL_EXTI_LINE_13, HAL_EXTI_LINE_14, HAL_EXTI_LINE_15};
        const auto it = std::find(ids.begin(), ids.end(), instance);
        if (it != ids.end())
        {
            lines_[it - ids.begin()].handle = handle;
        }
    }
}

STM32EXTI::~STM32EXTI()
{
    for (const auto &line : lines_)
    {
        if (line.callback.is_valid())
        {
            (void)detach(line.pin);
        }
    }
}

core::Status STM32EXTI::attach(Pin pin, Edge edge, PinPull pull, EXTICallback callback) noexcept
{
    constexpr std::array edges{HAL_EXTI_TRIGGER_RISING, HAL_EXTI_TRIGGER_FALLING,
                               HAL_EXTI_TRIGGER_RISING_FALLING};
    const auto edge_index = static_cast<std::size_t>(edge);
    if (!detail::to_hal2_port(pin) || !callback.is_valid() || edge_index >= edges.size())
    {
        return {core::StatusCode::InvalidArgument, core::Source::Pal};
    }
    auto &line = lines_[pin_number(pin)];
    const InterruptMask lock;
    if (!line.handle)
    {
        return {core::StatusCode::InvalidArgument, core::Source::Pal};
    }
    if (line.callback.is_valid() || HAL_EXTI_GetUserData(line.handle))
    {
        return {core::StatusCode::Busy, core::Source::Pal};
    }

    if (HAL_EXTI_GetState(line.handle) == HAL_EXTI_STATE_ACTIVE &&
        HAL_EXTI_Disable(line.handle) != HAL_OK)
    {
        return {core::StatusCode::PlatformError, core::Source::Pal};
    }
    STM32GPIO gpio;
    const hal_exti_config_t config{edges[edge_index], static_cast<hal_exti_gpio_port_t>(pin_port(pin))};
    UNIMUX_TRY(gpio.set_input(pin, pull));
    if (HAL_EXTI_SetConfig(line.handle, &config) != HAL_OK ||
        HAL_EXTI_RegisterTriggerCallback(line.handle,
                                         [](hal_exti_handle_t *handle, hal_exti_trigger_t)
                                         {
                                             if (auto *binding = static_cast<const Line *>(
                                                     HAL_EXTI_GetUserData(handle)))
                                             {
                                                 binding->callback(in_interrupt_context());
                                             }
                                         }) != HAL_OK)
    {
        return {core::StatusCode::PlatformError, core::Source::Pal};
    }

    line.pin = pin;
    line.callback = callback;
    HAL_EXTI_SetUserData(line.handle, &line);
    HAL_EXTI_ClearPending(line.handle, HAL_EXTI_TRIGGER_RISING_FALLING);
    if (HAL_EXTI_Enable(line.handle, HAL_EXTI_MODE_INTERRUPT) != HAL_OK)
    {
        HAL_EXTI_SetUserData(line.handle, nullptr);
        line.callback = nullptr;
        return {core::StatusCode::PlatformError, core::Source::Pal};
    }
    return core::Ok;
}

core::Status STM32EXTI::detach(Pin pin) noexcept
{
    const InterruptMask lock;
    auto &line = lines_[pin_number(pin)];
    if (!line.callback.is_valid() || line.pin != pin)
    {
        return {core::StatusCode::InvalidArgument, core::Source::Pal};
    }
    if (HAL_EXTI_Disable(line.handle) != HAL_OK)
    {
        return {core::StatusCode::PlatformError, core::Source::Pal};
    }

    HAL_EXTI_ClearPending(line.handle, HAL_EXTI_TRIGGER_RISING_FALLING);
    HAL_EXTI_SetUserData(line.handle, nullptr);
    line.callback = nullptr;
    hal_gpio_config_t analog{};
    analog.mode = HAL_GPIO_MODE_ANALOG;
    if (HAL_GPIO_Init(detail::to_hal2_port(pin), detail::to_pin_mask(pin), &analog) != HAL_OK)
    {
        return {core::StatusCode::PlatformError, core::Source::Pal};
    }
    return core::Ok;
}
}    // namespace unimux::pal::stm32
#endif
