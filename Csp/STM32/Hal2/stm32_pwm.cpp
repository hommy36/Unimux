#include "STM32/Hal2/stm32_pwm.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

#if USE_HAL_TIM_MODULE
namespace unimux::csp::stm32
{
bool Stm32Pwm::set_duty_ratio(float ratio) noexcept
{
    if (!std::isfinite(ratio) || channel_ > HAL_TIM_CHANNEL_4)
    {
        return false;
    }
    const double period = static_cast<double>(HAL_TIM_GetPeriod(&tim_)) + 1.0;
    const auto pulse = std::min(period * std::clamp(ratio, 0.0f, 1.0f),
                                static_cast<double>(std::numeric_limits<std::uint32_t>::max()));
    return HAL_TIM_OC_SetCompareUnitPulse(&tim_, hal_tim_oc_channel_to_compare_unit(channel_),
                                          static_cast<std::uint32_t>(pulse)) == HAL_OK;
}

float Stm32Pwm::duty_ratio() const noexcept
{
    if (channel_ > HAL_TIM_CHANNEL_4)
    {
        return 0.0f;
    }
    const double period = static_cast<double>(HAL_TIM_GetPeriod(&tim_)) + 1.0;
    return static_cast<float>(
        HAL_TIM_OC_GetCompareUnitPulse(&tim_, hal_tim_oc_channel_to_compare_unit(channel_)) /
        period);
}

bool Stm32Pwm::start() noexcept
{
    if (channel_ > HAL_TIM_CHANNEL_4)
    {
        return false;
    }
    if (is_running())
    {
        return true;
    }
    if (HAL_TIM_OC_StartChannel(&tim_, channel_) != HAL_OK)
    {
        return false;
    }
    // HAL2 separates channel output from the shared timer counter.
    if (HAL_TIM_GetState(&tim_) == HAL_TIM_STATE_ACTIVE || HAL_TIM_Start(&tim_) == HAL_OK)
    {
        return true;
    }
    (void)HAL_TIM_OC_StopChannel(&tim_, channel_);
    return false;
}

void Stm32Pwm::stop() noexcept
{
    if (is_running())
    {
        (void)HAL_TIM_OC_StopChannel(&tim_, channel_);
    }
}

bool Stm32Pwm::is_running() const noexcept
{
    return channel_ <= HAL_TIM_CHANNEL_4 &&
           HAL_TIM_GetChannelState(&tim_, channel_) == HAL_TIM_OC_CHANNEL_STATE_ACTIVE;
}
}    // namespace unimux::csp::stm32
#endif
