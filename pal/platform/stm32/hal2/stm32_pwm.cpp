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
 * @brief 提供 STM32 HAL2 PWM 端口的具体实现。
================================================================================
 */
#include "unimux/pal/platform/stm32/hal2/stm32_pwm.hpp"
#include "unimux/pal/platform/stm32/stm32_dcache.hpp"
#include "unimux/pal/platform/stm32/stm32_interrupt.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

#if USE_HAL_TIM_MODULE
namespace unimux::pal::stm32
{
std::uint32_t STM32PWM::compares_[MAX_STREAM];
bool STM32PWM::stream_busy_{false};

namespace
{
constexpr std::size_t MAX_CHANNELS = 4U;

std::size_t channel_index(hal_tim_channel_t channel) noexcept
{
    return static_cast<std::size_t>(channel);
}
}    // namespace

STM32PWM::STM32PWM(hal_tim_handle_t &tim, hal_tim_channel_t channel) noexcept
    : tim_(tim), channel_(channel)
{
    // 上电默认不输出有效电平，避免比较值寄存器残留未知占空比。
    (void)set_duty_ratio(0.0f);
}

std::uint32_t STM32PWM::compare_from_ratio(float ratio) const noexcept
{
    const std::uint32_t arr = HAL_TIM_GetPeriod(&tim_);
    const std::uint32_t max_ccr = (arr == 0xFFFFU) ? 0xFFFFU : 0xFFFFFFFFU;
    const double period = static_cast<double>(arr) + 1.0;
    const double pulse = period * static_cast<double>(ratio) + 0.5;
    if (pulse <= 0.0)
    {
        return 0U;
    }
    return static_cast<std::uint32_t>(
        std::min(pulse, static_cast<double>(max_ccr)));
}

core::Status STM32PWM::set_duty_ratio(float ratio) noexcept
{
    using core::Source;
    using core::StatusCode;

    if (!std::isfinite(ratio) || channel_index(channel_) >= MAX_CHANNELS)
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }
    const auto clamped = std::clamp(ratio, 0.0f, 1.0f);
    const hal_status_t status =
        HAL_TIM_OC_SetCompareUnitPulse(&tim_, hal_tim_oc_channel_to_compare_unit(channel_),
                                       compare_from_ratio(clamped));
    return status == HAL_OK
               ? core::Ok
               : core::Status{StatusCode::PlatformError, Source::Pal,
                              static_cast<std::uint16_t>(status)};
}

float STM32PWM::duty_ratio() const noexcept
{
    if (channel_index(channel_) >= MAX_CHANNELS)
    {
        return 0.0f;
    }
    const double period = static_cast<double>(HAL_TIM_GetPeriod(&tim_)) + 1.0;
    if (period <= 0.0)
    {
        return 0.0f;
    }
    return static_cast<float>(
        HAL_TIM_OC_GetCompareUnitPulse(&tim_, hal_tim_oc_channel_to_compare_unit(channel_)) /
        period);
}

core::Status STM32PWM::start() noexcept
{
    using core::Source;
    using core::StatusCode;

    if (channel_index(channel_) >= MAX_CHANNELS)
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }
    if (is_running())
    {
        return core::Ok;
    }
    hal_status_t status = HAL_TIM_OC_StartChannel(&tim_, channel_);
    if (status != HAL_OK)
    {
        return {StatusCode::PlatformError, Source::Pal, static_cast<std::uint16_t>(status)};
    }
    // HAL2 把通道输出和共享计数器分开管理。
    if (HAL_TIM_GetState(&tim_) != HAL_TIM_STATE_ACTIVE)
    {
        status = HAL_TIM_Start(&tim_);
        if (status != HAL_OK)
        {
            (void)HAL_TIM_OC_StopChannel(&tim_, channel_);
            return {StatusCode::PlatformError, Source::Pal, static_cast<std::uint16_t>(status)};
        }
    }
    is_running_ = true;
    return core::Ok;
}

core::Status STM32PWM::stop() noexcept
{
    using core::Source;
    using core::StatusCode;

    if (channel_index(channel_) >= MAX_CHANNELS)
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }
    if (!is_running())
    {
        return core::Ok;
    }
    const hal_status_t status = HAL_TIM_OC_StopChannel(&tim_, channel_);
    is_running_ = false;
    return status == HAL_OK
               ? core::Ok
               : core::Status{StatusCode::PlatformError, Source::Pal,
                              static_cast<std::uint16_t>(status)};
}

bool STM32PWM::is_running() const noexcept
{
    return channel_index(channel_) < MAX_CHANNELS &&
           HAL_TIM_GetChannelState(&tim_, channel_) == HAL_TIM_OC_CHANNEL_STATE_ACTIVE;
}

core::Status STM32PWM::write_stream(std::span<const float> ratios, core::Duration timeout) noexcept
{
    using core::Source;
    using core::StatusCode;

#if defined(USE_HAL_TIM_DMA) && (USE_HAL_TIM_DMA == 1)
    if (is_blocking_forbidden_context())
    {
        return {StatusCode::InvalidContext, Source::Pal};
    }
    if (ratios.empty() || ratios.size() > MAX_STREAM ||
        channel_index(channel_) >= MAX_CHANNELS)
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }
    for (const float ratio : ratios)
    {
        if (!std::isfinite(ratio))
        {
            return {StatusCode::InvalidArgument, Source::Pal};
        }
    }

    // CC1~CC4 对应 HAL_TIM_DMA_ID_CC1~CC4。
    const std::size_t dma_index = channel_index(channel_) + 1U;
    hal_dma_handle_t *dma = tim_.hdma[dma_index];
    if (dma == nullptr)
    {
        return {StatusCode::Unsupported, Source::Pal};
    }
    if (HAL_DMA_GetState(dma) != HAL_DMA_STATE_IDLE)
    {
        return {StatusCode::Busy, Source::Pal};
    }

    {
        const InterruptMask mask;
        if (stream_busy_)
        {
            return {StatusCode::Busy, Source::Pal};
        }
        stream_busy_ = true;
    }

    core::Status result{core::Ok};
    for (std::size_t index = 0U; index < ratios.size(); ++index)
    {
        compares_[index] = compare_from_ratio(std::clamp(ratios[index], 0.0f, 1.0f));
    }

    const auto size_bytes = static_cast<std::uint32_t>(ratios.size() * sizeof(std::uint32_t));
    clean_dcache(compares_, size_bytes);
    hal_status_t status = HAL_TIM_OC_StartChannel_DMA(
        &tim_, channel_, reinterpret_cast<const std::uint8_t *>(compares_), size_bytes);
    if (status != HAL_OK)
    {
        result = {StatusCode::PlatformError, Source::Pal, static_cast<std::uint16_t>(status)};
    }
    else
    {
        // DMA 只负责逐拍写 CCR，共享计数器仍需单独启动。
        if (HAL_TIM_GetState(&tim_) != HAL_TIM_STATE_ACTIVE)
        {
            status = HAL_TIM_Start(&tim_);
            if (status != HAL_OK)
            {
                (void)HAL_TIM_OC_StopChannel_DMA(&tim_, channel_);
                (void)HAL_TIM_OC_StopChannel(&tim_, channel_);
                {
                    const InterruptMask mask;
                    stream_busy_ = false;
                }
                return {StatusCode::PlatformError, Source::Pal,
                        static_cast<std::uint16_t>(status)};
            }
        }
        is_running_ = true;
        const std::uint32_t timeout_ms = core::to_ms(timeout);
        const std::uint32_t start = HAL_GetTick();
        while (HAL_DMA_GetState(dma) == HAL_DMA_STATE_ACTIVE)
        {
            if (HAL_GetTick() - start >= timeout_ms)
            {
                break;
            }
        }
        const bool is_timeout = HAL_DMA_GetState(dma) == HAL_DMA_STATE_ACTIVE;

        (void)HAL_TIM_OC_StopChannel_DMA(&tim_, channel_);
        (void)HAL_TIM_OC_StopChannel(&tim_, channel_);
        (void)HAL_TIM_OC_SetCompareUnitPulse(&tim_, hal_tim_oc_channel_to_compare_unit(channel_),
                                             0U);
        is_running_ = false;
        if (is_timeout)
        {
            result = {StatusCode::Timeout, Source::Pal};
        }
    }

    {
        const InterruptMask mask;
        stream_busy_ = false;
    }
    return result;
#else
    (void)ratios;
    (void)timeout;
    return {StatusCode::Unsupported, Source::Pal};
#endif
}
}    // namespace unimux::pal::stm32
#endif
