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
 * @brief 提供 STM32 HAL2 ADC 端口的具体实现。
================================================================================
 */
#include "unimux/pal/platform/stm32/hal2/stm32_adc.hpp"
#include "unimux/pal/platform/stm32/stm32_interrupt.hpp"
#include "unimux/core/status.hpp"
#include <algorithm>
#include <array>
#include <limits>

#if USE_HAL_ADC_MODULE
namespace unimux::pal::stm32
{
std::size_t STM32ADC::channel_count() const noexcept
{
    hal_adc_reg_config_t config{};
    HAL_ADC_REG_GetConfig(&adc_, &config);
    return config.sequencer_length;
}

std::uint32_t STM32ADC::resolution_bits() const noexcept
{
    hal_adc_config_t config{};
    HAL_ADC_GetConfig(&adc_, &config);
    switch (config.resolution)
    {
        case HAL_ADC_RESOLUTION_6_BIT:
            return 6U;
        case HAL_ADC_RESOLUTION_8_BIT:
            return 8U;
        case HAL_ADC_RESOLUTION_10_BIT:
            return 10U;
        case HAL_ADC_RESOLUTION_12_BIT:
        default:
            return 12U;
    }
}

float STM32ADC::to_voltage(std::uint16_t raw) const noexcept
{
    const std::uint32_t bits = resolution_bits();
    const std::uint32_t full_scale = (1UL << bits) - 1U;
    return static_cast<float>(raw) * vref_ / static_cast<float>(full_scale);
}

core::Status STM32ADC::read(std::span<std::uint16_t> values, core::Duration timeout) noexcept
{
    using core::Source;
    using core::StatusCode;

    const std::size_t count = channel_count();
    if (values.size() < count)
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }
    if (count == 0U || count > MAX_RANKS)
    {
        return {StatusCode::Unsupported, Source::Pal};
    }

    hal_adc_reg_config_t config{};
    HAL_ADC_REG_GetConfig(&adc_, &config);
    if (count != config.sequencer_length || config.trigger_src != HAL_ADC_REG_TRIG_SOFTWARE ||
        config.continuous != HAL_ADC_REG_CONV_SINGLE ||
        config.sequencer_discont != HAL_ADC_REG_SEQ_DISCONT_DISABLE)
    {
        return {StatusCode::Unsupported, Source::Pal};
    }

    // 轮询式需要 HAL_GetTick()，中断或关中断状态下超时循环不会退出。
    if (is_blocking_forbidden_context())
    {
        return {StatusCode::InvalidContext, Source::Pal};
    }

    const std::uint32_t timeout_ms = core::to_ms(timeout);
    const std::uint32_t start = HAL_GetTick();

    if (HAL_ADC_GetState(&adc_) != HAL_ADC_STATE_ACTIVE && HAL_ADC_Start(&adc_) != HAL_OK)
    {
        return {StatusCode::PlatformError, Source::Pal};
    }
    if (HAL_ADC_REG_StartConv(&adc_) != HAL_OK)
    {
        (void)HAL_ADC_Stop(&adc_);
        return {StatusCode::PlatformError, Source::Pal};
    }

    // 先放到局部缓冲区，避免失败时往调用方数组写入无效数据。
    std::array<std::uint16_t, MAX_RANKS> samples{};
    core::Status result{core::Ok};
    for (std::size_t rank = 0U; rank < count; ++rank)
    {
        const std::uint32_t elapsed = HAL_GetTick() - start;
        if (elapsed > timeout_ms)
        {
            result = {StatusCode::Timeout, Source::Pal, static_cast<std::uint16_t>(rank)};
            break;
        }
        const hal_status_t status = HAL_ADC_REG_PollForConv(&adc_, timeout_ms - elapsed);
        if (status != HAL_OK)
        {
            const auto code = status == HAL_TIMEOUT ? StatusCode::Timeout : StatusCode::PlatformError;
            result = {code, Source::Pal, static_cast<std::uint16_t>(rank)};
            break;
        }
        const auto sample = HAL_ADC_REG_ReadConversionData(&adc_);
        if (sample < 0 || sample > std::numeric_limits<std::uint16_t>::max())
        {
            result = {StatusCode::PlatformError, Source::Pal, static_cast<std::uint16_t>(rank)};
            break;
        }
        samples[rank] = static_cast<std::uint16_t>(sample);
    }

    (void)HAL_ADC_REG_StopConv(&adc_);
    (void)HAL_ADC_Stop(&adc_);

    if (result.is_ok())
    {
        std::copy_n(samples.begin(), count, values.begin());
    }
    return result;
}
}    // namespace unimux::pal::stm32
#endif
