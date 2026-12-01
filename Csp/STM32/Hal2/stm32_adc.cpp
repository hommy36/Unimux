#include "STM32/Hal2/stm32_adc.hpp"
#include <algorithm>
#include <array>
#include <limits>

#if USE_HAL_ADC_MODULE
namespace unimux::csp::stm32
{
std::size_t Stm32Adc::channels() const noexcept
{
    hal_adc_reg_config_t config{};
    HAL_ADC_REG_GetConfig(&adc_, &config);
    return config.sequencer_length;
}

float Stm32Adc::to_voltage(std::uint16_t raw) const noexcept
{
    hal_adc_config_t config{};
    HAL_ADC_GetConfig(&adc_, &config);
    switch (config.resolution)
    {
        case HAL_ADC_RESOLUTION_6_BIT:
            return vref_ * raw / 63.0f;
        case HAL_ADC_RESOLUTION_8_BIT:
            return vref_ * raw / 255.0f;
        case HAL_ADC_RESOLUTION_10_BIT:
            return vref_ * raw / 1023.0f;
        case HAL_ADC_RESOLUTION_12_BIT:
            return vref_ * raw / 4095.0f;
        default:
            return 0.0f;
    }
}

bool Stm32Adc::read(std::uint16_t *values, std::size_t count, std::uint32_t timeout_ms) noexcept
{
    std::array<std::uint16_t, MAX_RANKS> samples{};
    if (!values || count == 0 || count > samples.size() || __get_IPSR() || __get_PRIMASK())
    {
        return false;
    }

    hal_adc_reg_config_t config{};
    HAL_ADC_REG_GetConfig(&adc_, &config);
    if (count != config.sequencer_length || config.trigger_src != HAL_ADC_REG_TRIG_SOFTWARE ||
        config.continuous != HAL_ADC_REG_CONV_SINGLE ||
        config.sequencer_discont != HAL_ADC_REG_SEQ_DISCONT_DISABLE)
    {
        return false;
    }
    if (HAL_ADC_GetState(&adc_) != HAL_ADC_STATE_ACTIVE && HAL_ADC_Start(&adc_) != HAL_OK)
    {
        return false;
    }
    if (HAL_ADC_REG_StartConv(&adc_) != HAL_OK)
    {
        return false;
    }

    bool complete = true;
    for (std::size_t rank = 0; rank < count; ++rank)
    {
        if (HAL_ADC_REG_PollForConv(&adc_, timeout_ms) != HAL_OK)
        {
            complete = false;
            break;
        }
        const auto sample = HAL_ADC_REG_ReadConversionData(&adc_);
        if (sample < 0 || sample > std::numeric_limits<std::uint16_t>::max())
        {
            complete = false;
            break;
        }
        samples[rank] = static_cast<std::uint16_t>(sample);
    }
    if (HAL_ADC_REG_StopConv(&adc_) != HAL_OK || !complete)
    {
        return false;
    }
    std::copy_n(samples.begin(), count, values);
    return true;
}
}    // namespace unimux::csp::stm32
#endif
