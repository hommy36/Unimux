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
 * @brief 提供 STM32 HAL2 ADC 端口的接口。
================================================================================
 */
#pragma once
#include "unimux/pal/ports/adc.hpp"
#include "unimux/pal/platform/stm32/hal2/stm32_hal.hpp"
#include <cstddef>
#include <cstdint>
#include <span>

#if USE_HAL_ADC_MODULE
namespace unimux::pal::stm32
{
// 按规则组顺序读取 ADC，转换结果使用板卡传入的参考电压。
class STM32ADC final : public ADCPort
{
public:
    static constexpr std::size_t MAX_RANKS = 16U;

    explicit STM32ADC(hal_adc_handle_t &adc, float reference_voltage = 3.3f) noexcept
        : adc_(adc), vref_(reference_voltage)
    {
    }

    STM32ADC(const STM32ADC &) = delete;
    STM32ADC &operator=(const STM32ADC &) = delete;

    core::Status read(std::span<std::uint16_t> values, core::Duration timeout) noexcept override;
    [[nodiscard]] std::size_t channel_count() const noexcept override;
    [[nodiscard]] float to_voltage(std::uint16_t raw) const noexcept override;

private:
    [[nodiscard]] std::uint32_t resolution_bits() const noexcept;

    hal_adc_handle_t &adc_;
    float vref_;
};
}    // namespace unimux::pal::stm32
#endif
