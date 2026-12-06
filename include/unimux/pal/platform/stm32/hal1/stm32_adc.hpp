/**
================================================================================

          ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
          ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
          ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
          ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
          ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
           ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
last update: 2026-11-28
================================================================================
 * @brief 提供 STM32 HAL1 的 ADCPort 端口实现。
================================================================================
 */
#pragma once
#include "unimux/pal/ports/adc.hpp"
#include "unimux/pal/platform/stm32/hal1/stm32_hal.hpp"
#include <cstddef>
#include <cstdint>
#include <span>

#if defined(HAL_ADC_MODULE_ENABLED)
namespace unimux::pal::stm32
{
/**
 * @brief STM32 HAL1 的 ADCPort 端口实现
 */
class STM32ADC final : public ADCPort
{
public:
    /**
     * @brief 构造函数
     * @param handle STM32 HAL1 ADC 句柄
     * @param vref_v 参考电压,单位 V，默认 3.3V
     */
    explicit STM32ADC(ADC_HandleTypeDef &handle, float vref_v = 3.3f) noexcept;

    STM32ADC(const STM32ADC &) = delete;               // 禁用拷贝
    STM32ADC &operator=(const STM32ADC &) = delete;    // 禁用赋值

    /**
     * @brief 读取 ADC 值
     * @param values 存储读取到的 ADC 值的缓冲区
     * @param timeout 超时时间
     * @return core::Status 状态
     */
    core::Status read(std::span<std::uint16_t> values, core::Duration timeout) noexcept override;

    /**
     * @brief 获取 ADC 通道数量
     * @return std::size_t 通道数量
     */
    [[nodiscard]] std::size_t channel_count() const noexcept override;

    /**
     * @brief 将原始值转换为电压,单位 V。Vref 与分辨率由实现决定
     * @param raw 原始值
     * @return float 电压值
     */
    [[nodiscard]] float to_voltage(std::uint16_t raw) const noexcept override;

private:
    /**
     * @brief 获取 ADC 分辨位数
     * @return std::uint32_t 分辨位数
     */
    [[nodiscard]] std::uint32_t resolution_bits() const noexcept;

    static constexpr std::size_t MAX_RANKS = 16U;    // rank 上限

    ADC_HandleTypeDef &handle_;    // HAL1 ADC 句柄
    float vref_v_;                 // 参考电压,单位 V
};
}    // namespace unimux::pal::stm32
#endif
