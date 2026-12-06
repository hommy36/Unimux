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
#include "unimux/pal/platform/stm32/hal1/stm32_adc.hpp"
#include "unimux/pal/platform/stm32/stm32_interrupt.hpp"
#include "unimux/core/assert.hpp"
#include "unimux/core/status.hpp"
#include <algorithm>

#if defined(HAL_ADC_MODULE_ENABLED)
namespace unimux::pal::stm32
{
/**
 * @brief 构造函数
 * @param handle STM32 HAL1 ADC 句柄
 * @param vref_v STM32 HAL1 参考电压,单位 V
 * @note STM32 HAL1 的 ADCPort 端口实现
 */
STM32ADC::STM32ADC(ADC_HandleTypeDef &handle, float vref_v) noexcept
    : handle_{handle}, vref_v_{vref_v}
{
    UNIMUX_ASSERT(handle_.Instance != nullptr);    // 确保句柄有效
#if !defined(UNIMUX_STM32_F0) && !defined(UNIMUX_STM32_L0)
    // F0/L0 的规则组只有单通道，结构体里没有 NbrOfConversion
    UNIMUX_ASSERT(handle_.Init.NbrOfConversion >= 1U);           // 确保通道数有效
    UNIMUX_ASSERT(handle_.Init.NbrOfConversion <= MAX_RANKS);    // 确保通道数不超过最大
#endif
    UNIMUX_ASSERT(vref_v_ > 0.0f);    // 确保参考电压有效
}

/**
 * @brief 获取已配置的通道数量
 * @return std::size_t 通道数量
 */
std::size_t STM32ADC::channel_count() const noexcept
{
#if defined(UNIMUX_STM32_F0) || defined(UNIMUX_STM32_L0)
    // F0/L0 没有序列长度寄存器，规则组的转换次数就是 CHSELR 里被选中的通道数，
    // 顺序由 CFGR1.SCANDIR 决定
    const ADC_TypeDef *adc = handle_.Instance;
    if (adc == nullptr)
    {
        return 0U;
    }
    return static_cast<std::size_t>(__builtin_popcount(static_cast<unsigned>(adc->CHSELR)));
#else
    return static_cast<std::size_t>(handle_.Init.NbrOfConversion);
#endif
}

/**
 * @brief 获取配置的分辨率位数
 * @details 通过switch检查 ADC 初始化结构体的 Resolution 字段，获取配置的分辨率位数
 * @return std::uint32_t 分辨率位数
 */
std::uint32_t STM32ADC::resolution_bits() const noexcept
{
#if defined(ADC_RESOLUTION_12B)
    switch (handle_.Init.Resolution)
    {

#if defined(ADC_RESOLUTION_16B)
        case ADC_RESOLUTION_16B:
            return 16U;
#endif

#if defined(ADC_RESOLUTION_14B)
        case ADC_RESOLUTION_14B:
            return 14U;
#endif

        case ADC_RESOLUTION_12B:
            return 12U;

        case ADC_RESOLUTION_10B:
            return 10U;

        case ADC_RESOLUTION_8B:
            return 8U;

#if defined(ADC_RESOLUTION_6B)
        case ADC_RESOLUTION_6B:
            return 6U;
#endif

        default:
            // 配置里没有定义有效分辨率位数,配置错误。
            UNIMUX_ASSERT(false);
            return 12U;
    }
#else
    return 12U;    // 未定义分辨率的，固定默认为 12 位
#endif
}

/**
 * @brief 读取 ADC 数据
 * @param values 存储 ADC 数据的数组
 * @param timeout 超时时间
 * @return core::Status 读取状态
 */
core::Status STM32ADC::read(std::span<std::uint16_t> values, core::Duration timeout) noexcept
{
    using core::Source;
    using core::StatusCode;

    const std::size_t count = channel_count();
    if (values.size() < count || handle_.Instance == nullptr)
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }
    // 仅支持最多 16 个通道
    if (count == 0U || count > MAX_RANKS)
    {
        return {StatusCode::Unsupported, Source::Pal};
    }

#if defined(UNIMUX_STM32_F0) || defined(UNIMUX_STM32_L0)
    // 不连续模式每转换一个通道就会暂停序列，本实现不支持不连续模式
    if ((handle_.Instance->CFGR1 & ADC_CFGR1_DISCEN) != 0U)
    {
        return {StatusCode::Unsupported, Source::Pal};
    }
    // DMA 会取走 DR,轮询读不到转换结果，本实现暂不支持 DMA 模式
    if ((handle_.Instance->CFGR1 & ADC_CFGR1_DMAEN) != 0U)
    {
        return {StatusCode::Unsupported, Source::Pal};
    }
#endif

    // 轮询式需要 HAL_GetTick()，不允许在拿不到 tick 的上下文里执行
    if (is_blocking_forbidden_context())
    {
        return {StatusCode::InvalidContext, Source::Pal};
    }

    const std::uint32_t start = HAL_GetTick();
    const auto timeout_ms = core::to_ms(timeout);

    auto status = HAL_ADC_Start(&handle_);
    if (status != HAL_OK)
    {
        return {StatusCode::PlatformError, Source::Pal, static_cast<std::uint16_t>(status)};
    }

    // 先放到局部缓冲区，避免在超时或失败时往调用方数组写入垃圾数据
    std::uint16_t samples[MAX_RANKS]{};
    core::Status result{core::Ok};
    for (std::size_t i = 0U; i < count; i++)
    {
        // detail 记录出错的 rank。
        const auto rank = static_cast<std::uint8_t>(i + 1U);
        const std::uint32_t elapsed = HAL_GetTick() - start;
        if (elapsed > timeout_ms)
        {
            result = {StatusCode::Timeout, Source::Pal, rank};
            break;
        }
        // 等待转换完成
        status = HAL_ADC_PollForConversion(&handle_, timeout_ms - elapsed);
        if (status != HAL_OK)
        {
            if (status == HAL_TIMEOUT)
            {
                result = {StatusCode::Timeout, Source::Pal, rank};
                break;
            }
            else
            {
                result = {StatusCode::PlatformError, Source::Pal, static_cast<std::uint16_t>(status)};
                break;
            }
        }
        samples[i] = static_cast<std::uint16_t>(HAL_ADC_GetValue(&handle_));
    }
    (void)HAL_ADC_Stop(&handle_);

    // 复制到调用方数组
    if (result.is_ok())
    {
        std::copy_n(samples, count, values.begin());
    }
    return result;
}

/**
 * @brief 将原始 ADC 数据转换为电压
 * @param raw 原始 ADC 数据
 * @return float 电压,单位 V
 */
float STM32ADC::to_voltage(std::uint16_t raw) const noexcept
{
    const std::uint32_t bits = resolution_bits();
    const std::uint32_t full_scale = (1UL << bits) - 1U;
    return static_cast<float>(raw) * vref_v_ / static_cast<float>(full_scale);
}
}    // namespace unimux::pal::stm32
#endif
