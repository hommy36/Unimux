#include "STM32/Hal1/stm32_pwm.hpp"
#include "STM32/stm32_interrupt.hpp"
#include <cmath>

namespace unimux::csp::stm32
{
namespace
{
// TIM_CHANNEL_x -> hdma[] 下标(TIM_DMA_ID_CCx)
std::uint16_t dma_index_from_channel(std::uint32_t channel) noexcept
{
    return static_cast<std::uint16_t>((channel >> 2U) + 1U);
}

// TIM_CHANNEL_x -> DIER 里的 DMA 使能位(TIM_DMA_CCx)
std::uint32_t dma_request_from_channel(std::uint32_t channel) noexcept
{
    switch (channel)
    {
    case TIM_CHANNEL_1:
        return TIM_DMA_CC1;
    case TIM_CHANNEL_2:
        return TIM_DMA_CC2;
    case TIM_CHANNEL_3:
        return TIM_DMA_CC3;
    case TIM_CHANNEL_4:
        return TIM_DMA_CC4;
    default:
        return 0U;
    }
}
}    // namespace

// 比较值暂存:H7/F7 的 DMA 访问不到 DTCM,由链接脚本放进 .dma_buffer 段。
alignas(32) std::uint32_t Stm32Pwm::compares_[Stm32Pwm::MAX_SEQUENCE]
    UNIMUX_DMA_BUFFER_SECTION;

Stm32Pwm::Stm32Pwm(TIM_HandleTypeDef &handle, std::uint32_t channel) noexcept
    : handle_{handle}, channel_{channel}
{
    // 上电默认不输出有效电平,避免比较值寄存器残留未知占空比。
    // 允许在 MX_TIMx_Init 之前构造,此时句柄还没有绑定外设。
    if (handle_.Instance != nullptr)
    {
        __HAL_TIM_SET_COMPARE(&handle_, channel_, 0U);
    }
}

std::uint32_t Stm32Pwm::compare_from_ratio(float ratio) const noexcept
{
    // 比例 1.0 对应 ARR + 1,CCR 大于 ARR 时输出常有效。
    const std::uint32_t period = __HAL_TIM_GET_AUTORELOAD(&handle_);
    return static_cast<std::uint32_t>(ratio * (static_cast<float>(period) + 1.0f) + 0.5f);
}

bool Stm32Pwm::set_duty_ratio(float ratio) noexcept
{
    if (!std::isfinite(ratio) || handle_.Instance == nullptr)
    {
        return false;
    }
    const float clamped = ratio < 0.0f ? 0.0f : (ratio > 1.0f ? 1.0f : ratio);
    __HAL_TIM_SET_COMPARE(&handle_, channel_, compare_from_ratio(clamped));
    return true;
}

float Stm32Pwm::duty_ratio() const noexcept
{
    const std::uint32_t span = __HAL_TIM_GET_AUTORELOAD(&handle_) + 1U;
    if (span == 0U)
    {
        return 0.0f;
    }
    return static_cast<float>(__HAL_TIM_GET_COMPARE(&handle_, channel_)) /
           static_cast<float>(span);
}

bool Stm32Pwm::start() noexcept
{
    if (handle_.Instance == nullptr)
    {
        return false;
    }
    if (HAL_TIM_PWM_Start(&handle_, channel_) != HAL_OK)
    {
        return false;
    }
    is_running_ = true;
    return true;
}

void Stm32Pwm::stop() noexcept
{
    if (handle_.Instance == nullptr)
    {
        return;
    }
    (void)HAL_TIM_PWM_Stop(&handle_, channel_);
    is_running_ = false;
}

bool Stm32Pwm::is_running() const noexcept
{
    return is_running_;
}

volatile std::uint32_t *Stm32Pwm::compare_register() const noexcept
{
    if (handle_.Instance == nullptr)
    {
        return nullptr;
    }
    switch (channel_)
    {
    case TIM_CHANNEL_1:
        return &handle_.Instance->CCR1;
    case TIM_CHANNEL_2:
        return &handle_.Instance->CCR2;
    case TIM_CHANNEL_3:
        return &handle_.Instance->CCR3;
    case TIM_CHANNEL_4:
        return &handle_.Instance->CCR4;
    default:
        return nullptr;
    }
}

bool Stm32Pwm::write_sequence(const float *ratios, std::size_t count,
                              std::uint32_t timeout_ms) noexcept
{
    // 下面要等 DMA 完成,靠 HAL_GetTick() 计时
    if (is_blocking_forbidden_context())
    {
        return false;
    }

    if (ratios == nullptr || count == 0U || count > MAX_SEQUENCE || handle_.Instance == nullptr)
    {
        return false;
    }

    volatile std::uint32_t *ccr = compare_register();
    const std::uint16_t dma_index = dma_index_from_channel(channel_);
    const std::uint32_t dma_request = dma_request_from_channel(channel_);
    DMA_HandleTypeDef *dma = handle_.hdma[dma_index];
    if (ccr == nullptr || dma_request == 0U || dma == nullptr ||
        dma->State != HAL_DMA_STATE_READY)
    {
        return false;
    }

    for (std::size_t index = 0U; index < count; ++index)
    {
        const float ratio = ratios[index];
        if (!std::isfinite(ratio))
        {
            return false;
        }
        const float clamped = ratio < 0.0f ? 0.0f : (ratio > 1.0f ? 1.0f : ratio);
        compares_[index] = compare_from_ratio(clamped);
    }

    if (HAL_DMA_Start_IT(dma, reinterpret_cast<std::uint32_t>(compares_),
                         reinterpret_cast<std::uint32_t>(ccr),
                         static_cast<std::uint32_t>(count)) != HAL_OK)
    {
        return false;
    }

    __HAL_TIM_ENABLE_DMA(&handle_, dma_request);
    if (HAL_TIM_PWM_Start(&handle_, channel_) != HAL_OK)
    {
        __HAL_TIM_DISABLE_DMA(&handle_, dma_request);
        (void)HAL_DMA_Abort(dma);
        return false;
    }

    const std::uint32_t start = HAL_GetTick();
    while (dma->State == HAL_DMA_STATE_BUSY)
    {
        if (HAL_GetTick() - start >= timeout_ms)
        {
            __HAL_TIM_DISABLE_DMA(&handle_, dma_request);
            (void)HAL_TIM_PWM_Stop(&handle_, channel_);
            (void)HAL_DMA_Abort(dma);
            return false;
        }
    }

    __HAL_TIM_DISABLE_DMA(&handle_, dma_request);
    (void)HAL_TIM_PWM_Stop(&handle_, channel_);
    __HAL_TIM_SET_COMPARE(&handle_, channel_, 0U);
    return dma->ErrorCode == HAL_DMA_ERROR_NONE;
}
}    // namespace unimux::csp::stm32
