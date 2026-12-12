/**
================================================================================

          ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
          ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
          ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
          ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
          ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
           ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
last update: 2026-12-03
================================================================================
 * @brief 提供 STM32 HAL1 PWM 输出的接口。
================================================================================
 */
#include "unimux/pal/platform/stm32/hal1/stm32_pwm.hpp"
#include "unimux/pal/platform/stm32/stm32_dcache.hpp"
#include "unimux/pal/platform/stm32/stm32_interrupt.hpp"
#include <cmath>

namespace unimux::pal::stm32
{
namespace
{
/**
 * @brief 从 TIM 通道获取 DMA 数组索引
 * @return std::uint16_t DMA 数组索引
 */
std::uint16_t dma_index_from_channel(std::uint32_t channel) noexcept
{
    return static_cast<std::uint16_t>((channel >> 2U) + 1U);
}

/**
 * @brief 从 TIM 通道获取 DMA 请求位
 * @return std::uint32_t DMA 请求位
 */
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

// 比较值缓冲区 H7/F7 的 DMA 访问不到 DTCM,由链接脚本放进 .dma_buffer 段。
#if defined(UNIMUX_DMA_BUFFER_SECTION)
alignas(32) std::uint32_t STM32PWM::compares_[STM32PWM::MAX_STREAM] UNIMUX_DMA_BUFFER_SECTION;
#else
alignas(32) std::uint32_t STM32PWM::compares_[STM32PWM::MAX_STREAM];
#endif

// 共享暂存区占用标记,同一时刻只允许一路流式输出。
bool STM32PWM::stream_busy_{false};

/**
 * @brief 构造函数
 * @param handle TIM 句柄
 * @param channel PWM 通道
 */
STM32PWM::STM32PWM(TIM_HandleTypeDef &handle, std::uint32_t channel) noexcept
    : handle_{handle}, channel_{channel}
{
    // 上电默认不输出有效电平，避免比较值寄存器残留未知占空比。
    // 允许在 MX_TIMx_Init 之前构造，此时句柄还没有绑定外设。
    if (handle_.Instance != nullptr)
    {
        __HAL_TIM_SET_COMPARE(&handle_, channel_, 0U);
    }
}

/**
 * @brief 占空比转比较值
 * @param ratio 占空比
 * @return std::uint32_t 比较值
 */
std::uint32_t STM32PWM::compare_from_ratio(float ratio) const noexcept
{
    // 比例 1.0 对应 ARR + 1(CCR > ARR 时常有效);
    // 但 ARR 已达 16 位(0xFFFF)或 32 位(0xFFFFFFFF)满量程时,ARR + 1 写入 CCR 会截断回绕为 0%,
    // 必须按定时器位宽钳位防止满占空比变成 0%。
    const std::uint32_t period = __HAL_TIM_GET_AUTORELOAD(&handle_);
#if defined(IS_TIM_32B_COUNTER_INSTANCE)
    const bool is_32b = IS_TIM_32B_COUNTER_INSTANCE(handle_.Instance);
#else
    const bool is_32b = false;
#endif
    const std::uint32_t max_ccr = is_32b ? 0xFFFFFFFFU : 0xFFFFU;
    const double scaled = static_cast<double>(ratio) * (static_cast<double>(period) + 1.0) + 0.5;
    if (scaled <= 0.0)
    {
        return 0U;
    }
    if (scaled >= static_cast<double>(max_ccr))
    {
        return max_ccr;
    }
    return static_cast<std::uint32_t>(scaled);
}

/**
 * @brief 设置占空比
 * @param ratio 占空比
 * @return core::Status 状态
 */
core::Status STM32PWM::set_duty_ratio(float ratio) noexcept
{
    using core::Source;
    using core::StatusCode;

    if (!std::isfinite(ratio) || handle_.Instance == nullptr)
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }
    const float clamped = ratio < 0.0f ? 0.0f : (ratio > 1.0f ? 1.0f : ratio);
    __HAL_TIM_SET_COMPARE(&handle_, channel_, compare_from_ratio(clamped));

    return core::Ok;
}

/**
 * @brief 获取占空比
 * @return float 占空比
 */
float STM32PWM::duty_ratio() const noexcept
{
    if (handle_.Instance == nullptr)
    {
        return 0.0f;
    }
    const std::uint32_t period_count = __HAL_TIM_GET_AUTORELOAD(&handle_) + 1U;
    if (period_count == 0U)
    {
        return 0.0f;
    }
    return static_cast<float>(__HAL_TIM_GET_COMPARE(&handle_, channel_)) /
           static_cast<float>(period_count);
}

/**
 * @brief 启动 PWM 输出
 * @return core::Status 状态
 */
core::Status STM32PWM::start() noexcept
{
    using core::Source;
    using core::StatusCode;

    if (handle_.Instance == nullptr)
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }
    const HAL_StatusTypeDef status = HAL_TIM_PWM_Start(&handle_, channel_);
    if (status != HAL_OK)
    {
        return {StatusCode::PlatformError, Source::Pal, static_cast<std::uint16_t>(status)};
    }
    is_running_ = true;
    return core::Ok;
}

/**
 * @brief 停止 PWM 输出
 * @return core::Status 状态
 */
core::Status STM32PWM::stop() noexcept
{
    using core::Source;
    using core::StatusCode;

    if (handle_.Instance == nullptr)
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }
    const HAL_StatusTypeDef status = HAL_TIM_PWM_Stop(&handle_, channel_);
    is_running_ = false;
    if (status != HAL_OK)
    {
        return {StatusCode::PlatformError, Source::Pal, static_cast<std::uint16_t>(status)};
    }
    return core::Ok;
}

/**
 * @brief 是否正在运行
 * @return bool 是否正在运行
 */
bool STM32PWM::is_running() const noexcept
{
    return is_running_;
}

/**
 * @brief 获取比较值寄存器
 * @return volatile std::uint32_t* 比较值寄存器
 */
volatile std::uint32_t *STM32PWM::compare_register() const noexcept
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

/**
 * @brief 写入占空比流
 * @note 发完即停，不会保存占空比状态，且会打断当前运行的占空比输出
 * @param ratios 占空比流
 * @param timeout 超时时间
 * @return core::Status 状态
 */
core::Status STM32PWM::write_stream(std::span<const float> ratios, core::Duration timeout) noexcept
{
    using core::Source;
    using core::StatusCode;

    // 下面要等 DMA 完成，靠 HAL_GetTick() 计时，不能在中断中使用
    if (is_blocking_forbidden_context())
    {
        return {StatusCode::InvalidContext, Source::Pal};
    }

    if (ratios.empty() || ratios.size() > MAX_STREAM || handle_.Instance == nullptr)
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }

    // 先确认通道能映射到 DMA,再取 hdma 下标;否则 TIM_CHANNEL_ALL 会算出越界下标
    const std::uint32_t dma_request = dma_request_from_channel(channel_);
    volatile std::uint32_t *ccr = compare_register();
    if (ccr == nullptr || dma_request == 0U)
    {
        return {StatusCode::Unsupported, Source::Pal};
    }
    DMA_HandleTypeDef *dma = handle_.hdma[dma_index_from_channel(channel_)];
    if (dma == nullptr)
    {
        return {StatusCode::Unsupported, Source::Pal};
    }
    if (dma->State != HAL_DMA_STATE_READY)
    {
        return {StatusCode::Busy, Source::Pal};
    }

    // 占比先校验,失败时不必占用标志位
    for (std::size_t index = 0U; index < ratios.size(); ++index)
    {
        if (!std::isfinite(ratios[index]))
        {
            return {StatusCode::InvalidArgument, Source::Pal};
        }
    }

    // 暂存区全库共用,同一时刻只允许一路输出
    {
        const InterruptMask mask;
        if (stream_busy_)
        {
            return {StatusCode::Busy, Source::Pal};
        }
        stream_busy_ = true;
    }

    // 占到标志之后只有一条出口,保证任何失败路径都会清掉标志
    core::Status result = core::Ok;

    // 批量转换为比较值
    for (std::size_t index = 0U; index < ratios.size(); ++index)
    {
        const float ratio = ratios[index];
        const float clamped = ratio < 0.0f ? 0.0f : (ratio > 1.0f ? 1.0f : ratio);
        compares_[index] = compare_from_ratio(clamped);
    }

    // 清理 D-Cache 确保 H7/F7 DMA 读到刚写入的新比较值
    clean_dcache(compares_, ratios.size() * sizeof(compares_[0]));

    // 启动 DMA 传输:H5/U5 GPDMA 的 DataLength 按字节计数,传统 DMA 按数据项计数
#if defined(UNIMUX_STM32_H5) || defined(UNIMUX_STM32_U5)
    const auto dma_length = static_cast<std::uint32_t>(ratios.size() * sizeof(compares_[0]));
#else
    const auto dma_length = static_cast<std::uint32_t>(ratios.size());
#endif
    HAL_StatusTypeDef status = HAL_DMA_Start_IT(dma, reinterpret_cast<std::uint32_t>(compares_),
                                                reinterpret_cast<std::uint32_t>(ccr), dma_length);
    if (status != HAL_OK)
    {
        result = {StatusCode::PlatformError, Source::Pal, static_cast<std::uint16_t>(status)};
    }
    else
    {
        __HAL_TIM_ENABLE_DMA(&handle_, dma_request);
        status = HAL_TIM_PWM_Start(&handle_, channel_);
        if (status != HAL_OK)
        {
            __HAL_TIM_DISABLE_DMA(&handle_, dma_request);
            (void)HAL_DMA_Abort(dma);    // 取消 DMA 传输
            result = {StatusCode::PlatformError, Source::Pal, static_cast<std::uint16_t>(status)};
        }
        else
        {
            is_running_ = true;

            const std::uint32_t start = HAL_GetTick();
            const std::uint32_t timeout_ms = core::to_ms(timeout);
            while (dma->State == HAL_DMA_STATE_BUSY)    // 等待 DMA 传输完成
            {
                if (HAL_GetTick() - start >= timeout_ms)
                {
                    break;
                }
            }

            // DMA 搬完最后一个比较值进影子寄存器后,必须等最后 1 个 PWM 更新周期输出完毕再停表,
            // 否则直接 Stop + CCR=0 会截断最后 1~2 个脉冲(如 WS2812 尾 bit 丢失)。
            const bool is_timeout = dma->State == HAL_DMA_STATE_BUSY;
            if (!is_timeout)
            {
                __HAL_TIM_CLEAR_FLAG(&handle_, TIM_FLAG_UPDATE);
                while (__HAL_TIM_GET_FLAG(&handle_, TIM_FLAG_UPDATE) == RESET)
                {
                    if (HAL_GetTick() - start >= timeout_ms)
                    {
                        break;
                    }
                }
            }
            __HAL_TIM_DISABLE_DMA(&handle_, dma_request);
            (void)HAL_TIM_PWM_Stop(&handle_, channel_);
            __HAL_TIM_SET_COMPARE(&handle_, channel_, 0U);

            // 流式输出完就停止传输了,与 start()/stop() 维护的标志保持同步
            is_running_ = false;
            if (is_timeout)
            {
                (void)HAL_DMA_Abort(dma);
                result = {StatusCode::Timeout, Source::Pal};
            }
            else if (dma->ErrorCode != HAL_DMA_ERROR_NONE)
            {
                result = {StatusCode::PlatformError, Source::Pal,
                          static_cast<std::uint16_t>(dma->ErrorCode & 0xFFU)};
            }
        }
    }

    {
        const InterruptMask mask;
        stream_busy_ = false;
    }
    return result;
}
}    // namespace unimux::pal::stm32
