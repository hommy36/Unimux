/**
================================================================================

          ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
          ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
          ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
          ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
          ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
           ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
last update: 2026-12-05
================================================================================
 * @brief 提供 STM32 HAL1 硬件定时器周期中断的具体实现。
================================================================================
 */
#include "unimux/pal/platform/stm32/hal1/stm32_timer.hpp"
#include "unimux/pal/platform/stm32/stm32_interrupt.hpp"

#if defined(HAL_TIM_MODULE_ENABLED)

namespace unimux::pal::stm32
{
namespace
{
constexpr std::size_t MAX_INSTANCES = 4U;

STM32Timer *registry[MAX_INSTANCES]{};

/**
 * @brief 用重装值表示的最大计数值
 * @note 只有基本/通用定时器的 ARR 是 16 位;高级定时器可以更宽,这里按最保守的 16 位判断,
 *       宁可返回 OutOfRange 也不要把周期静默钳到别的值。
 */
constexpr std::uint64_t MAX_TICKS = 0x10000ULL;

/**
 * @brief 微秒分母
 */
constexpr std::uint64_t US_PER_SECOND = 1'000'000ULL;
}    // namespace

STM32Timer::STM32Timer(TIM_HandleTypeDef &handle, std::uint32_t counter_hz) noexcept
    : handle_{handle},
      counter_hz_{counter_hz}
{
    const InterruptMask lock;
    if (find(&handle_) != nullptr)
    {
        return;
    }
    for (std::size_t index = 0U; index < MAX_INSTANCES; ++index)
    {
        if (registry[index] == nullptr)
        {
            registry[index] = this;
            slot_ = static_cast<std::uint8_t>(index);
            break;
        }
    }
}

STM32Timer::~STM32Timer() noexcept
{
    // 先停止定时器中断再摘除注册表与解绑回调
    if (is_running_)
    {
        (void)HAL_TIM_Base_Stop_IT(&handle_);
        is_running_ = false;
    }
#if defined(USE_HAL_TIM_REGISTER_CALLBACKS) && (USE_HAL_TIM_REGISTER_CALLBACKS == 1)
    if (handle_.Instance != nullptr)
    {
        (void)HAL_TIM_UnRegisterCallback(&handle_, HAL_TIM_PERIOD_ELAPSED_CB_ID);
    }
#endif
    const InterruptMask lock;
    if (slot_ < MAX_INSTANCES)
    {
        registry[slot_] = nullptr;
        slot_ = 0xFFU;
    }
}

STM32Timer *STM32Timer::find(TIM_HandleTypeDef *handle) noexcept
{
    for (std::size_t index = 0U; index < MAX_INSTANCES; ++index)
    {
        if (registry[index] != nullptr && &registry[index]->handle_ == handle)
        {
            return registry[index];
        }
    }
    return nullptr;
}

core::Status STM32Timer::start(core::Duration period) noexcept
{
    using core::Source;
    using core::StatusCode;

    if (handle_.Instance == nullptr || slot_ >= MAX_INSTANCES)
    {
        return {StatusCode::NotInitialized, Source::Pal};
    }
    if (counter_hz_ == 0U || period <= core::Duration::zero())
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }

    const std::uint64_t microseconds = static_cast<std::uint64_t>(period.count());
    const std::uint64_t ticks = (static_cast<std::uint64_t>(counter_hz_) * microseconds) / US_PER_SECOND;
    if (ticks == 0U || ticks > MAX_TICKS)
    {
        return {StatusCode::OutOfRange, Source::Pal};
    }

    const InterruptMask lock;
    __HAL_TIM_SET_AUTORELOAD(&handle_, static_cast<std::uint32_t>(ticks - 1U));
    __HAL_TIM_SET_COUNTER(&handle_, 0U);
    if (is_running_)
    {
        // 已经在跑:只改周期,不重复启动;下一次更新事件就按新周期来。
        return core::Ok;
    }
#if defined(USE_HAL_TIM_REGISTER_CALLBACKS) && (USE_HAL_TIM_REGISTER_CALLBACKS == 1)
    if (HAL_TIM_RegisterCallback(&handle_, HAL_TIM_PERIOD_ELAPSED_CB_ID,
                                 &STM32Timer::dispatch_period_elapsed) != HAL_OK)
    {
        return {StatusCode::PlatformError, Source::Pal};
    }
#endif
    // 立即装载新 ARR/PSC 影子寄存器并清除 UG 产生的 UIF,避免启动瞬间误触发一次周期中断
    handle_.Instance->EGR = TIM_EGR_UG;
    __HAL_TIM_CLEAR_FLAG(&handle_, TIM_FLAG_UPDATE);
    if (HAL_TIM_Base_Start_IT(&handle_) != HAL_OK)
    {
        return {StatusCode::PlatformError, Source::Pal};
    }
    is_running_ = true;
    return core::Ok;
}

core::Status STM32Timer::stop() noexcept
{
    const InterruptMask lock;
    if (!is_running_)
    {
        return core::Ok;
    }
    is_running_ = false;
    return HAL_TIM_Base_Stop_IT(&handle_) == HAL_OK
               ? core::Ok
               : core::Status{core::StatusCode::PlatformError, core::Source::Pal};
}

void STM32Timer::set_callback(Callback callback) noexcept
{
    const InterruptMask lock;
    callback_ = callback;
}

bool STM32Timer::is_running() const noexcept
{
    return is_running_;
}

void STM32Timer::dispatch_period_elapsed(TIM_HandleTypeDef *handle) noexcept
{
    auto *self = find(handle);
    if (self == nullptr)
    {
        return;
    }
    // 取回调副本在临界区里,fire 在临界区外:用户回调的耗时不计入中断屏蔽时间。
    Callback callback{};
    {
        const InterruptMask lock;
        callback = self->callback_;
    }
    callback(in_interrupt_context());
}
}    // namespace unimux::pal::stm32

#if !defined(USE_HAL_TIM_REGISTER_CALLBACKS) || (USE_HAL_TIM_REGISTER_CALLBACKS == 0)
extern "C" void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    unimux::pal::stm32::STM32Timer::dispatch_period_elapsed(htim);
}
#endif

#endif    // HAL_TIM_MODULE_ENABLED
