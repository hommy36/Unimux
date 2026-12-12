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
 * @brief 提供基于 DWT 的 STM32 单调时钟实现。
================================================================================
 */
#include "unimux/pal/platform/stm32/stm32_clock.hpp"
#include "unimux/pal/platform/stm32/stm32_series.hpp"
#include "unimux/pal/platform/stm32/stm32_dwt.hpp"
#include "unimux/pal/platform/stm32/stm32_interrupt.hpp"
#include "unimux/core/assert.hpp"
#include "unimux/core/status.hpp"

extern "C" std::uint32_t HAL_GetTick(void);

namespace unimux::pal::stm32
{
namespace
{
constexpr std::uint64_t MICROSECONDS_PER_SECOND = 1'000'000ULL;
constexpr std::uint64_t MAX_DELAY_CHUNK_CYCLES = 0x7FFFFFFFULL;
constexpr std::uint64_t MAX_DELAY_MICROSECONDS = 0xFFFFFFFFULL;    ///< uint32 微秒上限,约 71.6 分钟
}    // namespace

bool STM32Clock::instance_created_{false};

STM32Clock::STM32Clock() noexcept
{
    const InterruptMask mask;
    UNIMUX_ASSERT(!instance_created_);
    instance_created_ = true;
}

STM32Clock::~STM32Clock()
{
    const InterruptMask mask;
    instance_created_ = false;
}

core::Status STM32Clock::init() noexcept
{
    return init(0U);
}

core::Status STM32Clock::init(std::uint32_t core_clock_hz) noexcept
{
    using core::Source;
    using core::StatusCode;

    frequency_hz_ = 0U;
    use_systick_ = false;

    const std::uint32_t frequency_hz = core_clock_hz == 0U ? SystemCoreClock : core_clock_hz;
    if (frequency_hz == 0U)
    {
        return core::Status{StatusCode::InvalidArgument, Source::Pal};
    }

#if !defined(__ARM_ARCH_6M__)
    // Cortex-M3/M4/M7/M33 优先尝试硬件 DWT->CYCCNT(不受 CubeMX FreeRTOS 将 HAL_GetTick 切到 TIMx 影响)
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
#if defined(__CM7_REV)
    DWT->LAR = 0xC5ACCE55UL;
#endif
    if ((DWT->CTRL & DWT_CTRL_NOCYCCNT_Msk) == 0U)
    {
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
        __DSB();
        __ISB();
        if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) != 0U)
        {
            frequency_hz_ = frequency_hz;
            last_cycles_ = DWT->CYCCNT;
            wrap_count_ = 0U;
            last_tick_ms_ = HAL_GetTick();
            tick_wrap_count_ = 0U;
            use_systick_ = false;
            return core::Ok;
        }
    }
#endif

    // ARMv6-M (Cortex-M0/M0+) 硬件不存在 DWT->CYCCNT,或其他内核无法使能 DWT 时,
    // 自动回退到 HAL_GetTick() + SysTick->VAL + SCB_ICSR_PENDSTSET 双读法。
    if (SysTick->LOAD == 0U)
    {
        return core::Status{StatusCode::Unsupported, Source::Pal};
    }
    frequency_hz_ = frequency_hz;
    last_tick_ms_ = HAL_GetTick();
    tick_wrap_count_ = 0U;
    use_systick_ = true;
    return core::Ok;
}

bool STM32Clock::is_ready() const noexcept
{
    if (frequency_hz_ == 0U)
    {
        return false;
    }
    if (use_systick_)
    {
        return SysTick->LOAD != 0U;
    }
#if !defined(__ARM_ARCH_6M__)
    return (CoreDebug->DEMCR & CoreDebug_DEMCR_TRCENA_Msk) != 0U &&
           (DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) != 0U &&
           (DWT->CTRL & DWT_CTRL_NOCYCCNT_Msk) == 0U;
#else
    return false;
#endif
}

std::uint64_t STM32Clock::sample_total_cycles() noexcept
{
#if !defined(__ARM_ARCH_6M__)
    // 读取和回绕扩展必须互斥,否则中断里调用会漏计或多计一次回绕。
    const std::uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const std::uint32_t cycles = DWT->CYCCNT;
    const std::uint32_t tick_ms = HAL_GetTick();
    const std::uint32_t dt_ms = static_cast<std::uint32_t>(tick_ms - last_tick_ms_);
    const std::uint32_t raw_delta = static_cast<std::uint32_t>(cycles - last_cycles_);
    const std::uint64_t expected_cycles =
        (static_cast<std::uint64_t>(dt_ms) * static_cast<std::uint64_t>(frequency_hz_)) / 1000ULL;

    // 结合 HAL_GetTick() 补偿长时间未调 now() 时的多轮 32 位回绕(如 H723@550MHz 每 7.81s 回绕一次);
    // 若 HAL_GetTick() 尚未运行(dt_ms == 0),则退化为单轮回绕判定。
    std::uint64_t total_prev =
        (static_cast<std::uint64_t>(wrap_count_) << 32U) | static_cast<std::uint64_t>(last_cycles_);
    std::uint64_t total_cycles = 0ULL;
    if (expected_cycles > (1ULL << 31U))
    {
        const std::uint64_t wraps =
            (expected_cycles - static_cast<std::uint64_t>(raw_delta) + (1ULL << 31U)) >> 32U;
        total_cycles = total_prev + (wraps << 32U) + static_cast<std::uint64_t>(raw_delta);
        wrap_count_ = static_cast<std::uint32_t>(total_cycles >> 32U);
    }
    else
    {
        if (cycles < last_cycles_)
        {
            ++wrap_count_;
        }
        total_cycles = (static_cast<std::uint64_t>(wrap_count_) << 32U) | cycles;
    }
    last_cycles_ = cycles;
    last_tick_ms_ = tick_ms;
    __set_PRIMASK(primask);
    return total_cycles;
#else
    return 0ULL;
#endif
}

std::uint64_t STM32Clock::sample_systick_us() noexcept
{
    std::uint32_t logical_tick = 0U;
    std::uint64_t fraction_us = 0U;
    for (;;)
    {
        const std::uint32_t tick_before = HAL_GetTick();
        const std::uint32_t val_before = SysTick->VAL;
        // 读取 SCB->ICSR.PENDSTSET 而非 SysTick->CTRL,避免误清 COUNTFLAG
        const bool pending = (SCB->ICSR & SCB_ICSR_PENDSTSET_Msk) != 0U;
        const std::uint32_t val_after = SysTick->VAL;
        const std::uint32_t tick_after = HAL_GetTick();
        if (tick_before != tick_after)
        {
            continue;
        }
        const bool crossed_zero =
            val_before != 0U && (val_after == 0U || val_after > val_before);
        logical_tick = tick_after + static_cast<std::uint32_t>(pending || crossed_zero);
        const std::uint64_t period_counts = static_cast<std::uint64_t>(SysTick->LOAD) + 1ULL;
        fraction_us = 0ULL;
        if (val_after != 0U && period_counts != 0ULL)
        {
            fraction_us = 1000ULL - (static_cast<std::uint64_t>(val_after) * 1000ULL) / period_counts;
            if (fraction_us >= 1000ULL)
            {
                ++logical_tick;
                fraction_us = 0ULL;
            }
        }
        break;
    }

    const std::uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (logical_tick < last_tick_ms_)
    {
        ++tick_wrap_count_;
    }
    last_tick_ms_ = logical_tick;
    const std::uint64_t total_ms =
        (static_cast<std::uint64_t>(tick_wrap_count_) << 32U) | logical_tick;
    __set_PRIMASK(primask);
    return total_ms * 1000ULL + fraction_us;
}

core::TimePoint STM32Clock::now() noexcept
{
    const bool ready = is_ready();
    UNIMUX_ASSERT(ready);
    if (!ready)
    {
        return core::TimePoint{};
    }

    if (use_systick_)
    {
        return core::TimePoint{core::Duration{static_cast<core::Duration::rep>(sample_systick_us())}};
    }

    const std::uint64_t total_cycles = sample_total_cycles();

    // 先取整秒再换算余数,避免 total_cycles * 1e6 在 64 位里溢出。
    const std::uint64_t seconds = total_cycles / frequency_hz_;
    const std::uint64_t remainder = total_cycles % frequency_hz_;
    const std::uint64_t microseconds =
        seconds * MICROSECONDS_PER_SECOND +
        remainder * MICROSECONDS_PER_SECOND / frequency_hz_;
    return core::TimePoint{core::Duration{static_cast<core::Duration::rep>(microseconds)}};
}

void STM32Clock::delay(core::Duration duration) noexcept
{
    if (duration <= core::Duration::zero())
    {
        return;
    }
    const bool ready = is_ready();
    UNIMUX_ASSERT(ready);
    if (!ready)
    {
        return;
    }

    // core::Duration 是 int64 微秒,直接乘 frequency_hz_ 会溢出 uint64;
    // 钳到 uint32 微秒上限,与改签名前能表达的范围一致。
    const std::uint64_t requested_us = static_cast<std::uint64_t>(duration.count());
    const std::uint64_t microseconds =
        requested_us > MAX_DELAY_MICROSECONDS ? MAX_DELAY_MICROSECONDS : requested_us;

    if (use_systick_)
    {
        const std::uint64_t start_us = sample_systick_us();
        while ((sample_systick_us() - start_us) < microseconds)
        {
        }
        return;
    }

#if !defined(__ARM_ARCH_6M__)
    std::uint64_t remaining_cycles =
        (microseconds * frequency_hz_ + 999'999ULL) / MICROSECONDS_PER_SECOND;
    // 先把调用前可能发生的一次回绕计入,再分段等待。
    (void)sample_total_cycles();
    // 单段不超过 2^31 个周期,保证每段最多跨一次 CYCCNT 回绕。
    while (remaining_cycles != 0U)
    {
        const std::uint32_t chunk_cycles = remaining_cycles > MAX_DELAY_CHUNK_CYCLES
                                               ? static_cast<std::uint32_t>(MAX_DELAY_CHUNK_CYCLES)
                                               : static_cast<std::uint32_t>(remaining_cycles);
        const std::uint32_t start_cycles = DWT->CYCCNT;
        while (static_cast<std::uint32_t>(DWT->CYCCNT - start_cycles) < chunk_cycles)
        {
        }
        // 每段结束更新一次回绕状态,长时间忙等后 now() 不会漏计。
        (void)sample_total_cycles();
        remaining_cycles -= chunk_cycles;
    }
#endif
}
}    // namespace unimux::pal::stm32
