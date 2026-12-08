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

    const std::uint32_t frequency_hz = core_clock_hz == 0U ? SystemCoreClock : core_clock_hz;
    if (frequency_hz == 0U)
    {
        return core::Status{StatusCode::InvalidArgument, Source::Pal};
    }

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
#if defined(__CM7_REV)
    DWT->LAR = 0xC5ACCE55UL;
#endif
    if ((DWT->CTRL & DWT_CTRL_NOCYCCNT_Msk) != 0U)
    {
        return core::Status{StatusCode::Unsupported, Source::Pal};
    }

    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    __DSB();
    __ISB();
    if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0U)
    {
        return core::Status{StatusCode::Unsupported, Source::Pal};
    }

    frequency_hz_ = frequency_hz;
    last_cycles_ = DWT->CYCCNT;
    wrap_count_ = 0U;
    return core::Ok;
}

bool STM32Clock::is_ready() const noexcept
{
    return frequency_hz_ != 0U &&
           (CoreDebug->DEMCR & CoreDebug_DEMCR_TRCENA_Msk) != 0U &&
           (DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) != 0U &&
           (DWT->CTRL & DWT_CTRL_NOCYCCNT_Msk) == 0U;
}

std::uint64_t STM32Clock::sample_total_cycles() noexcept
{
    // 读取和回绕扩展必须互斥,否则中断里调用会漏计或多计一次回绕。
    const std::uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const std::uint32_t cycles = DWT->CYCCNT;
    if (cycles < last_cycles_)
    {
        ++wrap_count_;
    }
    last_cycles_ = cycles;
    const std::uint64_t total_cycles =
        (static_cast<std::uint64_t>(wrap_count_) << 32U) | cycles;
    __set_PRIMASK(primask);
    return total_cycles;
}

core::TimePoint STM32Clock::now() noexcept
{
    const bool ready = is_ready();
    UNIMUX_ASSERT(ready);
    if (!ready)
    {
        return core::TimePoint{};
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
}
}    // namespace unimux::pal::stm32
