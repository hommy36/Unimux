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
 * @brief 提供 STM32 HAL2 独立看门狗(IWDG)的端口实现。
================================================================================
 */
#include "unimux/pal/platform/stm32/hal2/stm32_watchdog.hpp"
#include "unimux/pal/platform/stm32/hal2/stm32_hal.hpp"
#include "stm32c5xx_ll_iwdg.h"
#include <cstdint>

namespace unimux::pal::stm32
{
namespace
{
// IWDG 是 12 位计数器,重装值最大 4095。
constexpr std::uint32_t MAX_RELOAD = 4095U;

// 硬件能表达的最长超时:4095 个计数 × 最大的预分频 256。
constexpr std::uint32_t MAX_PRESCALER = 256U;

/**
 * @brief 预分频表项
 */
struct PrescalerEntry
{
    std::uint32_t value;    // 预分频系数
    std::uint32_t code;     // 写进 IWDG_PR 的预分频编码
};

// 预分频编码是寄存器位域,直接用 LL 的宏,不自己编数值。
constexpr PrescalerEntry PRESCALERS[] = {
    {4U, static_cast<std::uint32_t>(LL_IWDG_PRESCALER_4)},
    {8U, static_cast<std::uint32_t>(LL_IWDG_PRESCALER_8)},
    {16U, static_cast<std::uint32_t>(LL_IWDG_PRESCALER_16)},
    {32U, static_cast<std::uint32_t>(LL_IWDG_PRESCALER_32)},
    {64U, static_cast<std::uint32_t>(LL_IWDG_PRESCALER_64)},
    {128U, static_cast<std::uint32_t>(LL_IWDG_PRESCALER_128)},
    {256U, static_cast<std::uint32_t>(LL_IWDG_PRESCALER_256)},
};

/**
 * @brief 把超时时间换算成预分频和重装值
 * @param timeout_us 超时时间,单位微秒
 * @param lsi_hz LSI 频率
 * @param prescaler 输出的预分频系数
 * @param reload 输出的重装值
 * @return true 换算成功
 * @return false 超时超出硬件量程
 */
bool compute_reload(std::uint64_t timeout_us, std::uint32_t lsi_hz,
                    std::uint32_t &prescaler, std::uint32_t &reload) noexcept
{
    const std::uint64_t max_ticks = static_cast<std::uint64_t>(MAX_RELOAD) * MAX_PRESCALER;
    // 硬件能表达的最长超时(微秒),先算出来,后面的乘法就不会溢出。
    const std::uint64_t max_timeout_us = (max_ticks * 1'000'000ULL + lsi_hz - 1U) / lsi_hz;
    if (timeout_us > max_timeout_us)
    {
        return false;
    }

    // 超时时间折成 LSI 计数,乘法用 64 位。
    const std::uint64_t ticks = (timeout_us * lsi_hz) / 1'000'000ULL;

    // 挑预分频:取「重装值装得进 12 位」的最小预分频。
    // 预分频越小,一个计数代表的实际时间越短,时间分辨率越高:
    //   重装值 = ticks / 预分频,实际超时 = 重装值 × 预分频,比请求值最多短一个计数周期。
    // 不能反过来挑最大的预分频——那样重装值会被整数除法截断,实际超时可能只有请求值的一半
    // (例如请求 511 个计数时重装值被截成 1,实际只跑 256 个)。
    prescaler = PRESCALERS[0].value;
    for (const PrescalerEntry &entry : PRESCALERS)
    {
        if (ticks / entry.value <= MAX_RELOAD)
        {
            prescaler = entry.value;
            break;
        }
    }
    reload = static_cast<std::uint32_t>(ticks / prescaler);
    if (reload == 0U)
    {
        // 比硬件最短的间隔还短:按最短间隔执行(预分频 4、重装值 1)。
        reload = 1U;
    }
    if (reload > MAX_RELOAD)
    {
        reload = MAX_RELOAD;
    }
    return true;
}

/**
 * @brief 查预分频系数对应的寄存器编码
 * @param prescaler 预分频系数
 * @return 写进 IWDG_PR 的编码
 */
std::uint32_t prescaler_code(std::uint32_t prescaler) noexcept
{
    for (const PrescalerEntry &entry : PRESCALERS)
    {
        if (entry.value == prescaler)
        {
            return entry.code;
        }
    }
    return PRESCALERS[0].code;
}

/**
 * @brief 等 PR/RLR/WINR 的更新完成标志清掉
 * @note 更新在几个 LSI 周期内完成;这里用固定次数兜底,LSI 没起振时也不会死等。
 */
void wait_update_flags() noexcept
{
    // PR/RLR/WINR 同步需 3~5 个 LSI 周期(32 kHz 下约 100~160 us),高速 MCU 下 1000 次空循环仅约数微秒。
    // 使用毫秒 tick 做兜底超时(最多 2 ms),LSI 未起振时同样不会死等。
    const std::uint32_t start = HAL_GetTick();
    constexpr std::uint32_t MAX_SPINS = 200'000U;
    for (std::uint32_t i = 0U; i < MAX_SPINS; ++i)
    {
        if (LL_IWDG_IsActiveFlag_PVU(IWDG) == 0U &&
            LL_IWDG_IsActiveFlag_RVU(IWDG) == 0U &&
            LL_IWDG_IsActiveFlag_WVU(IWDG) == 0U)
        {
            return;
        }
        if ((HAL_GetTick() - start) >= 2U)
        {
            return;
        }
    }
}
}    // namespace

/**
 * @brief 构造函数
 * @param lsi_hz LSI 频率
 */
STM32IWDG::STM32IWDG(std::uint32_t lsi_hz) noexcept : lsi_hz_{lsi_hz}
{
}

/**
 * @brief 启动看门狗
 * @note 已经运行再调用是允许的,但 IWDG 的 PR/RLR 上电后只能写一次,
 *       第一次启动之后的重新配置不会生效。
 * @param timeout 超时时间
 * @return core::Status 状态
 */
core::Status STM32IWDG::init(core::Duration timeout) noexcept
{
    using core::Source;
    using core::StatusCode;

    if (timeout <= core::Duration::zero())
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }
    if (lsi_hz_ == 0U)
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }

    std::uint32_t prescaler = 0U;
    std::uint32_t reload = 0U;
    if (!compute_reload(static_cast<std::uint64_t>(timeout.count()), lsi_hz_, prescaler, reload))
    {
        // 超出硬件量程:预分频和重装值都表达不了这个超时。
        return {StatusCode::OutOfRange, Source::Pal};
    }

    // 启动计数:一旦使能就不能再停,只能靠复位关掉。
    LL_IWDG_Enable(IWDG);

    // 写 PR/RLR/WINR 之前先开写访问,写完再关。
    LL_IWDG_EnableWriteAccess(IWDG);
    LL_IWDG_SetPrescaler(IWDG, prescaler_code(prescaler));
    LL_IWDG_SetReloadCounter(IWDG, reload);
    // 关掉喂狗窗口:窗口开着的时候提前喂狗会立刻复位。
    LL_IWDG_SetWindow(IWDG, static_cast<std::uint32_t>(IWDG_WINR_WIN));
    wait_update_flags();
    LL_IWDG_DisableWriteAccess(IWDG);

    // 用新的重装值把计数器装填一次。
    LL_IWDG_ReloadCounter(IWDG);

    running_ = true;
    return core::Ok;
}

/**
 * @brief 喂狗(重装计数器)
 * @return core::Status 状态
 */
core::Status STM32IWDG::kick() noexcept
{
    if (!running_)
    {
        return {core::StatusCode::NotInitialized, core::Source::Pal};
    }
    LL_IWDG_ReloadCounter(IWDG);
    return core::Ok;
}

/**
 * @brief 看门狗是否在运行
 * @return true 在运行
 * @return false 未启动
 */
bool STM32IWDG::is_running() const noexcept
{
    return running_;
}
}    // namespace unimux::pal::stm32
