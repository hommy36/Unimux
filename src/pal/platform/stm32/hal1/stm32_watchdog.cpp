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
 * @brief 提供 STM32 HAL1 独立看门狗(IWDG)的具体实现。
================================================================================
 */
#include "unimux/pal/platform/stm32/hal1/stm32_watchdog.hpp"
#include <cstdint>

#if defined(HAL_IWDG_MODULE_ENABLED)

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
    std::uint32_t code;     // 传给 HAL 的预分频编码
};

// HAL 的预分频编码是寄存器位域,各系列不一样,所以直接用 HAL 的宏,不自己编数值。
constexpr PrescalerEntry PRESCALERS[] = {
    {4U, IWDG_PRESCALER_4},
    {8U, IWDG_PRESCALER_8},
    {16U, IWDG_PRESCALER_16},
    {32U, IWDG_PRESCALER_32},
    {64U, IWDG_PRESCALER_64},
    {128U, IWDG_PRESCALER_128},
    {256U, IWDG_PRESCALER_256},
};

/**
 * @brief 关掉窗口看门狗
 * @note 只有部分系列(F7/H5/U5/G4/L4/L5/G0/U0/F3/F0/L0/H7)才有 WINR 窗口寄存器,
 *       也就只有这些系列定义了 IWDG_WINDOW_DISABLE 宏。
 *       窗口值不置成关闭窗口模式的话,喂狗窗口会变成「只有计数器到 0 才能喂」,看门狗会立刻复位。
 * @param handle IWDG 句柄
 */
void disable_window(IWDG_HandleTypeDef &handle) noexcept
{
#if defined(IWDG_WINDOW_DISABLE)
    handle.Init.Window = IWDG_WINDOW_DISABLE;
#else
    (void)handle;
#endif
}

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
}    // namespace

/**
 * @brief 构造函数
 * @param handle IWDG 句柄
 * @param lsi_hz LSI 频率
 */
STM32IWDG::STM32IWDG(IWDG_HandleTypeDef &handle, std::uint32_t lsi_hz) noexcept
    : handle_{handle},
      lsi_hz_{lsi_hz}
{
}

/**
 * @brief 启动看门狗
 * @note 已经运行再调用是允许的:HAL 会返回 Ok,但 IWDG 的 PRER/RLR 上电后只能写一次,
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
    if (handle_.Instance == nullptr)
    {
        return {StatusCode::NotInitialized, Source::Pal};
    }

    std::uint32_t prescaler = 0U;
    std::uint32_t reload = 0U;
    if (!compute_reload(static_cast<std::uint64_t>(timeout.count()), lsi_hz_, prescaler, reload))
    {
        // 超出硬件量程:预分频和重装值都表达不了这个超时。
        return {StatusCode::OutOfRange, Source::Pal};
    }

    // 找预分频对应的 HAL 编码
    std::uint32_t prescaler_code = IWDG_PRESCALER_4;
    for (const PrescalerEntry &entry : PRESCALERS)
    {
        if (entry.value == prescaler)
        {
            prescaler_code = entry.code;
            break;
        }
    }

    // HAL 的预分频和重装值都从句柄的 Init 里取,这里顺带把 CubeMX 生成的配置覆盖掉。
    handle_.Init.Prescaler = prescaler_code;
    handle_.Init.Reload = reload;
    disable_window(handle_);

    const HAL_StatusTypeDef status = HAL_IWDG_Init(&handle_);
    if (status != HAL_OK)
    {
        // 失败时不动运行状态:之前启动过的话看门狗还在跑。
        return {StatusCode::PlatformError, Source::Pal, static_cast<std::uint16_t>(status)};
    }
    running_ = true;
    return core::Ok;
}

/**
 * @brief 喂狗(重装计数器)
 * @return core::Status 状态
 */
core::Status STM32IWDG::kick() noexcept
{
    using core::Source;
    using core::StatusCode;

    if (handle_.Instance == nullptr)
    {
        return {StatusCode::NotInitialized, Source::Pal};
    }
    const HAL_StatusTypeDef status = HAL_IWDG_Refresh(&handle_);
    if (status != HAL_OK)
    {
        return {StatusCode::PlatformError, Source::Pal, static_cast<std::uint16_t>(status)};
    }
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

#endif    // HAL_IWDG_MODULE_ENABLED
