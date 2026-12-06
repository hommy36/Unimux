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
 * @brief 提供 STM32 HAL2 PWM 端口的接口。
================================================================================
 */
#pragma once
#include "unimux/pal/ports/pwm.hpp"
#include "unimux/pal/platform/stm32/hal2/stm32_hal.hpp"
#include <cstddef>
#include <cstdint>
#include <span>

#if USE_HAL_TIM_MODULE
namespace unimux::pal::stm32
{
// 单通道 PWM 输出，多路通道共用一个定时器计数器。
class STM32PWM final : public PWMPort, public PWMStream
{
public:
    STM32PWM(hal_tim_handle_t &tim, hal_tim_channel_t channel) noexcept;

    STM32PWM(const STM32PWM &) = delete;
    STM32PWM &operator=(const STM32PWM &) = delete;

    core::Status set_duty_ratio(float ratio) noexcept override;
    [[nodiscard]] float duty_ratio() const noexcept override;
    core::Status start() noexcept override;
    core::Status stop() noexcept override;
    [[nodiscard]] bool is_running() const noexcept override;

    core::Status write_stream(std::span<const float> ratios, core::Duration timeout) noexcept override;

private:
    static constexpr std::size_t MAX_STREAM = 512U;

    [[nodiscard]] std::uint32_t compare_from_ratio(float ratio) const noexcept;

    // 流式输出共用一份比较值缓冲，同一时刻只允许一路输出。
    static std::uint32_t compares_[MAX_STREAM];
    static bool stream_busy_;

    hal_tim_handle_t &tim_;
    hal_tim_channel_t channel_;
    bool is_running_{false};
};
}    // namespace unimux::pal::stm32
#endif
