#pragma once
#include "Ports/pwm.hpp"
#include "STM32/Hal2/stm32_hal.hpp"

#if USE_HAL_TIM_MODULE
namespace unimux::pal::stm32
{
// 单通道 PWM 输出，多路通道共用一个定时器计数器。
class Stm32Pwm final : public PwmChannel
{
public:
    Stm32Pwm(hal_tim_handle_t &tim, hal_tim_channel_t channel) noexcept
        : tim_(tim), channel_(channel)
    {
        (void)set_duty_ratio(0.0f);
    }

    Stm32Pwm(const Stm32Pwm &) = delete;
    Stm32Pwm &operator=(const Stm32Pwm &) = delete;

    bool set_duty_ratio(float ratio) noexcept override;
    [[nodiscard]] float duty_ratio() const noexcept override;
    bool start() noexcept override;
    void stop() noexcept override;
    [[nodiscard]] bool is_running() const noexcept override;

private:
    hal_tim_handle_t &tim_;
    hal_tim_channel_t channel_;
};
}    // namespace unimux::pal::stm32
#endif
