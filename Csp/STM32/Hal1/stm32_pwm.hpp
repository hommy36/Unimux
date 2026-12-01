#pragma once
#include "Ports/pwm.hpp"
#include "STM32/Hal1/stm32_hal.hpp"
#include <cstddef>
#include <cstdint>

namespace unimux::csp::stm32
{
// 单路 PWM 输出。定时器、频率、计数周期和引脚由 CubeMX 配置。
// 另提供 DMA 周期序列输出,用于 WS2812 这类按时序编码的负载;
// 使用序列输出前,板级必须用 __HAL_LINKDMA 链接该通道的 DMA 并使能 DMA 流中断。
class Stm32Pwm final : public PwmChannel, public PwmSequence
{
public:
    Stm32Pwm(TIM_HandleTypeDef &handle, std::uint32_t channel) noexcept;

    Stm32Pwm(const Stm32Pwm &) = delete;
    Stm32Pwm &operator=(const Stm32Pwm &) = delete;

    bool set_duty_ratio(float ratio) noexcept override;
    [[nodiscard]] float duty_ratio() const noexcept override;

    bool start() noexcept override;
    void stop() noexcept override;
    [[nodiscard]] bool is_running() const noexcept override;

    bool write_sequence(const float *ratios, std::size_t count,
                        std::uint32_t timeout_ms) noexcept override;

private:
    static constexpr std::size_t MAX_SEQUENCE = 512U;

    [[nodiscard]] std::uint32_t compare_from_ratio(float ratio) const noexcept;
    [[nodiscard]] volatile std::uint32_t *compare_register() const noexcept;

    // 序列是阻塞的,全库共用一块比较值暂存区,不随实例占用内存。
    static std::uint32_t compares_[MAX_SEQUENCE];

    TIM_HandleTypeDef &handle_;
    std::uint32_t channel_;
    bool is_running_{false};
};
}    // namespace unimux::csp::stm32
