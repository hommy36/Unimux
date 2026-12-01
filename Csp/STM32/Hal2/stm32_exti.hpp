#pragma once
#include "Ports/exti.hpp"
#include "STM32/Hal2/stm32_hal.hpp"
#include <array>
#include <span>

#if USE_HAL_EXTI_MODULE && USE_HAL_GPIO_MODULE && USE_HAL_EXTI_REGISTER_CALLBACKS && \
    USE_HAL_EXTI_USER_DATA
namespace unimux::csp::stm32
{
// 绑定板级 EXTI 句柄。句柄和回调上下文需要覆盖绑定的生命周期。
class Stm32Exti final : public csp::Exti
{
public:
    explicit Stm32Exti(std::span<hal_exti_handle_t *const> handles) noexcept;
    ~Stm32Exti() override;
    Stm32Exti(const Stm32Exti &) = delete;
    Stm32Exti &operator=(const Stm32Exti &) = delete;
    bool attach(Pin pin, Edge edge, PinPull pull, ExtiCallback callback) noexcept override;
    bool detach(Pin pin) noexcept override;

private:
    struct Line
    {
        hal_exti_handle_t *handle{};
        Pin pin{};
        ExtiCallback callback{};
    };
    std::array<Line, 16> lines_{};
};
}    // namespace unimux::csp::stm32
#endif
