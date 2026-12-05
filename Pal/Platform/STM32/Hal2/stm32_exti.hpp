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
 * @brief 提供 STM32 HAL2 EXTI 端口的接口。
================================================================================
 */
#pragma once
#include "Ports/exti.hpp"
#include "Platform/STM32/Hal2/stm32_hal.hpp"
#include <array>
#include <span>

#if USE_HAL_EXTI_MODULE && USE_HAL_GPIO_MODULE && USE_HAL_EXTI_REGISTER_CALLBACKS && \
    USE_HAL_EXTI_USER_DATA
namespace unimux::pal::stm32
{
// 绑定板级 EXTI 句柄。句柄和回调上下文需要覆盖绑定的生命周期。
class Stm32Exti final : public pal::Exti
{
public:
    explicit Stm32Exti(std::span<hal_exti_handle_t *const> handles) noexcept;
    ~Stm32Exti() override;
    Stm32Exti(const Stm32Exti &) = delete;
    Stm32Exti &operator=(const Stm32Exti &) = delete;
    [[nodiscard]] core::Status attach(Pin pin, Edge edge, PinPull pull,
                                      ExtiCallback callback) noexcept override;
    [[nodiscard]] core::Status detach(Pin pin) noexcept override;

private:
    struct Line
    {
        hal_exti_handle_t *handle{};
        Pin pin{};
        ExtiCallback callback{};
    };
    std::array<Line, 16> lines_{};
};
}    // namespace unimux::pal::stm32
#endif
