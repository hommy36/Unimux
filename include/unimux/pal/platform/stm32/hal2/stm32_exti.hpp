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
#include "unimux/pal/ports/exti.hpp"
#include "unimux/pal/platform/stm32/hal2/stm32_hal.hpp"
#include <array>
#include <span>

#if USE_HAL_EXTI_MODULE && USE_HAL_GPIO_MODULE && USE_HAL_EXTI_REGISTER_CALLBACKS && \
    USE_HAL_EXTI_USER_DATA
namespace unimux::pal::stm32
{
// 绑定板级 EXTI 句柄。句柄和回调上下文需要覆盖绑定的生命周期。
class STM32EXTI final : public pal::EXTIPort
{
public:
    explicit STM32EXTI(std::span<hal_exti_handle_t *const> handles) noexcept;
    ~STM32EXTI() override;
    STM32EXTI(const STM32EXTI &) = delete;
    STM32EXTI &operator=(const STM32EXTI &) = delete;
    [[nodiscard]] core::Status attach(Pin pin, Edge edge, PinPull pull,
                                      EXTICallback callback) noexcept override;
    [[nodiscard]] core::Status detach(Pin pin) noexcept override;

private:
    struct Line
    {
        hal_exti_handle_t *handle{};
        Pin pin{};
        EXTICallback callback{};
    };
    std::array<Line, 16> lines_{};
};
}    // namespace unimux::pal::stm32
#endif
