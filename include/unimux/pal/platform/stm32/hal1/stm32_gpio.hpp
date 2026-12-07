// ================================================================================
//
//           ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
//           ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
//           ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
//           ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
//           ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
//            ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
//
// ================================================================================

/**
 * @file stm32_gpio.hpp
 * @brief 提供 STM32 HAL1 GPIO 的具体实现。
 * @date 2026-12-01
 */
#pragma once
#include "unimux/pal/platform/stm32/stm32_pin_codec.hpp"

namespace unimux::pal::stm32
{
/**
 * @brief STM32 HAL1 的 GPIO 的实现
 */
class STM32GPIO final : public GPIO
{
public:
    /**
     * @brief 设置引脚为输入模式
     * @param pin 引脚
     * @param pull 上下拉
     * @return core::Status 状态,引脚非法返回 InvalidArgument
     */
    [[nodiscard]] core::Status set_input(Pin pin, PinPull pull) noexcept override;

    /**
     * @brief 设置引脚为输出模式
     * @param pin 引脚
     * @param type 输出类型
     * @param initial_high 初始电平,在切换到输出模式前写入,避免配置瞬间产生毛刺
     * @param speed 输出速度
     * @return core::Status 状态,引脚非法返回 InvalidArgument
     */
    [[nodiscard]] core::Status set_output(Pin pin, PinOutputType type, bool initial_high = false,
                                           PinSpeed speed = PinSpeed::Low) noexcept override;

    /**
     * @brief 写入引脚状态
     * @param pin 引脚
     * @param high 高电平
     */
    void write(Pin pin, bool high) noexcept override;

    /**
     * @brief 读取引脚状态
     * @param pin 引脚
     * @return core::Result<bool> 成功时为引脚电平,引脚非法返回 InvalidArgument
     */
    [[nodiscard]] core::Result<bool> read(Pin pin) const noexcept override;
};
}    // namespace unimux::pal::stm32
