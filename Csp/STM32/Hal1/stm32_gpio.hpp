/**
================================================================================

          ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
          ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
          ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
          ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
          ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
           ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝

last update: 2026-12-01
================================================================================
 * @brief 提供 STM32 HAL1 GPIO 的具体实现。
================================================================================
 */
#pragma once
#include "STM32/stm32_pin.hpp"

namespace unimux::csp::stm32
{
/**
 * @brief STM32 HAL1 的 GPIO 的实现
 */
class Stm32Gpio final : public Gpio
{
public:
    /**
     * @brief 设置引脚为输入模式
     * @param pin 引脚
     * @param pull 上下拉
     * @return true 成功
     */
    bool set_input(Pin pin, PinPull pull) noexcept override;

    /**
     * @brief 设置引脚为输出模式
     * @param pin 引脚
     * @param type 输出类型
     * @param speed 输出速度
     * @return true 成功
     */
    bool set_output(Pin pin, PinOutputType type, bool initial_high = false,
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
     * @param high 引脚状态
     * @return true 成功
     */
    std::optional<bool> read(Pin pin) const noexcept override;
};
}    // namespace unimux::csp::stm32
