/**
================================================================================

          ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
          ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
          ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
          ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
          ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
           ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
last update: 2026-12-07
================================================================================
 * @brief 提供 STM32 HAL1 硬件定时器周期中断的具体实现。
================================================================================
 */
#pragma once
#include "unimux/pal/ports/timer.hpp"
#include "unimux/pal/platform/stm32/hal1/stm32_hal.hpp"
#include <cstdint>

// HAL 没有打开 TIM 模块时不提供该实现。
#if defined(HAL_TIM_MODULE_ENABLED)

namespace unimux::pal::stm32
{
/**
 * @brief STM32 HAL1 的硬件定时器周期中断实现
 * @note 只做「按周期触发更新中断」,不配置引脚也不复用为 PWM;时基由 CubeMX 配好,
 *       本类只改重装值并启停更新中断。
 */
class STM32Timer final : public TimerPort
{
public:
    /**
     * @brief 构造函数
     * @param handle STM32 HAL1 TIM 句柄
     * @param counter_hz 计数器时钟频率(已过分频后的计数速率),用于把周期换算成重装值
     */
    STM32Timer(TIM_HandleTypeDef &handle, std::uint32_t counter_hz) noexcept;
    ~STM32Timer() override;

    STM32Timer(const STM32Timer &) = delete;
    STM32Timer &operator=(const STM32Timer &) = delete;

    /**
     * @brief 以 period 为周期启动更新中断
     * @note 已经启动时只更新周期,不重复启动,返回 Ok。
     * @param period 周期
     * @return core::Status Ok 表示已启动;InvalidArgument 表示参数非法;
     *         OutOfRange 表示周期换算后超出 16 位重装值;PlatformError 表示 HAL 启动失败。
     */
    [[nodiscard]] core::Status start(core::Duration period) noexcept override;

    /**
     * @brief 停止更新中断
     * @return core::Status 状态
     */
    [[nodiscard]] core::Status stop() noexcept override;

    /**
     * @brief 绑定周期回调
     * @note 运行期改绑安全:写侧关中断赋值,中断侧在临界区内取副本、临界区外调用。
     * @param callback 回调
     */
    void set_callback(Callback callback) noexcept override;

    /**
     * @brief 定时器是否在产生周期中断
     * @return true 在运行
     * @return false 未启动
     */
    [[nodiscard]] bool is_running() const noexcept override;

    /**
     * @brief 供 HAL 回调入口使用
     * @param handle TIM 句柄
     */
    static void dispatch_period_elapsed(TIM_HandleTypeDef *handle) noexcept;

private:
    /**
     * @brief 按句柄查找实例
     * @param handle TIM 句柄
     * @return STM32Timer* 实例指针,找不到返回 nullptr
     */
    [[nodiscard]] static STM32Timer *find(TIM_HandleTypeDef *handle) noexcept;

    TIM_HandleTypeDef &handle_;
    std::uint32_t counter_hz_{0U};
    std::uint8_t slot_{0xFFU};
    Callback callback_{};
    bool is_running_{false};
};
}    // namespace unimux::pal::stm32

#endif    // HAL_TIM_MODULE_ENABLED
