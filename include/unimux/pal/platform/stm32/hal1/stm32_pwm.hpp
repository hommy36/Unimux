/**
================================================================================

          ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
          ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
          ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
          ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
          ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
           ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
last update: 2026-12-03
================================================================================
 * @brief 提供 STM32 HAL1 PWM 输出的接口。
================================================================================
 */
#pragma once
#include "unimux/pal/ports/pwm.hpp"
#include "unimux/pal/platform/stm32/hal1/stm32_hal.hpp"
#include "unimux/core/time.hpp"
#include <cstddef>
#include <cstdint>
#include <span>

namespace unimux::pal::stm32
{
/**
 * @brief STM32 PWM 输出的 HAL1 实现
 */
class STM32PWM final : public PWMPort, public PWMStream
{
public:
    /**
     * @brief 构造函数
     * @param handle TIM 句柄
     * @param channel PWM 通道
     */
    STM32PWM(TIM_HandleTypeDef &handle, std::uint32_t channel) noexcept;

    STM32PWM(const STM32PWM &) = delete;
    STM32PWM &operator=(const STM32PWM &) = delete;

    /**
     * @brief 设置占空比
     * @param ratio 占空比，范围 0.0~1.0
     * @return core::Status 状态
     */
    core::Status set_duty_ratio(float ratio) noexcept override;

    /**
     * @brief 获取当前占空比
     * @return float 当前占空比，范围 0.0~1.0
     */
    [[nodiscard]] float duty_ratio() const noexcept override;

    /**
     * @brief 启动输出
     * @return core::Status 状态
     */
    core::Status start() noexcept override;

    /**
     * @brief 停止输出
     * @return core::Status 状态
     */
    core::Status stop() noexcept override;

    /**
     * @brief 判断 PWM 输出是否正在运行
     * @return true 正在运行
     * @return false 未运行
     */
    [[nodiscard]] bool is_running() const noexcept override;

    /**
     * @brief 写入占空比序列
     * @param ratios 占空比序列，范围 0.0~1.0
     * @param timeout 超时时间
     * @return core::Status 状态
     */
    core::Status write_stream(std::span<const float> ratios, core::Duration timeout) noexcept override;

private:
    static constexpr std::size_t MAX_STREAM = 512U;    // 最大流长度

    [[nodiscard]] std::uint32_t compare_from_ratio(float ratio) const noexcept;    // 占空比转比较值
    [[nodiscard]] volatile std::uint32_t *compare_register() const noexcept;       // 获取比较值寄存器指针

    // 流式输出是阻塞的，暂存区全库共用一份，不随实例增加占用内存；
    // 因此同一时刻只允许一路输出，由 stream_busy_ 串行化。
    static std::uint32_t compares_[MAX_STREAM];
    static bool stream_busy_;    // 共享暂存区是否被占用

    TIM_HandleTypeDef &handle_;    // TIM 句柄
    std::uint32_t channel_;        // PWM 通道
    bool is_running_{false};       // 是否正在运行
};
}    // namespace unimux::pal::stm32
