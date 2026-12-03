#pragma once
#include "Ports/pwm.hpp"
#include "STM32/Hal1/stm32_hal.hpp"
#include "time.hpp"
#include <cstddef>
#include <cstdint>
#include <span>

namespace unimux::csp::stm32
{
/**
 * @brief STM32 PWM 输出的 HAL1 实现
 */
class Stm32Pwm final : public PwmChannel, public PwmStream
{
public:
    /**
     * @brief 构造函数
     * @param handle TIM 句柄
     * @param channel PWM 通道
     */
    Stm32Pwm(TIM_HandleTypeDef &handle, std::uint32_t channel) noexcept;

    Stm32Pwm(const Stm32Pwm &) = delete;
    Stm32Pwm &operator=(const Stm32Pwm &) = delete;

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

    // 序列是阻塞的，全库共用一块比较值缓冲区，不随实例增加占用内存。
    static std::uint32_t compares_[MAX_STREAM];

    TIM_HandleTypeDef &handle_;    // TIM 句柄
    std::uint32_t channel_;        // PWM 通道
    bool is_running_{false};       // 是否正在运行
};
}    // namespace unimux::csp::stm32
