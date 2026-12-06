/**
================================================================================

          ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
          ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
          ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
          ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
          ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
           ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
last update: 2026-12-05
================================================================================
 * @brief 提供 STM32 HAL1 独立看门狗(IWDG)的具体实现。
================================================================================
 */
#pragma once
#include "unimux/pal/ports/watchdog.hpp"
#include "unimux/pal/platform/stm32/hal1/stm32_hal.hpp"
#include <cstdint>

// HAL 没有打开 IWDG 模块时不提供该实现。
#if defined(HAL_IWDG_MODULE_ENABLED)

namespace unimux::pal::stm32
{
/**
 * @brief STM32 独立看门狗(IWDG)的端口实现
 * @note IWDG 一旦启动就不能停,只能靠复位关掉,所以契约里没有 stop()。
 * @note 计数器由 LSI 驱动,LSI 的频率本身有偏差,实际超时时间跟请求值差一点是正常的。
 */
class STM32IWDG final : public WatchdogPort
{
public:
    /**
     * @brief 构造函数
     * @param handle STM32 HAL1 IWDG 句柄
     * @param lsi_hz LSI 频率,默认 32000Hz
     */
    explicit STM32IWDG(IWDG_HandleTypeDef &handle, std::uint32_t lsi_hz = 32000U) noexcept;

    /**
     * @brief 启动看门狗
     * @note 超时时间会被换算成预分频和重装值;请求的超时短于硬件能表达的间隔时按最短间隔执行。
     * @note 已经运行再调用是允许的:HAL 会返回 Ok,但 IWDG 的 PRER/RLR 上电后只能写一次,
     *       第一次启动之后的重新配置不会生效。
     * @param timeout 超时时间
     * @return core::Status 状态
     */
    [[nodiscard]] core::Status init(core::Duration timeout) noexcept override;

    /**
     * @brief 喂狗(重装计数器)
     * @return core::Status 状态
     */
    [[nodiscard]] core::Status kick() noexcept override;

    /**
     * @brief 看门狗是否在运行
     * @return true 在运行
     * @return false 未启动
     */
    [[nodiscard]] bool is_running() const noexcept override;

private:
    IWDG_HandleTypeDef &handle_;    // STM32 HAL1 IWDG 句柄
    std::uint32_t lsi_hz_{32000U};  // LSI 频率
    bool running_{false};           // 是否已经启动
};
}    // namespace unimux::pal::stm32

#endif    // HAL_IWDG_MODULE_ENABLED
