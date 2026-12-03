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
 * @brief 提供公共 PWM 端口接口。
================================================================================
 */
#pragma once
#include "status.hpp"
#include "time.hpp"
#include <cstddef>
#include <cstdint>
#include <span>

namespace unimux::csp
{
/**
 * @brief 单路 PWM 输出
 * @note 频率和计数周期由外设初始化决定,本接口只改占空比
 */
class PwmChannel
{
public:
    virtual ~PwmChannel() = default;

    /**
     * @brief 设置占空比
     * @param ratio 占空比，范围 0.0~1.0
     * @return core::Status 状态
     */
    virtual core::Status set_duty_ratio(float ratio) noexcept = 0;

    /**
     * @brief 获取当前占空比
     * @return float 当前占空比，范围 0.0~1.0
     */
    [[nodiscard]] virtual float duty_ratio() const noexcept = 0;

    /**
     * @brief 启动输出
     * @return core::Status 状态
     */
    virtual core::Status start() noexcept = 0;

    /**
     * @brief 停止输出
     * @return core::Status 状态
     */
    virtual core::Status stop() noexcept = 0;

    /**
     * @brief 判断 PWM 输出是否正在运行
     * @return true 正在运行
     * @return false 未运行
     */
    [[nodiscard]] virtual bool is_running() const noexcept = 0;
};

/**
 * @brief 流式 PWM DMA 输出
 * @note 用于 WS2812 这类把数据编码在占空比里的负载，发完即停，不会保存占空比状态
 */
class PwmStream
{
public:
    virtual ~PwmStream() = default;

    /**
     * @brief 写入占空比流
     * @param ratios 占空比序列，范围 0.0~1.0
     * @param timeout 超时时间
     * @return core::Status 状态
     */
    virtual core::Status write_stream(std::span<const float> ratios, core::Duration timeout) noexcept = 0;
};
}    // namespace unimux::csp
