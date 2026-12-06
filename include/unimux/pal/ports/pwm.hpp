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
#include "unimux/core/status.hpp"
#include "unimux/core/time.hpp"
#include <cstddef>
#include <cstdint>
#include <span>

namespace unimux::pal
{
/**
 * @brief 单路 PWM 输出端口
 * @note 频率和计数周期由外设初始化决定,本接口只改占空比。
 * @note 名字不用 Channel:Channel 在嵌入式语境里指「定时器的一个通道」这个从属句柄,
 *       而这里是一个完整可独立控制的 PWM 输出,语义上是端口。
 */
class PWMPort
{
public:
    virtual ~PWMPort() = default;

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
 * @note 契约要求:write_stream() 返回后,该通道的占空比状态是未定义的。调用方不得依赖
 *       「停在最后一拍」还是「归零」——否则换一个后端行为就变,WS2812 会偶发把最后
 *       一颗灯的颜色保持住。这是刻意留白,不是实现缺陷。
 */
class PWMStream
{
public:
    virtual ~PWMStream() = default;

    /**
     * @brief 写入占空比流
     * @param ratios 占空比序列，范围 0.0~1.0
     * @param timeout 超时时间
     * @return core::Status 状态
     */
    virtual core::Status write_stream(std::span<const float> ratios, core::Duration timeout) noexcept = 0;
};
}    // namespace unimux::pal
