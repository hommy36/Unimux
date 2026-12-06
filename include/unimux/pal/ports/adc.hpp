/**
================================================================================

          ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
          ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
          ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
          ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
          ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
           ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
last update: 2026-11-28
================================================================================
 * @brief 提供公共 ADC 端口接口。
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
 * @brief 共用 ADC 端口接口。
 */
class ADCPort
{
public:
    virtual ~ADCPort() = default;

    /**
     * @brief 启动一次转换,按顺序读原始值
     * @param values 存储原始值的缓冲区
     * @param timeout 超时时间
     * @return core::Status 成功返回 core::Ok,否则返回错误码
     */
    [[nodiscard]] virtual core::Status read(std::span<std::uint16_t> values,
                                            core::Duration timeout) noexcept = 0;

    /**
     * @brief 获取已配置的通道数量
     * @return std::size_t 已配置的通道数量
     */
    [[nodiscard]] virtual std::size_t channel_count() const noexcept = 0;

    /**
     * @brief 将原始值转换为电压,单位 V。Vref 与分辨率由实现决定
     * @param raw 原始值
     * @return float 电压值
     */
    [[nodiscard]] virtual float to_voltage(std::uint16_t raw) const noexcept = 0;
};
}    // namespace unimux::pal
