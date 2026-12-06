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
 * @brief 提供基于 DWT 的 STM32 单调时钟接口。
================================================================================
 */
#pragma once
#include "unimux/pal/ports/clock.hpp"
#include "unimux/core/status.hpp"
#include <cstdint>

namespace unimux::pal::stm32
{
/**
 * @brief 基于 DWT CYCCNT 的单调时钟。
 * @note 时间原点为计数器开始计数的时刻;init() 不清零 CYCCNT,避免破坏运行时间统计。
 * @note now() 和 delay_us() 都会短暂关中断完成回绕扩展,不要在超高频循环里调用。
 * @note 每个内核只创建一个实例;DWT 是内核级外设,多个实例会各自维护回绕状态。
 */
class STM32Clock final : public Clock
{
public:
    STM32Clock() noexcept;
    ~STM32Clock() override;

    STM32Clock(const STM32Clock &) = delete;
    STM32Clock &operator=(const STM32Clock &) = delete;

    /**
     * @brief 初始化时钟,频率取 SystemCoreClock。
     * @note 时钟使能属于框架职责(CubeMX 不管 DWT),所以这一步进端口契约,
     *       板级装配通过 pal::Clock 就能完成。
     * @return core::Status Ok 表示可用;InvalidArgument 表示频率为 0;
     *         Unsupported 表示内核没有 CYCCNT 或无法使能。
     */
    [[nodiscard]] core::Status init() noexcept override;

    /**
     * @brief 初始化时钟并指定核心时钟频率。
     * @note 这个重载不参与端口契约,给需要显式频率的场合用。
     * @param core_clock_hz 核心时钟频率
     * @return core::Status Ok 表示可用;InvalidArgument 表示频率为 0;
     *         Unsupported 表示内核没有 CYCCNT 或无法使能。
     */
    [[nodiscard]] core::Status init(std::uint32_t core_clock_hz) noexcept;

    /**
     * @brief 检查时钟是否初始化。
     * @return true 已初始化, false 未初始化
     */
    [[nodiscard]] bool is_ready() const noexcept override;

    /**
     * @brief 获取时钟频率。
     * @return 时钟频率
     */
    [[nodiscard]] std::uint32_t frequency_hz() const noexcept
    {
        return frequency_hz_;
    }

    /**
     * @brief 获取当前时间戳。
     * @return 当前时间戳
     */
    core::TimePoint now() noexcept override;

    /**
     * @brief 延时指定微秒数。
     * @param microseconds 微秒数
     */
    void delay_us(std::uint32_t microseconds) noexcept override;

private:
    /**
     * @brief 读取 CYCCNT 并更新回绕扩展
     * @return 扩展后的 64 位周期数
     * @note 调用方保证时钟已初始化;函数内部短暂关中断。
     */
    std::uint64_t sample_total_cycles() noexcept;

    static bool instance_created_;

    std::uint32_t frequency_hz_{0U};
    std::uint32_t last_cycles_{0U};
    std::uint32_t wrap_count_{0U};
};
}    // namespace unimux::pal::stm32
