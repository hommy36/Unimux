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
 * @brief 提供 STM32 HAL2 SPI 端口的接口。
================================================================================
 */
#pragma once
#include "unimux/pal/ports/spi.hpp"
#include "unimux/pal/platform/stm32/hal2/stm32_hal.hpp"
#include <cstddef>
#include <cstdint>

#if USE_HAL_SPI_MODULE
namespace unimux::pal::stm32
{
// 同步段式传输；启用 DMA 时通过 submit() 提交单段异步请求。
class STM32SPI final : public SPIPort
{
public:
    static constexpr std::size_t DMA_STAGE_SIZE = 352U;

    STM32SPI(hal_spi_handle_t &spi, pal::GPIO &gpio) noexcept;
    ~STM32SPI() override;

    STM32SPI(const STM32SPI &) = delete;
    STM32SPI &operator=(const STM32SPI &) = delete;

    core::Status submit(const SPIRequest &request, SPICompletion callback) noexcept override;
    core::Status abort() noexcept override;
    [[nodiscard]] bool is_busy() const noexcept override;

    // 供 HAL 回调入口使用。
    static void dispatch_complete(hal_spi_handle_t *handle) noexcept;
    static void dispatch_error(hal_spi_handle_t *handle) noexcept;

protected:
    // 契约里 transfer 是 protected:调用方用 write/read/write_read 这些公有包装。
    core::Status transfer(const SPIRequest &request, core::Duration timeout) noexcept override;

private:
    enum class State : std::uint8_t
    {
        Idle,
        Pending,
        Blocking,
        Aborting,
    };

    [[nodiscard]] static STM32SPI *find(hal_spi_handle_t *handle) noexcept;
    [[nodiscard]] bool is_ready() const noexcept;
    [[nodiscard]] bool claim(State target) noexcept;
    void release_idle() noexcept;
    void finish_dma(core::Status status) noexcept;
    void write_cs(bool high) noexcept;

    hal_spi_handle_t &spi_;
    pal::GPIO &gpio_;
    std::uint8_t slot_{0xFFU};

    // HAL 回调的注册结果。构造时注册一次;失败则异步永远收不到完成通知,
    // 于是 submit() 直接拒绝,而不是发一个永远不回调的传输。
    // 弱符号回调路径(USE_HAL_SPI_REGISTER_CALLBACKS=0)不需要注册,恒为 true。
    bool callbacks_ready_{true};

    // 任务与中断共同访问，读写都在 PRIMASK 临界区或 volatile 下进行。
    volatile State state_{State::Idle};

    SPISegment active_segment_{};
    std::size_t active_size_{0U};
    SPICompletion done_callback_{};
    const CSPin *cs_{nullptr};    // 本次事务的片选,nullptr 表示不控制
};
}    // namespace unimux::pal::stm32
#endif
