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
#include "Ports/spi.hpp"
#include "Platform/STM32/Hal2/stm32_hal.hpp"
#include <cstddef>
#include <cstdint>

#if USE_HAL_SPI_MODULE
namespace unimux::pal::stm32
{
// 同步段式传输；启用 DMA 时通过 SpiAsync 提交单段异步请求。
class Stm32Spi final : public SpiBus, public SpiAsync
{
public:
    static constexpr std::size_t DMA_STAGE_SIZE = 352U;

    Stm32Spi(hal_spi_handle_t &spi, pal::Gpio &gpio) noexcept;
    ~Stm32Spi() override;

    Stm32Spi(const Stm32Spi &) = delete;
    Stm32Spi &operator=(const Stm32Spi &) = delete;

    core::Status transfer(const SpiRequest &request, core::Duration timeout) noexcept override;
    core::Status submit(const SpiRequest &request, SpiCompletion callback) noexcept override;
    core::Status abort() noexcept override;
    [[nodiscard]] bool is_busy() const noexcept override;

    // 供 HAL 回调入口使用。
    static void dispatch_complete(hal_spi_handle_t *handle) noexcept;
    static void dispatch_error(hal_spi_handle_t *handle) noexcept;

private:
    enum class State : std::uint8_t
    {
        Idle,
        Pending,
        Blocking,
        Aborting,
    };

    [[nodiscard]] static Stm32Spi *find(hal_spi_handle_t *handle) noexcept;
    [[nodiscard]] bool is_ready() const noexcept;
    [[nodiscard]] bool claim(State target) noexcept;
    void release_idle() noexcept;
    void finish_dma(core::Status status) noexcept;
    void write_cs(bool high) noexcept;

    hal_spi_handle_t &spi_;
    pal::Gpio &gpio_;
    std::uint8_t slot_{0xFFU};

    // 任务与中断共同访问，读写都在 PRIMASK 临界区或 volatile 下进行。
    volatile State state_{State::Idle};

    SpiSegment active_segment_{};
    std::size_t active_size_{0U};
    SpiCompletion done_callback_{};
    Pin cs_{NO_CS};
};
}    // namespace unimux::pal::stm32
#endif
