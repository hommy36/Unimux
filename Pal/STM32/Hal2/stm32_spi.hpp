#pragma once
#include "Ports/spi.hpp"
#include "STM32/Hal2/stm32_hal.hpp"

#if USE_HAL_SPI_MODULE
namespace unimux::csp::stm32
{
// 同步轮询传输；启用 DMA 时可通过 SpiAsync 提交异步请求。
#if USE_HAL_SPI_DMA
class Stm32Spi final : public SpiBus, public SpiAsync
#else
class Stm32Spi final : public SpiBus
#endif
{
public:
    static constexpr std::size_t DMA_STAGE_SIZE = 352U;

    Stm32Spi(hal_spi_handle_t &spi, csp::Gpio &gpio) noexcept
        : spi_(spi), gpio_(gpio)
    {
    }

    Stm32Spi(const Stm32Spi &) = delete;
    Stm32Spi &operator=(const Stm32Spi &) = delete;

    bool transfer(const SpiRequest &request, std::uint32_t timeout_ms) noexcept override;
#if USE_HAL_SPI_DMA
    ~Stm32Spi() override;
    bool submit(const SpiRequest &request, SpiCompletion done) noexcept override;
    bool abort() noexcept override;
    [[nodiscard]] bool is_busy() const noexcept override;
    static void complete(hal_spi_handle_t *spi, bool ok) noexcept;
#endif
private:
    hal_spi_handle_t &spi_;
    csp::Gpio &gpio_;
};
}    // namespace unimux::csp::stm32
#endif
