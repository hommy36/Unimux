#pragma once
#include "Ports/i2c.hpp"
#include "STM32/Hal2/stm32_hal.hpp"

#if USE_HAL_I2C_MODULE
namespace unimux::pal::stm32
{
// 7 位地址主机。组合读取使用 1 或 2 字节寄存器地址。
#if USE_HAL_I2C_DMA
class Stm32I2c final : public I2cBus, public I2cAsync
#else
class Stm32I2c final : public I2cBus
#endif
{
public:
    static constexpr std::size_t DMA_STAGE_SIZE = 256U;

    using Reinitialize = bool (*)(hal_i2c_handle_t &);
    Stm32I2c(hal_i2c_handle_t &bus, Reinitialize reinitialize) noexcept
        : bus_(bus), reinitialize_(reinitialize)
    {
    }

    Stm32I2c(const Stm32I2c &) = delete;
    Stm32I2c &operator=(const Stm32I2c &) = delete;

    bool write(std::uint8_t address, const std::uint8_t *data, std::size_t size,
               std::uint32_t timeout_ms) noexcept override;
    bool read(std::uint8_t address, std::uint8_t *data, std::size_t size,
              std::uint32_t timeout_ms) noexcept override;
    bool write_read(std::uint8_t address, const std::uint8_t *tx, std::size_t tx_size,
                    std::uint8_t *rx, std::size_t rx_size,
                    std::uint32_t timeout_ms) noexcept override;
    bool recover() noexcept override;
#if USE_HAL_I2C_DMA
    ~Stm32I2c() override;
    bool submit(const I2cRequest &request, I2cCompletion done) noexcept override;
    bool abort() noexcept override;
    [[nodiscard]] bool is_busy() const noexcept override;
    static void finish(hal_i2c_handle_t *bus, bool ok) noexcept;
#endif

private:
    hal_i2c_handle_t &bus_;
    Reinitialize reinitialize_;
};
}    // namespace unimux::pal::stm32
#endif
