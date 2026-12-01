#pragma once
#include "Ports/flash.hpp"
#include "STM32/Hal2/stm32_hal.hpp"

#if USE_HAL_FLASH_MODULE && USE_HAL_FLASH_PROGRAM_BY_ADDR && USE_HAL_FLASH_ERASE_BY_ADDR
namespace unimux::csp::stm32
{
// 在板级预留的数据区内按页擦除、按 16 字节编程。
class Stm32Flash final : public FlashPort
{
public:
    Stm32Flash(hal_flash_handle_t &flash, std::uint32_t region_start,
               std::size_t region_size) noexcept
        : flash_(flash), start_(region_start), size_(region_size)
    {
    }

    Stm32Flash(const Stm32Flash &) = delete;
    Stm32Flash &operator=(const Stm32Flash &) = delete;

    bool erase(std::uint32_t address, std::size_t size) noexcept override;
    bool write(std::uint32_t address, const std::uint8_t *data, std::size_t size) noexcept override;
    bool read(std::uint32_t address, std::uint8_t *data, std::size_t size) const noexcept override;
    [[nodiscard]] EraseUnit erase_unit_at(std::uint32_t address) const noexcept override;
    [[nodiscard]] std::size_t write_granularity() const noexcept override
    {
        return 16U;
    }

private:
    bool contains(std::uint32_t address, std::size_t size) const noexcept;
    hal_flash_handle_t &flash_;
    std::uint32_t start_;
    std::size_t size_;
};
}    // namespace unimux::csp::stm32
#endif
