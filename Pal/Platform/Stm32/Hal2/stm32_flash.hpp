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
 * @brief 提供 STM32 HAL2 FLASH 端口的接口。
================================================================================
 */
#pragma once
#include "Ports/flash.hpp"
#include "Platform/STM32/Hal2/stm32_hal.hpp"
#include <cstddef>
#include <cstdint>

#if USE_HAL_FLASH_MODULE && USE_HAL_FLASH_PROGRAM_BY_ADDR && USE_HAL_FLASH_ERASE_BY_ADDR
namespace unimux::pal::stm32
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

    core::Status erase(std::uint32_t address, std::size_t size) noexcept override;
    core::Status write(std::uint32_t address, const std::uint8_t *data,
                       std::size_t size) noexcept override;
    core::Status read(std::uint32_t address, std::uint8_t *data,
                      std::size_t size) const noexcept override;
    [[nodiscard]] core::Result<EraseUnit> erase_unit_at(std::uint32_t address) const noexcept override;
    [[nodiscard]] std::size_t write_unit() const noexcept override;

private:
    bool contains(std::uint32_t address, std::size_t size) const noexcept;
    hal_flash_handle_t &flash_;
    std::uint32_t start_;
    std::size_t size_;
};
}    // namespace unimux::pal::stm32
#endif
