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
#include "unimux/pal/ports/flash.hpp"
#include "unimux/pal/platform/stm32/hal2/stm32_hal.hpp"
#include <cstddef>
#include <cstdint>

#if USE_HAL_FLASH_MODULE && USE_HAL_FLASH_PROGRAM_BY_ADDR && USE_HAL_FLASH_ERASE_BY_ADDR
namespace unimux::pal::stm32
{
// 在板级预留的数据区内按页擦除、按 16 字节编程。
// 对外只暴露相对 region 起点的偏移,绝对地址换算留在后端里。
class STM32Flash final : public FlashPort
{
public:
    STM32Flash(hal_flash_handle_t &flash, std::uint32_t region_start,
               std::size_t region_size) noexcept
        : flash_(flash), start_(region_start), size_(region_size)
    {
    }

    STM32Flash(const STM32Flash &) = delete;
    STM32Flash &operator=(const STM32Flash &) = delete;

    core::Status erase(std::size_t offset, std::size_t size) noexcept override;
    core::Status write(std::size_t offset, const std::uint8_t *data,
                       std::size_t size) noexcept override;
    core::Status read(std::size_t offset, std::uint8_t *data,
                      std::size_t size) const noexcept override;
    [[nodiscard]] core::Result<EraseUnit> erase_unit_at(std::size_t offset) const noexcept override;
    [[nodiscard]] std::size_t write_unit() const noexcept override;
    [[nodiscard]] std::size_t size() const noexcept override;

private:
    bool is_inside(std::size_t offset, std::size_t size) const noexcept;
    hal_flash_handle_t &flash_;
    std::uint32_t start_;
    std::size_t size_;
};
}    // namespace unimux::pal::stm32
#endif
