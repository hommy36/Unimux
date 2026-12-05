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
 * @brief 提供 STM32 HAL2 FLASH 端口的具体实现。
================================================================================
 */
#include "Platform/STM32/Hal2/stm32_flash.hpp"
#include "Platform/STM32/stm32_interrupt.hpp"
#include <array>
#include <cstring>
#include <limits>

#if USE_HAL_FLASH_MODULE && USE_HAL_FLASH_PROGRAM_BY_ADDR && USE_HAL_FLASH_ERASE_BY_ADDR
namespace unimux::pal::stm32
{
bool STM32Flash::contains(std::uint32_t address, std::size_t size) const noexcept
{
    if (size == 0U || address < start_)
    {
        return false;
    }
    const std::uint64_t offset = static_cast<std::uint64_t>(address) - start_;
    return offset + size <= size_;
}

core::Status STM32Flash::erase(std::uint32_t address, std::size_t size) noexcept
{
    using core::Source;
    using core::StatusCode;

    if (!contains(address, size))
    {
        return {StatusCode::OutOfRange, Source::Pal};
    }
    // HAL1 的约定:起点必须是擦除单元的起始地址。
    if (address % FLASH_PAGE_SIZE != 0U)
    {
        return {StatusCode::OutOfRange, Source::Pal};
    }
    if (is_blocking_forbidden_context())
    {
        return {StatusCode::InvalidContext, Source::Pal};
    }

    const std::uint64_t pages = (size + FLASH_PAGE_SIZE - 1U) / FLASH_PAGE_SIZE;
    if (pages == 0U || pages > std::numeric_limits<std::size_t>::max() / FLASH_PAGE_SIZE ||
        !contains(address, static_cast<std::size_t>(pages) * FLASH_PAGE_SIZE))
    {
        return {StatusCode::OutOfRange, Source::Pal};
    }

    for (std::size_t page = 0U; page < pages; ++page)
    {
        const std::uint32_t target = address + static_cast<std::uint32_t>(page * FLASH_PAGE_SIZE);
        const hal_status_t status =
            HAL_FLASH_EraseByAddr(&flash_, target, FLASH_PAGE_SIZE, 1000U);
        if (status != HAL_OK)
        {
            return {StatusCode::PlatformError, Source::Pal, static_cast<std::uint16_t>(status)};
        }
    }
    return core::Ok;
}

core::Status STM32Flash::write(std::uint32_t address, const std::uint8_t *data,
                               std::size_t size) noexcept
{
    using core::Source;
    using core::StatusCode;

    if (data == nullptr)
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }
    if (!contains(address, size))
    {
        return {StatusCode::OutOfRange, Source::Pal};
    }
    if (address % 16U != 0U || size % 16U != 0U)
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }
    if (is_blocking_forbidden_context())
    {
        return {StatusCode::InvalidContext, Source::Pal};
    }

    // 往非 0xFF 的区域写会出问题，先确认目标已经擦除。
    const auto *current = reinterpret_cast<const std::uint8_t *>(address);
    for (std::size_t index = 0U; index < size; ++index)
    {
        if (current[index] != 0xFFU)
        {
            return {StatusCode::NotReady, Source::Pal};
        }
    }

    const hal_status_t mode_status =
        HAL_FLASH_SetProgrammingMode(&flash_, HAL_FLASH_PROGRAM_QUADWORD);
    if (mode_status != HAL_OK)
    {
        return {StatusCode::PlatformError, Source::Pal, static_cast<std::uint16_t>(mode_status)};
    }

    std::array<std::uint32_t, 4> words{};
    for (std::size_t offset = 0U; offset < size; offset += 16U)
    {
        std::memcpy(words.data(), data + offset, 16U);
        const hal_status_t status =
            HAL_FLASH_ProgramByAddr(&flash_, address + static_cast<std::uint32_t>(offset),
                                    words.data(), 16U, 1000U);
        if (status != HAL_OK)
        {
            return {StatusCode::PlatformError, Source::Pal, static_cast<std::uint16_t>(status)};
        }
    }
    return core::Ok;
}

core::Status STM32Flash::read(std::uint32_t address, std::uint8_t *data,
                              std::size_t size) const noexcept
{
    using core::Source;
    using core::StatusCode;

    if (data == nullptr)
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }
    if (!contains(address, size))
    {
        return {StatusCode::OutOfRange, Source::Pal};
    }
    std::memcpy(data, reinterpret_cast<const void *>(address), size);
    return core::Ok;
}

core::Result<EraseUnit> STM32Flash::erase_unit_at(std::uint32_t address) const noexcept
{
    if (!contains(address, 1U))
    {
        return {core::StatusCode::OutOfRange, core::Source::Pal};
    }
    // 页大小均匀，直接回退到所在页的起点。
    const std::uint32_t offset = (address - start_) % FLASH_PAGE_SIZE;
    return EraseUnit{address - offset, FLASH_PAGE_SIZE};
}

std::size_t STM32Flash::write_unit() const noexcept
{
    return 16U;
}
}    // namespace unimux::pal::stm32
#endif
