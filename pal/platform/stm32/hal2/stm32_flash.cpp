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
#include "unimux/pal/platform/stm32/hal2/stm32_flash.hpp"
#include "unimux/pal/platform/stm32/stm32_dcache.hpp"
#include "unimux/pal/platform/stm32/stm32_interrupt.hpp"
#include <array>
#include <cstring>
#include <limits>

#if USE_HAL_FLASH_MODULE && USE_HAL_FLASH_PROGRAM_BY_ADDR && USE_HAL_FLASH_ERASE_BY_ADDR
namespace unimux::pal::stm32
{
/**
 * @brief 检查区间是否落在 region 内
 * @param offset 相对 region 起点的偏移
 * @param size 长度
 * @return true 完全落在 region 内
 * @return false 越界或长度为 0
 */
bool STM32Flash::is_inside(std::size_t offset, std::size_t size) const noexcept
{
    if (size == 0U)
    {
        return false;
    }
    // offset + size 可能溢出,先比大小再相减。
    if (offset > size_)
    {
        return false;
    }
    return size <= size_ - offset;
}

core::Status STM32Flash::erase(std::size_t offset, std::size_t size) noexcept
{
    using core::Source;
    using core::StatusCode;

    if (!is_inside(offset, size))
    {
        return {StatusCode::OutOfRange, Source::Pal};
    }
    // HAL1 的约定:起点必须是擦除单元的起始偏移。
    if (offset % FLASH_PAGE_SIZE != 0U)
    {
        return {StatusCode::OutOfRange, Source::Pal};
    }
    if (is_blocking_forbidden_context())
    {
        return {StatusCode::InvalidContext, Source::Pal};
    }

    const std::uint64_t pages = (size + FLASH_PAGE_SIZE - 1U) / FLASH_PAGE_SIZE;
    if (pages == 0U || pages > std::numeric_limits<std::size_t>::max() / FLASH_PAGE_SIZE ||
        !is_inside(offset, static_cast<std::size_t>(pages) * FLASH_PAGE_SIZE))
    {
        return {StatusCode::OutOfRange, Source::Pal};
    }

    // 偏移换算成绝对地址,擦除定位都用绝对地址。
    const std::uint32_t address = start_ + static_cast<std::uint32_t>(offset);
    for (std::size_t page = 0U; page < pages; ++page)
    {
        const std::uint32_t target = address + static_cast<std::uint32_t>(page * FLASH_PAGE_SIZE);
        const hal_status_t status =
            HAL_FLASH_EraseByAddr(&flash_, target, FLASH_PAGE_SIZE, 1000U);
        if (status != HAL_OK)
        {
            invalidate_dcache_addr(address, static_cast<std::size_t>(pages) * FLASH_PAGE_SIZE);
            return {StatusCode::PlatformError, Source::Pal, static_cast<std::uint16_t>(status)};
        }
    }
    invalidate_dcache_addr(address, static_cast<std::size_t>(pages) * FLASH_PAGE_SIZE);
    return core::Ok;
}

core::Status STM32Flash::write(std::size_t offset, const std::uint8_t *data,
                               std::size_t size) noexcept
{
    using core::Source;
    using core::StatusCode;

    if (data == nullptr)
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }
    if (!is_inside(offset, size))
    {
        return {StatusCode::OutOfRange, Source::Pal};
    }
    if (offset % 16U != 0U || size % 16U != 0U)
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }
    if (is_blocking_forbidden_context())
    {
        return {StatusCode::InvalidContext, Source::Pal};
    }

    // 偏移换算成绝对地址。
    const std::uint32_t address = start_ + static_cast<std::uint32_t>(offset);

    // 往非 0xFF 的区域写会出问题，先清缓存再确认目标已经擦除。
    invalidate_dcache_addr(address, size);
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
    for (std::size_t index = 0U; index < size; index += 16U)
    {
        std::memcpy(words.data(), data + index, 16U);
        const hal_status_t status =
            HAL_FLASH_ProgramByAddr(&flash_, address + static_cast<std::uint32_t>(index),
                                    words.data(), 16U, 1000U);
        if (status != HAL_OK)
        {
            invalidate_dcache_addr(address, size);
            return {StatusCode::PlatformError, Source::Pal, static_cast<std::uint16_t>(status)};
        }
    }
    invalidate_dcache_addr(address, size);
    return core::Ok;
}

core::Status STM32Flash::read(std::size_t offset, std::uint8_t *data,
                              std::size_t size) const noexcept
{
    using core::Source;
    using core::StatusCode;

    if (data == nullptr)
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }
    if (!is_inside(offset, size))
    {
        return {StatusCode::OutOfRange, Source::Pal};
    }
    // 偏移换算成绝对地址。
    const std::uint32_t address = start_ + static_cast<std::uint32_t>(offset);
    std::memcpy(data, reinterpret_cast<const void *>(address), size);
    return core::Ok;
}

core::Result<EraseUnit> STM32Flash::erase_unit_at(std::size_t offset) const noexcept
{
    if (!is_inside(offset, 1U))
    {
        return {core::StatusCode::OutOfRange, core::Source::Pal};
    }
    // 页大小均匀，直接回退到所在页的起点。
    // 返回相对 region 起点的偏移,不是绝对地址。
    const std::size_t unit_start = (offset / FLASH_PAGE_SIZE) * FLASH_PAGE_SIZE;
    return EraseUnit{unit_start, FLASH_PAGE_SIZE};
}

std::size_t STM32Flash::write_unit() const noexcept
{
    return 16U;
}

std::size_t STM32Flash::size() const noexcept
{
    return size_;
}
}    // namespace unimux::pal::stm32
#endif
