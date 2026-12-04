#include "STM32/Hal2/stm32_flash.hpp"
#include <array>
#include <cstring>

#if USE_HAL_FLASH_MODULE && USE_HAL_FLASH_PROGRAM_BY_ADDR && USE_HAL_FLASH_ERASE_BY_ADDR
namespace unimux::pal::stm32
{
bool Stm32Flash::contains(std::uint32_t address, std::size_t size) const noexcept
{
    const std::uint32_t capacity = FLASH_SIZE;
    if (!size || start_ < FLASH_BASE || start_ - FLASH_BASE >= capacity ||
        size_ > capacity - (start_ - FLASH_BASE) || address < start_)
    {
        return false;
    }
    const auto offset = address - start_;
    return offset < size_ && size <= size_ - offset;
}

bool Stm32Flash::erase(std::uint32_t address, std::size_t size) noexcept
{
    if (__get_IPSR() || __get_PRIMASK() || address % FLASH_PAGE_SIZE || !contains(address, size))
    {
        return false;
    }
    const auto pages = 1U + (size - 1U) / FLASH_PAGE_SIZE;
    if (!contains(address, pages * FLASH_PAGE_SIZE))
    {
        return false;
    }
    for (std::size_t page = 0; page < pages; ++page)
    {
        if (HAL_FLASH_EraseByAddr(&flash_, address + page * FLASH_PAGE_SIZE, FLASH_PAGE_SIZE,
                                  1000U) != HAL_OK)
        {
            return false;
        }
    }
    return true;
}

bool Stm32Flash::write(std::uint32_t address, const std::uint8_t *data, std::size_t size) noexcept
{
    if (!data || __get_IPSR() || __get_PRIMASK() || address % 16U || size % 16U ||
        !contains(address, size) ||
        HAL_FLASH_SetProgrammingMode(&flash_, HAL_FLASH_PROGRAM_QUADWORD) != HAL_OK)
    {
        return false;
    }
    std::array<std::uint32_t, 4> words{};
    for (std::size_t offset = 0; offset < size; offset += 16U)
    {
        std::memcpy(words.data(), data + offset, 16U);
        if (HAL_FLASH_ProgramByAddr(&flash_, address + offset, words.data(), 16U, 1000U) != HAL_OK)
        {
            return false;
        }
    }
    return true;
}

bool Stm32Flash::read(std::uint32_t address, std::uint8_t *data, std::size_t size) const noexcept
{
    if (!data || !contains(address, size))
    {
        return false;
    }
    std::memcpy(data, reinterpret_cast<const void *>(address), size);
    return true;
}

EraseUnit Stm32Flash::erase_unit_at(std::uint32_t address) const noexcept
{
    if (!contains(address, 1U))
    {
        return {};
    }
    // 页大小均匀，直接回退到所在页的起点
    const std::uint32_t offset = (address - start_) % FLASH_PAGE_SIZE;
    return {address - offset, FLASH_PAGE_SIZE};
}
}    // namespace unimux::pal::stm32
#endif
