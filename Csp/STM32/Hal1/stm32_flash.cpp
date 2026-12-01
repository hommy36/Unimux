#include "STM32/Hal1/stm32_flash.hpp"
#include <cstring>

namespace unimx::csp::stm32
{
namespace
{
/**
 * @brief 扇区布局表项
 */
struct UnitEntry
{
    std::uint32_t offset;    // 相对 Bank 基址的偏移
    std::size_t size;        // 单元大小
    std::uint32_t code;      // 传给 HAL 的单元编号
};

/**
 * @brief 擦除单元定位结果
 */
struct UnitLocation
{
    std::uint32_t start{0};    // 单元起始地址
    std::size_t size{0};       // 单元大小
    std::uint32_t index{0};    // 单元在 Bank 内的编号
    std::uint32_t code{0};     // 传给 HAL 的单元编号
    std::uint32_t bank{1};     // Bank 编号
};

#if defined(UNIMX_STM32_F4) || defined(STM32F2xx)
// F2/F4 系列扇区大小混排，只能靠查表解决
constexpr std::uint32_t PROGRAM_TYPE = FLASH_TYPEPROGRAM_WORD;
constexpr std::size_t PROGRAM_SIZE = 4U;
constexpr UnitEntry LAYOUT[] = {
    {0x00000000U, 16U * 1024U, FLASH_SECTOR_0},
    {0x00004000U, 16U * 1024U, FLASH_SECTOR_1},
    {0x00008000U, 16U * 1024U, FLASH_SECTOR_2},
    {0x0000C000U, 16U * 1024U, FLASH_SECTOR_3},
    {0x00010000U, 64U * 1024U, FLASH_SECTOR_4},
    {0x00020000U, 128U * 1024U, FLASH_SECTOR_5},
    {0x00040000U, 128U * 1024U, FLASH_SECTOR_6},
    {0x00060000U, 128U * 1024U, FLASH_SECTOR_7},
    {0x00080000U, 128U * 1024U, FLASH_SECTOR_8},
    {0x000A0000U, 128U * 1024U, FLASH_SECTOR_9},
    {0x000C0000U, 128U * 1024U, FLASH_SECTOR_10},
    {0x000E0000U, 128U * 1024U, FLASH_SECTOR_11},
};
#elif defined(UNIMX_STM32_H7)
// H7 系列为 128 KB 均匀扇区，256 位 flash word 编程
constexpr std::uint32_t PROGRAM_TYPE = FLASH_TYPEPROGRAM_FLASHWORD;
constexpr std::size_t PROGRAM_SIZE = 32U;
constexpr std::size_t UNIT_SIZE = FLASH_SECTOR_SIZE;
#elif defined(UNIMX_STM32_F1)
// F1 系列按按页擦除且用页地址寻址，半字编程
constexpr std::uint32_t PROGRAM_TYPE = FLASH_TYPEPROGRAM_HALFWORD;
constexpr std::size_t PROGRAM_SIZE = 2U;
constexpr std::size_t UNIT_SIZE = FLASH_PAGE_SIZE;
#elif defined(UNIMX_STM32_G4) || defined(UNIMX_STM32_L4)
// G4/L4 系列按按页擦除，双字编程
constexpr std::uint32_t PROGRAM_TYPE = FLASH_TYPEPROGRAM_DOUBLEWORD;
constexpr std::size_t PROGRAM_SIZE = 8U;
constexpr std::size_t UNIT_SIZE = FLASH_PAGE_SIZE;
#else
#error "Stm32Flash 尚未适配该系列"
#endif

/**
 * @brief 单个 Bank 的字节数
 * @return 0 表示单 Bank 器件
 */
constexpr std::uint32_t BANK_BYTES =
#if defined(UNIMX_STM32_H7)
    // H7 的 Bank 边界由芯片物理布局决定,与出厂标称容量无关:
    // 每 Bank 的扇区数是总扇区数的一半。H723 是 4×128 KB = 512 KB,
    // H743 是 8×128 KB = 1 MB;H750 标称只有 128 KB 可用,
    // 算出的边界落在可用区之外,地址永远被判进 Bank 1,正好是它真实的布局。
    (FLASH_SECTOR_TOTAL / 2U) * FLASH_SECTOR_SIZE;
#elif defined(FLASH_BANK1_END)
    FLASH_BANK1_END + 1U - FLASH_BASE;
#else
    0U;
#endif

/**
 * @brief 查找覆盖 address 的擦除单元
 * @param address 要查询的地址
 * @return UnitLocation 单元信息;不在任何单元内时 size 为 0
 */
UnitLocation locate(std::uint32_t address) noexcept
{
    const std::uint32_t bank_base = (BANK_BYTES != 0U && address >= (FLASH_BASE + BANK_BYTES))
                                        ? (FLASH_BASE + BANK_BYTES)
                                        : FLASH_BASE;
    const std::uint32_t bank = (bank_base == FLASH_BASE) ? 1U : 2U;
    const std::uint32_t offset = address - bank_base;

#if defined(UNIMX_STM32_F4) || defined(STM32F2xx)
    constexpr std::size_t count = sizeof(LAYOUT) / sizeof(LAYOUT[0]);
    for (std::size_t num = 0U; num < count; num++)
    {
        // 先减后比，避免 address 接近 0xFFFFFFFF 时溢出
        if (offset >= LAYOUT[num].offset && offset - LAYOUT[num].offset < LAYOUT[num].size)
        {
            return {bank_base + LAYOUT[num].offset, LAYOUT[num].size,
                    static_cast<std::uint32_t>(num), LAYOUT[num].code, bank};
        }
    }
    return {};
#else
    const std::uint32_t index = offset / static_cast<std::uint32_t>(UNIT_SIZE);
    const std::uint32_t start = bank_base + index * static_cast<std::uint32_t>(UNIT_SIZE);
    return {start, UNIT_SIZE, index, index, bank};
#endif
}
}    // namespace

/**
 * @brief 构造函数
 * @param region_start 数据区起始地址
 * @param region_size 数据区长度
 */
Stm32Flash::Stm32Flash(std::uint32_t region_start, std::size_t region_size) noexcept
    : start_{region_start},
      size_{region_size}
{
}

/**
 * @brief 检查区间是否落在数据区内
 * @param address 起始地址
 * @param size 长度
 * @return true 完全落在数据区内
 * @return false 越界或长度为 0
 */
bool Stm32Flash::contains(std::uint32_t address, std::size_t size) const noexcept
{
    if (size == 0U || address < start_)
    {
        return false;
    }
    const std::uint64_t offset = static_cast<std::uint64_t>(address) - start_;
    return offset + size <= size_;
}

/**
 * @brief 擦除覆盖 [address, address + size) 的所有单元
 * @param address 地址
 * @param size 大小
 * @return true 成功
 * @return false 失败
 */
bool Stm32Flash::erase(std::uint32_t address, std::size_t size) noexcept
{
    if (!contains(address, size))
    {
        return false;
    }
    // 擦除期间 SysTick 会停,关中断状态下不能依赖 HAL 的超时判断。
    if (__get_IPSR() != 0U || __get_PRIMASK() != 0U)
    {
        return false;
    }

    const UnitLocation first = locate(address);
    if (first.size == 0U || first.start != address)
    {
        return false;    // 起点不在擦除单元边界上
    }
    const std::uint64_t end = static_cast<std::uint64_t>(address) + size;
    const UnitLocation last = locate(static_cast<std::uint32_t>(end - 1U));
    if (last.size == 0U || last.bank != first.bank)
    {
        return false;    // 越过 Bank 边界,请拆成两次
    }
    const std::uint32_t count = last.index - first.index + 1U;

    if (HAL_FLASH_Unlock() != HAL_OK)
    {
        return false;
    }

    FLASH_EraseInitTypeDef init{};
#if defined(UNIMX_STM32_F1)
    init.TypeErase = FLASH_TYPEERASE_PAGES;
    init.PageAddress = first.start;
    init.NbPages = count;
#elif defined(UNIMX_STM32_G4) || defined(UNIMX_STM32_L4)
    init.TypeErase = FLASH_TYPEERASE_PAGES;
    init.Page = first.index;
    init.NbPages = count;
#else
    init.TypeErase = FLASH_TYPEERASE_SECTORS;
    init.Sector = first.code;
    init.NbSectors = count;
    init.VoltageRange = FLASH_VOLTAGE_RANGE_3;
#endif
#if !defined(UNIMX_STM32_F1) && defined(FLASH_BANK_2)
    init.Banks = (first.bank == 2U) ? FLASH_BANK_2 : FLASH_BANK_1;
#endif

    std::uint32_t unit_error = 0xFFFFFFFFU;
    const bool is_ok = HAL_FLASHEx_Erase(&init, &unit_error) == HAL_OK;
    (void)HAL_FLASH_Lock();
    return is_ok;
}

/**
 * @brief 写入数据到 [address, address + size)
 * @param address 地址
 * @param data 数据
 * @param size 大小
 * @return true 成功
 * @return false 失败
 */
bool Stm32Flash::write(std::uint32_t address, const std::uint8_t *data,
                       std::size_t size) noexcept
{
    if (data == nullptr || !contains(address, size))
    {
        return false;
    }
    if ((address % PROGRAM_SIZE) != 0U || (size % PROGRAM_SIZE) != 0U)
    {
        return false;
    }
    if (__get_IPSR() != 0U || __get_PRIMASK() != 0U)
    {
        return false;
    }

    if (HAL_FLASH_Unlock() != HAL_OK)
    {
        return false;
    }

    bool is_ok = true;
    for (std::size_t offset = 0U; offset < size; offset += PROGRAM_SIZE)
    {
        // HAL 要求源地址按编程单位对齐,调用方缓冲不保证。
        alignas(PROGRAM_SIZE) std::uint8_t buffer[PROGRAM_SIZE]{};
        std::memcpy(buffer, data + offset, PROGRAM_SIZE);
        if (HAL_FLASH_Program(PROGRAM_TYPE, address + static_cast<std::uint32_t>(offset),
                              reinterpret_cast<std::uint32_t>(buffer)) != HAL_OK)
        {
            is_ok = false;
            break;
        }
    }
    (void)HAL_FLASH_Lock();
    return is_ok;
}

/**
 * @brief 从 [address, address + size) 读取数据
 * @param address 地址
 * @param data 数据
 * @param size 大小
 * @return true 成功
 * @return false 失败
 */
bool Stm32Flash::read(std::uint32_t address, std::uint8_t *data,
                      std::size_t size) const noexcept
{
    if (data == nullptr || !contains(address, size))
    {
        return false;
    }
    std::memcpy(data, reinterpret_cast<const void *>(address), size);
    return true;
}

/**
 * @brief 查询覆盖 address 的擦除单元
 * @param address 要查询的地址
 * @return EraseUnit 单元区间；地址不在数据区内时 is_valid() 为 false
 */
EraseUnit Stm32Flash::erase_unit_at(std::uint32_t address) const noexcept
{
    if (!contains(address, 1U))
    {
        return {};
    }
    const UnitLocation unit = locate(address);
    return {unit.start, unit.size};
}

/**
 * @brief 获取最小可写单位的大小
 * @return 最小可写单位的大小
 */
std::size_t Stm32Flash::write_unit() const noexcept
{
    return PROGRAM_SIZE;
}
}    // namespace unimx::csp::stm32
