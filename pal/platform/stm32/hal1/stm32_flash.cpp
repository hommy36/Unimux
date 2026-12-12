/**
================================================================================

          ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
          ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
          ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
          ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
          ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
           ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
last update: 2026-12-1
================================================================================
 * @brief 提供 STM32 HAL1 FLASH 的具体实现。
================================================================================
 */
#include "unimux/pal/platform/stm32/hal1/stm32_flash.hpp"
#include "unimux/pal/platform/stm32/stm32_dcache.hpp"
#include "unimux/pal/platform/stm32/stm32_interrupt.hpp"
#include <cstdint>
#include <cstring>

namespace unimux::pal::stm32
{
namespace
{
/**
 * @brief 擦除单元布局表项
 */
struct EraseUnitEntry
{
    std::uint32_t offset;    // 相对 Bank 基址的偏移
    std::size_t size;        // 单元大小
    std::uint32_t code;      // 传给 HAL 的单元编号
};

/**
 * @brief 擦除单元定位结果
 */
struct EraseUnitLocation
{
    std::uint32_t start{0};    // 单元起始地址
    std::size_t size{0};       // 单元大小
    std::uint32_t index{0};    // 单元在 Bank 内的编号
    std::uint32_t code{0};     // 传给 HAL 的单元编号
    std::uint32_t bank{1};     // Bank 编号
};

#if defined(UNIMUX_STM32_F4) || defined(UNIMUX_STM32_F2)
// F2/F4 系列扇区大小不均匀(16/64/128 KB)，只能查表。
constexpr std::uint32_t HAL_PROGRAM_TYPE = FLASH_TYPEPROGRAM_WORD;
constexpr std::size_t WRITE_UNIT_SIZE = 4U;

// Bank 1: 扇区 0 ~ 11，共 1 MB
#if !(FLASH_END == 0x0817FFFFUL) || defined(FLASH_SECTOR_23)
constexpr EraseUnitEntry ERASE_LAYOUT_BANK1[] = {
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
#endif

#if defined(FLASH_SECTOR_23)
#define UNIMUX_STM32_FLASH_HAS_BANK2 1
// Bank 2: 扇区 12 ~ 23，布局与 Bank 1 完全对称
constexpr EraseUnitEntry ERASE_LAYOUT_BANK2[] = {
    {0x00000000U, 16U * 1024U, FLASH_SECTOR_12},
    {0x00004000U, 16U * 1024U, FLASH_SECTOR_13},
    {0x00008000U, 16U * 1024U, FLASH_SECTOR_14},
    {0x0000C000U, 16U * 1024U, FLASH_SECTOR_15},
    {0x00010000U, 64U * 1024U, FLASH_SECTOR_16},
    {0x00020000U, 128U * 1024U, FLASH_SECTOR_17},
    {0x00040000U, 128U * 1024U, FLASH_SECTOR_18},
    {0x00060000U, 128U * 1024U, FLASH_SECTOR_19},
    {0x00080000U, 128U * 1024U, FLASH_SECTOR_20},
    {0x000A0000U, 128U * 1024U, FLASH_SECTOR_21},
    {0x000C0000U, 128U * 1024U, FLASH_SECTOR_22},
    {0x000E0000U, 128U * 1024U, FLASH_SECTOR_23},
};
#elif (FLASH_END == 0x0817FFFFUL)
// F413/F423: 1.5 MB 单 Bank,扇区 0 ~ 15,其中 5 ~ 15 均为 128 KB
constexpr EraseUnitEntry ERASE_LAYOUT_BANK1[] = {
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
    {0x00100000U, 128U * 1024U, FLASH_SECTOR_12},
    {0x00120000U, 128U * 1024U, FLASH_SECTOR_13},
    {0x00140000U, 128U * 1024U, FLASH_SECTOR_14},
    {0x00160000U, 128U * 1024U, FLASH_SECTOR_15},
};
#endif
#elif defined(UNIMUX_STM32_F7)
// F7 系列扇区大小不均匀，按字编程
constexpr std::uint32_t HAL_PROGRAM_TYPE = FLASH_TYPEPROGRAM_WORD;
constexpr std::size_t WRITE_UNIT_SIZE = 4U;

#if (FLASH_END == 0x081FFFFFUL)
#define UNIMUX_STM32_FLASH_HAS_BANK2 1
#define UNIMUX_STM32_FLASH_F7_DUAL_SELECT 1
// 2 MB 型号(F765/F767/F769/F777/F779)可通过选项字节 nDBANK 选择单 Bank(出厂默认)或双 Bank:
// 单 Bank: 4×32 KB + 1×128 KB + 7×256 KB(扇区 0 ~ 11)
constexpr EraseUnitEntry ERASE_LAYOUT_SINGLE_BANK[] = {
    {0x00000000U, 32U * 1024U, FLASH_SECTOR_0},
    {0x00008000U, 32U * 1024U, FLASH_SECTOR_1},
    {0x00010000U, 32U * 1024U, FLASH_SECTOR_2},
    {0x00018000U, 32U * 1024U, FLASH_SECTOR_3},
    {0x00020000U, 128U * 1024U, FLASH_SECTOR_4},
    {0x00040000U, 256U * 1024U, FLASH_SECTOR_5},
    {0x00080000U, 256U * 1024U, FLASH_SECTOR_6},
    {0x000C0000U, 256U * 1024U, FLASH_SECTOR_7},
    {0x00100000U, 256U * 1024U, FLASH_SECTOR_8},
    {0x00140000U, 256U * 1024U, FLASH_SECTOR_9},
    {0x00180000U, 256U * 1024U, FLASH_SECTOR_10},
    {0x001C0000U, 256U * 1024U, FLASH_SECTOR_11},
};

// 双 Bank(nDBANK == 0): Bank 1 为扇区 0 ~ 11，Bank 2 为扇区 12 ~ 23，每 Bank 1 MB
constexpr EraseUnitEntry ERASE_LAYOUT_BANK1[] = {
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

constexpr EraseUnitEntry ERASE_LAYOUT_BANK2[] = {
    {0x00000000U, 16U * 1024U, FLASH_SECTOR_12},
    {0x00004000U, 16U * 1024U, FLASH_SECTOR_13},
    {0x00008000U, 16U * 1024U, FLASH_SECTOR_14},
    {0x0000C000U, 16U * 1024U, FLASH_SECTOR_15},
    {0x00010000U, 64U * 1024U, FLASH_SECTOR_16},
    {0x00020000U, 128U * 1024U, FLASH_SECTOR_17},
    {0x00040000U, 128U * 1024U, FLASH_SECTOR_18},
    {0x00060000U, 128U * 1024U, FLASH_SECTOR_19},
    {0x00080000U, 128U * 1024U, FLASH_SECTOR_20},
    {0x000A0000U, 128U * 1024U, FLASH_SECTOR_21},
    {0x000C0000U, 128U * 1024U, FLASH_SECTOR_22},
    {0x000E0000U, 128U * 1024U, FLASH_SECTOR_23},
};
#else
// 1 MB 及以下型号(F72x/F73x/F745/F746/F750)为单 Bank:
// 4 个 32 KB、1 个 128 KB，其余 256 KB；扇区总数不足时多出的表项不会被命中
constexpr EraseUnitEntry ERASE_LAYOUT_BANK1[] = {
    {0x00000000U, 32U * 1024U, FLASH_SECTOR_0},
    {0x00008000U, 32U * 1024U, FLASH_SECTOR_1},
    {0x00010000U, 32U * 1024U, FLASH_SECTOR_2},
    {0x00018000U, 32U * 1024U, FLASH_SECTOR_3},
    {0x00020000U, 128U * 1024U, FLASH_SECTOR_4},
    {0x00040000U, 256U * 1024U, FLASH_SECTOR_5},
    {0x00080000U, 256U * 1024U, FLASH_SECTOR_6},
    {0x000C0000U, 256U * 1024U, FLASH_SECTOR_7},
};
#endif
#elif defined(UNIMUX_STM32_H7)
// H7 系列为 128 KB 均匀扇区;H743/H723/H750 为 256 位(8 字),H7A3/H7B0/H7B3 为 128 位(4 字),
// 按 CMSIS 器件头提供的 FLASH_NB_32BITWORD_IN_FLASHWORD 自动适配。
constexpr std::uint32_t HAL_PROGRAM_TYPE = FLASH_TYPEPROGRAM_FLASHWORD;
#if defined(FLASH_NB_32BITWORD_IN_FLASHWORD)
constexpr std::size_t WRITE_UNIT_SIZE =
    static_cast<std::size_t>(FLASH_NB_32BITWORD_IN_FLASHWORD) * sizeof(std::uint32_t);
#else
constexpr std::size_t WRITE_UNIT_SIZE = 32U;
#endif
constexpr std::size_t ERASE_UNIT_SIZE = FLASH_SECTOR_SIZE;
#elif defined(UNIMUX_STM32_H5)
// H5 系列为 8 KB 均匀扇区，128 位四字编程，HAL 的第三个参数是数据源地址
constexpr std::uint32_t HAL_PROGRAM_TYPE = FLASH_TYPEPROGRAM_QUADWORD;
constexpr std::size_t WRITE_UNIT_SIZE = 16U;
constexpr std::size_t ERASE_UNIT_SIZE = FLASH_SECTOR_SIZE;
#elif defined(UNIMUX_STM32_U5)
// U5 系列为 8 KB 均匀页，128 位四字编程，HAL 的第三个参数是数据源地址
constexpr std::uint32_t HAL_PROGRAM_TYPE = FLASH_TYPEPROGRAM_QUADWORD;
constexpr std::size_t WRITE_UNIT_SIZE = 16U;
constexpr std::size_t ERASE_UNIT_SIZE = FLASH_PAGE_SIZE;
#elif defined(UNIMUX_STM32_F1) || defined(UNIMUX_STM32_F3) || defined(UNIMUX_STM32_F0)
// F0/F1/F3 系列按页擦除且用页地址寻址，半字编程
constexpr std::uint32_t HAL_PROGRAM_TYPE = FLASH_TYPEPROGRAM_HALFWORD;    // 16 位 flash halfword 编程
constexpr std::size_t WRITE_UNIT_SIZE = 2U;
constexpr std::size_t ERASE_UNIT_SIZE = FLASH_PAGE_SIZE;
#elif defined(UNIMUX_STM32_G4) || defined(UNIMUX_STM32_L4) || defined(UNIMUX_STM32_L5) || \
        defined(UNIMUX_STM32_G0) || defined(UNIMUX_STM32_U0)
// G0/G4/L4/L5/U0 系列按页擦除，双字编程
constexpr std::uint32_t HAL_PROGRAM_TYPE = FLASH_TYPEPROGRAM_DOUBLEWORD;    // 64 位(8 字节)双字编程
constexpr std::size_t WRITE_UNIT_SIZE = 8U;
constexpr std::size_t ERASE_UNIT_SIZE = FLASH_PAGE_SIZE;
#elif defined(UNIMUX_STM32_L1) || defined(UNIMUX_STM32_L0)
// L0/L1 系列按页擦除且用页地址寻址，字编程
constexpr std::uint32_t HAL_PROGRAM_TYPE = FLASH_TYPEPROGRAM_WORD;    // 32 位字编程
constexpr std::size_t WRITE_UNIT_SIZE = 4U;
constexpr std::size_t ERASE_UNIT_SIZE = FLASH_PAGE_SIZE;
#else
#error "STM32Flash 尚未适配该系列"
#endif

/**
 * @brief 单个 Bank 的字节数
 * @return 0 表示单 Bank 器件
 */
std::uint32_t bank_size() noexcept
{
#if defined(UNIMUX_STM32_FLASH_F7_DUAL_SELECT) && defined(FLASH_OPTCR_nDBANK)
    return ((FLASH->OPTCR & FLASH_OPTCR_nDBANK) == 0U) ? 0x00100000UL : 0U;
#elif defined(UNIMUX_STM32_F4) || defined(UNIMUX_STM32_F2) || defined(UNIMUX_STM32_F7)
    return (FLASH_END == 0x081FFFFFUL) ? 0x00100000UL : 0U;
#elif defined(FLASH_BANK_SIZE) && defined(FLASH_SIZE)
    return (FLASH_BANK_SIZE < FLASH_SIZE) ? FLASH_BANK_SIZE : 0U;
#elif defined(FLASH_BANK1_END)
    return FLASH_BANK1_END + 1U - FLASH_BASE;
#else
    return 0U;
#endif
}

/**
 * @brief 失效指定区间对应的数据缓存
 * @note 没有 dcache 或未开启时不会执行任何行为
 * @param address 起始地址
 * @param size 长度
 */
void invalidate_dcache_region(std::uint32_t address, std::size_t size) noexcept
{
    invalidate_dcache_addr(static_cast<std::uintptr_t>(address), size);
}

/**
 * @brief 定位覆盖 address 的擦除单元
 * @param address 要查询的地址
 * @return EraseUnitLocation 单元信息;不在任何单元内时 size 为 0
 */
EraseUnitLocation locate_erase_unit(std::uint32_t address) noexcept
{
    // bank_size() 返回 0 表示单 Bank，此时 bank_base 恒为 Flash 起始地址
    const std::uint32_t bank_bytes = bank_size();    // 单个 Bank 的字节数
    // 计算 Bank 基础地址，根据 address 判断是 Bank 1 还是 Bank 2
    const std::uint32_t bank_base = (bank_bytes != 0U && address >= (FLASH_BASE + bank_bytes))
                                        ? (FLASH_BASE + bank_bytes)
                                        : FLASH_BASE;
    const std::uint32_t bank = (bank_base == FLASH_BASE) ? 1U : 2U;    // 是 Bank 1 还是 Bank 2
    const std::uint32_t offset = address - bank_base;                  // 地址在 Bank 内的偏移量

#if defined(UNIMUX_STM32_F4) || defined(UNIMUX_STM32_F2) || defined(UNIMUX_STM32_F7)
    // 按 Bank 选择布局表: Bank 2 的扇区编号从 12 起,与 Bank 1 不同
    const EraseUnitEntry *units = ERASE_LAYOUT_BANK1;
    std::size_t count = sizeof(ERASE_LAYOUT_BANK1) / sizeof(ERASE_LAYOUT_BANK1[0]);
#if defined(UNIMUX_STM32_FLASH_F7_DUAL_SELECT)
    if (bank_bytes == 0U)
    {
        units = ERASE_LAYOUT_SINGLE_BANK;
        count = sizeof(ERASE_LAYOUT_SINGLE_BANK) / sizeof(ERASE_LAYOUT_SINGLE_BANK[0]);
    }
#endif
#if defined(UNIMUX_STM32_FLASH_HAS_BANK2)
    if (bank == 2U)
    {
        units = ERASE_LAYOUT_BANK2;
        count = sizeof(ERASE_LAYOUT_BANK2) / sizeof(ERASE_LAYOUT_BANK2[0]);
    }
#endif
    for (std::size_t num = 0U; num < count; num++)    // 遍历布局表，查找覆盖 address 的擦除单元
    {
        // 检查 address 是否在这个擦除单元内
        if (offset >= units[num].offset && offset - units[num].offset < units[num].size)
        {
            return {bank_base + units[num].offset, units[num].size,
                    static_cast<std::uint32_t>(num), units[num].code, bank};
        }
    }
    return {};
#else
    const std::uint32_t index = offset / static_cast<std::uint32_t>(ERASE_UNIT_SIZE);
    const std::uint32_t start = bank_base + index * static_cast<std::uint32_t>(ERASE_UNIT_SIZE);

    return {start, ERASE_UNIT_SIZE, index, index, bank};
#endif
}
}    // namespace

/**
 * @brief 构造函数
 * @param region_start 数据区起始地址
 * @param region_size 数据区长度
 */
STM32Flash::STM32Flash(std::uint32_t region_start, std::size_t region_size) noexcept
    : start_{region_start},
      size_{region_size}
{
}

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

/**
 * @brief 擦除覆盖 [offset, offset + size) 的所有单元
 * @param offset 相对 region 起点的偏移
 * @param size 大小
 * @return Status 状态码
 */
core::Status STM32Flash::erase(std::size_t offset, std::size_t size) noexcept
{
    using core::Source;
    using core::StatusCode;

    if (!is_inside(offset, size))
    {
        return {StatusCode::OutOfRange, Source::Pal};
    }
    // 不允许在中断中擦除
    if (is_blocking_forbidden_context())
    {
        return {StatusCode::InvalidContext, Source::Pal};
    }

    // 偏移换算成绝对地址,后面的擦除定位都用绝对地址。
    const std::uint32_t address = start_ + static_cast<std::uint32_t>(offset);
    const EraseUnitLocation first_unit = locate_erase_unit(address);
    if (first_unit.size == 0U || first_unit.start != address)
    {
        return {StatusCode::OutOfRange, Source::Pal};    // 起点不在擦除单元边界上
    }
    const std::uint64_t end = static_cast<std::uint64_t>(address) + size;
    const EraseUnitLocation last_unit = locate_erase_unit(static_cast<std::uint32_t>(end - 1U));
    if (last_unit.size == 0U || last_unit.bank != first_unit.bank)
    {
        return {StatusCode::OutOfRange, Source::Pal};    // 越过 Bank 边界
    }
    const std::uint32_t count = last_unit.index - first_unit.index + 1U;

    auto status = HAL_FLASH_Unlock();
    if (status != HAL_OK)
    {
        return {StatusCode::PlatformError, Source::Pal, static_cast<std::uint16_t>(status)};
    }

    FLASH_EraseInitTypeDef init{};
#if defined(UNIMUX_STM32_F1) || defined(UNIMUX_STM32_F3) || defined(UNIMUX_STM32_L1) || defined(UNIMUX_STM32_F0) || \
        defined(UNIMUX_STM32_L0)
    init.TypeErase = FLASH_TYPEERASE_PAGES;
    init.PageAddress = first_unit.start;
    init.NbPages = count;
#elif defined(UNIMUX_STM32_G4) || defined(UNIMUX_STM32_L4) || defined(UNIMUX_STM32_L5) || \
        defined(UNIMUX_STM32_G0) || defined(UNIMUX_STM32_U0)
    init.TypeErase = FLASH_TYPEERASE_PAGES;
    // HAL 的 FLASH_PageErase(Page, Banks) 用 PNB 写页号、BKER 选 Bank，
    // 所以 Page 是 Bank 内编号，不能加 Bank 偏移
    init.Page = first_unit.index;
    init.NbPages = count;
#elif defined(UNIMUX_STM32_U5)
    init.TypeErase = FLASH_TYPEERASE_PAGES;
    // U5 的页号是 Bank 内编号(HAL 用 PNB 写页号、BKER 选 Bank)，不能加 Bank 偏移
    init.Page = first_unit.index;
    init.NbPages = count;
#elif defined(UNIMUX_STM32_H5)
    // H5 的擦除结构体没有 VoltageRange 字段
    init.TypeErase = FLASH_TYPEERASE_SECTORS;
    init.Sector = first_unit.code;
    init.NbSectors = count;
#else
    init.TypeErase = FLASH_TYPEERASE_SECTORS;
    init.Sector = first_unit.code;
    init.NbSectors = count;
    init.VoltageRange = FLASH_VOLTAGE_RANGE_3;
#endif
#if !defined(UNIMUX_STM32_F1) && !defined(UNIMUX_STM32_L1) && !defined(UNIMUX_STM32_F0) && \
        !defined(UNIMUX_STM32_L0) && defined(FLASH_BANK_1)
#if defined(FLASH_BANK_2)
    init.Banks = (first_unit.bank == 2U) ? FLASH_BANK_2 : FLASH_BANK_1;
#else
    init.Banks = FLASH_BANK_1;
#endif
#endif

    std::uint32_t unit_error = 0xFFFFFFFFU;
    status = HAL_FLASHEx_Erase(&init, &unit_error);
    (void)HAL_FLASH_Lock();
    // 硬件擦除按整扇区生效,需失效全部被擦除扇区的缓存行而非仅 [address, address + size)
    const std::size_t erased_bytes =
        static_cast<std::size_t>(last_unit.start - first_unit.start) + last_unit.size;
    invalidate_dcache_region(first_unit.start, erased_bytes);

    if (status != HAL_OK)
    {
        return {StatusCode::PlatformError, Source::Pal, static_cast<std::uint16_t>(status)};
    }
    return {core::Ok};
}

/**
 * @brief 写入数据到 [offset, offset + size)
 * @param offset 相对 region 起点的偏移
 * @param data 数据
 * @param size 大小
 * @return Status 状态码
 */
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
    // 偏移和长度都要是最小可写单位的整数倍。
    // region 起点是擦除单元边界,所以换算出的绝对地址同样对齐。
    if ((offset % WRITE_UNIT_SIZE) != 0U || (size % WRITE_UNIT_SIZE) != 0U)
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }
    if (is_blocking_forbidden_context())
    {
        return {StatusCode::InvalidContext, Source::Pal};
    }

    // 偏移换算成绝对地址,后面的写入都用绝对地址。
    const std::uint32_t address = start_ + static_cast<std::uint32_t>(offset);

    // 写入前先清缓存再确认目标已擦除，往非 0xFF 的区域写会出问题
    invalidate_dcache_region(address, size);
    const auto *current = reinterpret_cast<const std::uint8_t *>(address);
    for (std::size_t num = 0U; num < size; num++)
    {
        if (current[num] != 0xFFU)
        {
            return {StatusCode::NotReady, Source::Pal};    // 目标区域未擦除，不能写入
        }
    }

    auto status = HAL_FLASH_Unlock();
    if (status != HAL_OK)
    {
        return {StatusCode::PlatformError, Source::Pal, static_cast<std::uint16_t>(status)};
    }

    for (std::size_t chunk = 0U; chunk < size; chunk += WRITE_UNIT_SIZE)
    {
        // 保证数据对齐，避免因调用方缓冲区对齐问题导致的写入失败。
        alignas(WRITE_UNIT_SIZE) std::uint8_t buffer[WRITE_UNIT_SIZE]{};
        std::memcpy(buffer, data + chunk, WRITE_UNIT_SIZE);
        const std::uint32_t target = address + static_cast<std::uint32_t>(chunk);
#if defined(UNIMUX_STM32_H7) || defined(UNIMUX_STM32_H5) || defined(UNIMUX_STM32_U5)
        // H7/H5/U5 的第三个参数是数据源地址，HAL 自己从内存搬整个写单位
        status = HAL_FLASH_Program(HAL_PROGRAM_TYPE, target, reinterpret_cast<std::uint32_t>(buffer));
#elif defined(UNIMUX_STM32_L1) || defined(UNIMUX_STM32_L0)
        // L0/L1 的第三个参数是 32 位数据本身
        std::uint32_t word = 0U;
        std::memcpy(&word, buffer, WRITE_UNIT_SIZE);
        status = HAL_FLASH_Program(HAL_PROGRAM_TYPE, target, word);
#else
        // 其余系列的第三个参数是数据本身，最宽 64 位;按实际 WRITE_UNIT_SIZE 拷贝避免栈越界读
        std::uint64_t word = 0U;
        std::memcpy(&word, buffer, WRITE_UNIT_SIZE);
        status = HAL_FLASH_Program(HAL_PROGRAM_TYPE, target, word);
#endif
        if (status != HAL_OK)
        {
            break;
        }
    }

    (void)HAL_FLASH_Lock();              // 不管成没成功，先把 flash 锁上
    invalidate_dcache_region(address, size);    // 写入后清缓存，保证读回的是新数据

    if (status != HAL_OK)
    {
        return {StatusCode::PlatformError, Source::Pal, static_cast<std::uint16_t>(status)};
    }
    return {core::Ok};
}

/**
 * @brief 从 [offset, offset + size) 读取数据
 * @param offset 相对 region 起点的偏移
 * @param data 数据
 * @param size 大小
 * @return Status 状态码
 */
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

    return {core::Ok};
}

/**
 * @brief 查询覆盖 offset 的擦除单元
 * @param offset 相对 region 起点的偏移
 * @return core::Result<EraseUnit> 成功时带单元区间；偏移不在可擦写范围内返回 OutOfRange
 */
core::Result<EraseUnit> STM32Flash::erase_unit_at(std::size_t offset) const noexcept
{
    if (!is_inside(offset, 1U))
    {
        return {core::StatusCode::OutOfRange, core::Source::Pal};
    }
    // 偏移换算成绝对地址。
    const std::uint32_t address = start_ + static_cast<std::uint32_t>(offset);
    const EraseUnitLocation unit = locate_erase_unit(address);
    if (unit.size == 0U)
    {
        return {core::StatusCode::OutOfRange, core::Source::Pal};
    }
    // 返回相对 region 起点的偏移,不是绝对地址。
    const std::size_t relative = unit.start >= start_
                                     ? static_cast<std::size_t>(unit.start - start_)
                                     : 0U;
    return EraseUnit{relative, unit.size};
}

/**
 * @brief 获取最小可写单位的大小
 * @return 最小可写单位的大小
 */
std::size_t STM32Flash::write_unit() const noexcept
{
    return WRITE_UNIT_SIZE;
}

/**
 * @brief 获取 region 长度
 * @return region 长度(字节)
 */
std::size_t STM32Flash::size() const noexcept
{
    return size_;
}
}    // namespace unimux::pal::stm32
