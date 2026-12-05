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
 * @brief 提供公共 FLASH 端口接口。
================================================================================
 */
#pragma once
#include "result.hpp"
#include "status.hpp"
#include <cstddef>
#include <cstdint>

namespace unimux::pal
{
/**
 * @brief 擦除单元
 */
struct EraseUnit
{
    std::uint32_t start{0};    // 单元起始地址
    std::size_t size{0};       // 单元大小

    /**
     * @brief 检查查询是否命中
     * @return true 命中
     * @return false 地址不在可擦写范围内
     */
    [[nodiscard]] constexpr bool is_valid() const noexcept
    {
        return size != 0U;
    }
};

/**
 * @brief Flash 接口
 */
class FlashPort
{
public:
    virtual ~FlashPort() = default;

    /**
     * @brief 擦除覆盖 [address, address + size) 的所有单元
     * @note address 必须是擦除单元的起始地址，单元大小用 erase_unit_at() 查询
     * @param address 地址
     * @param size 大小
     * @return Status 状态
     */
    virtual core::Status erase(std::uint32_t address, std::size_t size) noexcept = 0;

    /**
     * @brief 写入数据到 [address, address + size)
     * @note 地址和长度都必须是最小可写单位的整数倍。
     * @param address 地址
     * @param data 数据
     * @param size 大小
     * @return Status 状态
     */
    virtual core::Status write(std::uint32_t address, const std::uint8_t *data,
                               std::size_t size) noexcept = 0;

    /**
     * @brief 从 [address, address + size) 读取数据
     * @note 地址和长度都必须是最小可读单位的整数倍。
     * @param address 地址
     * @param data 数据
     * @param size 大小
     * @return Status 状态
     */
    virtual core::Status read(std::uint32_t address, std::uint8_t *data,
                              std::size_t size) const noexcept = 0;

    /**
     * @brief 查询覆盖 address 的擦除单元
     * @note 不要求 address 对齐,落在单元内任意位置都返回同一个单元
     * @param address 要查询的地址
     * @return core::Result<EraseUnit> 成功时带单元区间;地址不在可擦写范围内返回 OutOfRange
     */
    [[nodiscard]] virtual core::Result<EraseUnit> erase_unit_at(std::uint32_t address) const noexcept = 0;

    /**
     * @brief 获取最小可写单位的大小
     * @return 最小可写单位的大小
     */
    [[nodiscard]] virtual std::size_t write_unit() const noexcept = 0;
};
}    // namespace unimux::pal
