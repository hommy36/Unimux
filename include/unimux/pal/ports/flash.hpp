/**
================================================================================

          ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
          ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
          ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
          ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
          ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
           ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
last update: 2026-12-05
================================================================================
 * @brief 提供公共 FLASH 端口接口。
 * @note 地址一律是相对本 region 起点的偏移,Device 不需要知道绝对地址,
 *       内存映射留在后端里。
================================================================================
 */
#pragma once
#include "unimux/core/result.hpp"
#include "unimux/core/status.hpp"
#include <cstddef>
#include <cstdint>

namespace unimux::pal
{
/**
 * @brief 擦除单元
 * @note start 是相对 region 起点的偏移,不是绝对地址
 */
struct EraseUnit
{
    std::size_t start{0};    // 单元起始偏移(相对 region 起点)
    std::size_t size{0};     // 单元大小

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
 * @note 所有偏移都相对本 region 的起点;后端负责换算成硬件地址。
 */
class FlashPort
{
public:
    virtual ~FlashPort() = default;

    /**
     * @brief 擦除覆盖 [offset, offset + size) 的所有单元
     * @note offset 必须是擦除单元的起始偏移,单元大小用 erase_unit_at() 查询
     * @param offset 相对 region 起点的偏移
     * @param size 大小
     * @return core::Status 状态
     */
    [[nodiscard]] virtual core::Status erase(std::size_t offset, std::size_t size) noexcept = 0;

    /**
     * @brief 写入数据到 [offset, offset + size)
     * @note 偏移和长度都必须是最小可写单位的整数倍。
     * @param offset 相对 region 起点的偏移
     * @param data 数据
     * @param size 大小
     * @return core::Status 状态
     */
    [[nodiscard]] virtual core::Status write(std::size_t offset, const std::uint8_t *data,
                                             std::size_t size) noexcept = 0;

    /**
     * @brief 从 [offset, offset + size) 读取数据
     * @note 偏移和长度都必须是最小可读单位的整数倍。
     * @param offset 相对 region 起点的偏移
     * @param data 数据
     * @param size 大小
     * @return core::Status 状态
     */
    [[nodiscard]] virtual core::Status read(std::size_t offset, std::uint8_t *data,
                                            std::size_t size) const noexcept = 0;

    /**
     * @brief 查询覆盖 offset 的擦除单元
     * @note 不要求 offset 对齐,落在单元内任意位置都返回同一个单元
     * @param offset 相对 region 起点的偏移
     * @return core::Result<EraseUnit> 成功时带单元区间;偏移不在可擦写范围内返回 OutOfRange
     */
    [[nodiscard]] virtual core::Result<EraseUnit> erase_unit_at(std::size_t offset) const noexcept = 0;

    /**
     * @brief 获取最小可写单位的大小
     * @return 最小可写单位的大小
     */
    [[nodiscard]] virtual std::size_t write_unit() const noexcept = 0;

    /**
     * @brief 获取 region 大小
     * @return region 大小(字节)
     */
    [[nodiscard]] virtual std::size_t size() const noexcept = 0;
};
}    // namespace unimux::pal
