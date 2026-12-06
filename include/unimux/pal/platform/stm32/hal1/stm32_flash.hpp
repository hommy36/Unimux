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
#pragma once
#include "unimux/pal/ports/flash.hpp"
#include "unimux/pal/platform/stm32/hal1/stm32_hal.hpp"
#include <cstddef>
#include <cstdint>

namespace unimux::pal::stm32
{
/**
 * @brief STM32 HAL1 的 Flash 擦写端口实现
 */
class STM32Flash final : public FlashPort
{
public:
    /**
     * @brief 构造函数
     * @note region 必须落在实际存在的 Flash 内，且起点是擦除单元边界
     * @param region_start 数据区起始地址
     * @param region_size 数据区长度
     */
    STM32Flash(std::uint32_t region_start, std::size_t region_size) noexcept;

    STM32Flash(const STM32Flash &) = delete;
    STM32Flash &operator=(const STM32Flash &) = delete;

    /**
     * @brief 擦除覆盖 [offset, offset + size) 的所有擦除单元
     * @param offset 相对 region 起点的偏移
     * @param size 长度
     * @return Status 状态
     */
    core::Status erase(std::size_t offset, std::size_t size) noexcept override;

    /**
     * @brief 写入数据到 [offset, offset + size)
     * @param offset 相对 region 起点的偏移
     * @param data 数据指针
     * @param size 长度
     * @return Status 状态
     */
    core::Status write(std::size_t offset, const std::uint8_t *data,
                       std::size_t size) noexcept override;

    /**
     * @brief 读取 [offset, offset + size) 的数据
     * @param offset 相对 region 起点的偏移
     * @param data 数据指针
     * @param size 长度
     * @return Status 状态
     */
    core::Status read(std::size_t offset, std::uint8_t *data,
                      std::size_t size) const noexcept override;

    /**
     * @brief 获取覆盖 offset 的擦除单元
     * @param offset 相对 region 起点的偏移
     * @return core::Result<EraseUnit> 成功时带单元区间(相对 region 起点的偏移);偏移不在可擦写范围内返回 OutOfRange
     */
    [[nodiscard]] core::Result<EraseUnit> erase_unit_at(std::size_t offset) const noexcept override;

    /**
     * @brief 获取写入单元
     * @return 写入单元
     */
    [[nodiscard]] std::size_t write_unit() const noexcept override;

    /**
     * @brief 获取 region 长度
     * @return region 长度(字节)
     */
    [[nodiscard]] std::size_t size() const noexcept override;

private:
    /**
     * @brief 检查区间是否落在 region 内
     * @param offset 相对 region 起点的偏移
     * @param size 长度
     * @return true 完全落在 region 内
     * @return false 越界或长度为 0
     */
    bool is_inside(std::size_t offset, std::size_t size) const noexcept;

    std::uint32_t start_{0};    // region 起始地址
    std::size_t size_{0};       // region 长度
};
}    // namespace unimux::pal::stm32
