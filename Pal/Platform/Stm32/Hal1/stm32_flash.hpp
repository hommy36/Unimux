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
#include "Ports/flash.hpp"
#include "Platform/STM32/Hal1/stm32_hal.hpp"
#include <cstddef>
#include <cstdint>

namespace unimux::pal::stm32
{
/**
 * @brief STM32 HAL1 的 Flash 擦写端口实现
 */
class Stm32Flash final : public FlashPort
{
public:
    /**
     * @brief 构造函数
     * @note region 必须落在实际存在的 Flash 内，且起点是擦除单元边界
     * @param region_start 数据区起始地址
     * @param region_size 数据区长度
     */
    Stm32Flash(std::uint32_t region_start, std::size_t region_size) noexcept;

    Stm32Flash(const Stm32Flash &) = delete;
    Stm32Flash &operator=(const Stm32Flash &) = delete;

    /**
     * @brief 擦除指定地址的区间
     * @param address 起始地址
     * @param size 长度
     * @return Status 状态
     */
    core::Status erase(std::uint32_t address, std::size_t size) noexcept override;

    /**
     * @brief 写入指定地址的区间
     * @param address 起始地址
     * @param data 数据指针
     * @param size 长度
     * @return Status 状态
     */
    core::Status write(std::uint32_t address, const std::uint8_t *data,
                       std::size_t size) noexcept override;

    /**
     * @brief 读取指定地址的区间
     * @param address 起始地址
     * @param data 数据指针
     * @param size 长度
     * @return Status 状态
     */
    core::Status read(std::uint32_t address, std::uint8_t *data,
                      std::size_t size) const noexcept override;

    /**
     * @brief 获取指定地址的擦除单元
     * @param address 地址
     * @return core::Result<EraseUnit> 成功时带单元区间;地址不在可擦写范围内返回 OutOfRange
     */
    [[nodiscard]] core::Result<EraseUnit> erase_unit_at(std::uint32_t address) const noexcept override;

    /**
     * @brief 获取写入单元
     * @return 写入单元
     */
    [[nodiscard]] std::size_t write_unit() const noexcept override;

private:
    /**
     * @brief 检查区间是否落在数据区内
     * @param address 起始地址
     * @param size 长度
     * @return true 完全落在数据区内
     * @return false 越界或长度为 0
     */
    bool is_inside(std::uint32_t address, std::size_t size) const noexcept;

    std::uint32_t start_{0};    // 数据区起始地址
    std::size_t size_{0};       // 数据区长度
};
}    // namespace unimux::pal::stm32
