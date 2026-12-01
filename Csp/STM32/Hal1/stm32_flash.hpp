#pragma once
#include "Ports/flash.hpp"
#include "STM32/Hal1/stm32_hal.hpp"
#include <cstddef>
#include <cstdint>

namespace unimx::csp::stm32
{
// 内部 Flash 擦写，只操作构造时指定的数据区。
// 擦除单元由各系列的布局表决定：H7 是均匀 128 KB 扇区，F4 是 16/64/128 KB 混排。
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
     * @return true 成功
     * @return false 失败
     */
    bool erase(std::uint32_t address, std::size_t size) noexcept override;

    /**
     * @brief 写入指定地址的区间
     * @param address 起始地址
     * @param data 数据指针
     * @param size 长度
     * @return true 成功
     * @return false 失败
     */
    bool write(std::uint32_t address, const std::uint8_t *data,
               std::size_t size) noexcept override;

    /**
     * @brief 读取指定地址的区间
     * @param address 起始地址
     * @param data 数据指针
     * @param size 长度
     * @return true 成功
     * @return false 失败
     */
    bool read(std::uint32_t address, std::uint8_t *data,
              std::size_t size) const noexcept override;

    /**
     * @brief 获取指定地址的擦除单元
     * @param address 地址
     * @return 擦除单元
     */
    [[nodiscard]] EraseUnit erase_unit_at(std::uint32_t address) const noexcept override;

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
    bool contains(std::uint32_t address, std::size_t size) const noexcept;

    std::uint32_t start_{0};    // 数据区起始地址
    std::size_t size_{0};       // 数据区长度
};
}    // namespace unimx::csp::stm32
