/**
================================================================================

          ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
          ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
          ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
          ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
          ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
           ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
last update: 2026-11-27
================================================================================
 * @brief 提供 STM32 HAL1 bxCAN 的具体实现。
================================================================================
 */
#pragma once
#include "Ports/can.hpp"
#include "Platform/STM32/Hal1/stm32_hal.hpp"
#include "ring_buffer.hpp"
#include <cstddef>
#include <cstdint>

// bxCAN 使用 CANx 定义外设；有 FDCAN 的系列不编译本实现。
#if defined(CAN1) && !defined(FDCAN1)

#ifndef UNIMUX_CAN_RX_CAPACITY
#define UNIMUX_CAN_RX_CAPACITY 32U
#endif

namespace unimux::pal::stm32
{
/**
 * @brief STM32 HAL1 的 bxCAN 的经典 CAN 端口实现
 * @note 构造后需要调用 start() 启动外设并打开接收
 */
class Stm32BxCan final : public CanPort
{
public:
    // 接收环形缓冲容量
    static constexpr std::size_t RX_CAPACITY = UNIMUX_CAN_RX_CAPACITY;

    static_assert(RX_CAPACITY >= 2U && (RX_CAPACITY & (RX_CAPACITY - 1U)) == 0U, "RX_CAPACITY 必须是 2 的幂");

    /**
     * @brief 构造函数
     * @param handle STM32 HAL1 CAN 句柄
     */
    explicit Stm32BxCan(CAN_HandleTypeDef &handle) noexcept;

    /**
     * @brief 析构函数
     */
    ~Stm32BxCan() noexcept override;

    Stm32BxCan(const Stm32BxCan &) = delete;
    Stm32BxCan &operator=(const Stm32BxCan &) = delete;

    /**
     * @brief 启动 CAN 端口
     * @return true 成功启动
     * @return false 失败
     */
    bool start() noexcept;

    /**
     * @brief 发送经典 CAN 帧
     * @param frame 要发送的经典 CAN 帧
     * @param timeout 超时时间
     * @return core::Status 发送状态
     */
    core::Status send(const CanFrame &frame, core::Duration timeout) noexcept override;

    /**
     * @brief 接收经典 CAN 帧
     * @param frame 接收的 CAN 帧
     * @return true 成功接收
     * @return false 失败
     */
    bool receive(CanFrame &frame) noexcept override;

    /**
     * @brief 检查 CAN 端口是否正常
     * @return true 正常
     * @return false 异常
     */
    [[nodiscard]] bool is_bus_ok() const noexcept override;

    /**
     * @brief 获取错误状态中断触发次数
     * @return std::uint32_t 自构造以来累计次数
     */
    [[nodiscard]] std::uint32_t error_events() const noexcept override;

    /**
     * @brief 获取丢弃的帧数
     * @return std::uint32_t 自构造以来累计次数
     */
    [[nodiscard]] std::uint32_t dropped() const noexcept override;

    // 供 HAL 回调入口使用
    static void dispatch_rx(CAN_HandleTypeDef *handle) noexcept;
    static void dispatch_error(CAN_HandleTypeDef *handle) noexcept;

private:
    /**
     * @brief 写入经典 CAN 帧到接收环形缓冲
     * @param frame 要写入的经典 CAN 帧
     */
    void push(const CanFrame &frame) noexcept;

    CAN_HandleTypeDef &handle_;    // STM32 HAL1 CAN 句柄
    bool is_started_{false};       // 是否已启动

    core::RingBuffer<CanFrame, RX_CAPACITY> queue_{};    // 经典 CAN 帧接收环形缓冲
    volatile std::uint32_t dropped_{0U};                 // 丢弃的帧数
    volatile std::uint32_t error_events_{0U};            // 错误状态中断次数(bus-off / error passive)
};
}    // namespace unimux::pal::stm32

#endif    // CAN1
