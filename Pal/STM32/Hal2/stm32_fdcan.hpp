#pragma once
#include "Ports/can.hpp"
#include "STM32/Hal2/stm32_hal.hpp"

#if USE_HAL_FDCAN_MODULE
namespace unimux::pal::stm32
{
// 经典 CAN 端口，任务从硬件 FIFO0、FIFO1 轮询标准帧与扩展帧。
// FD 帧暂未接入:基类的 FD 方法默认返回 Unsupported / false。
class Stm32Fdcan final : public CanPort
{
public:
    explicit Stm32Fdcan(hal_fdcan_handle_t &can) noexcept
        : can_(can)
    {
    }

    Stm32Fdcan(const Stm32Fdcan &) = delete;
    Stm32Fdcan &operator=(const Stm32Fdcan &) = delete;

    bool start() noexcept;
    [[nodiscard]] core::Status send(const CanFrame &frame,
                                    core::Duration timeout) noexcept override;
    bool receive(CanFrame &frame) noexcept override;
    [[nodiscard]] bool is_bus_ok() const noexcept override;

private:
    hal_fdcan_handle_t &can_;
    bool started_{};
};
}    // namespace unimux::pal::stm32
#endif
