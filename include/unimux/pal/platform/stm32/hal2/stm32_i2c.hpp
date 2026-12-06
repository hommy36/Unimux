/**
================================================================================

          ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
          ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
          ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
          ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
          ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
           ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
last update: 2026-12-04
================================================================================
 * @brief 提供 STM32 HAL2 I2C 端口的接口。
================================================================================
 */
#pragma once
#include "unimux/pal/ports/i2c.hpp"
#include "unimux/pal/platform/stm32/hal2/stm32_hal.hpp"
#include <cstddef>
#include <cstdint>

#if USE_HAL_I2C_MODULE
namespace unimux::pal::stm32
{
// 7 位地址主机。阻塞接口走 HAL 轮询，异步接口走 DMA；同一总线上的并发由状态机串行化。
class STM32I2C final : public I2CPort
{
public:
    static constexpr std::size_t DMA_STAGE_SIZE = 256U;

    // 板级提供的重初始化入口，用于 recover()。
    using Reinitialize = bool (*)(hal_i2c_handle_t &);

    STM32I2C(hal_i2c_handle_t &bus, Reinitialize reinitialize) noexcept;
    ~STM32I2C() override;

    STM32I2C(const STM32I2C &) = delete;
    STM32I2C &operator=(const STM32I2C &) = delete;

    core::Status write(std::uint8_t address, const std::uint8_t *data,
                       std::size_t size, core::Duration timeout) noexcept override;
    core::Status read(std::uint8_t address, std::uint8_t *data,
                      std::size_t size, core::Duration timeout) noexcept override;
    core::Status write_read(std::uint8_t address, const std::uint8_t *tx,
                            std::size_t tx_size, std::uint8_t *rx,
                            std::size_t rx_size, core::Duration timeout) noexcept override;
    core::Status recover() noexcept override;

    core::Status submit(const I2CRequest &request, I2CCompletion callback) noexcept override;
    core::Status abort() noexcept override;
    [[nodiscard]] bool is_busy() const noexcept override;

    // 供 HAL 回调入口使用。
    static void dispatch_tx_complete(hal_i2c_handle_t *handle) noexcept;
    static void dispatch_rx_complete(hal_i2c_handle_t *handle) noexcept;
    static void dispatch_mem_rx_complete(hal_i2c_handle_t *handle) noexcept;
    static void dispatch_error(hal_i2c_handle_t *handle) noexcept;
    static void dispatch_abort(hal_i2c_handle_t *handle) noexcept;

private:
    enum class State : std::uint8_t
    {
        Idle,
        Pending,
        Blocking,
        Aborting,
        Recovering,
    };

    [[nodiscard]] core::Status check_request(std::uint8_t address) const noexcept;
    [[nodiscard]] bool can_start() const noexcept;
    [[nodiscard]] bool claim(State target) noexcept;
    void release_idle() noexcept;
    [[nodiscard]] static STM32I2C *find(hal_i2c_handle_t *handle) noexcept;
    void finish(core::Status status, bool notify) noexcept;

    hal_i2c_handle_t &bus_;
    Reinitialize reinitialize_;
    std::uint8_t slot_{0xFFU};

    // HAL 回调的注册结果。构造时注册一次;失败则异步永远收不到完成通知,
    // 于是 submit() 直接拒绝。弱符号回调路径不需要注册,恒为 true。
    bool callbacks_ready_{true};

    volatile State state_{State::Idle};
    std::uint16_t address_{0U};
    I2CRequest active_{};
    I2CCompletion done_callback_{};
};
}    // namespace unimux::pal::stm32
#endif
