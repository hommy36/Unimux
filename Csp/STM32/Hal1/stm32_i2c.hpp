#pragma once
#include "Ports/i2c.hpp"
#include "STM32/Hal1/stm32_hal.hpp"
#include <cstddef>
#include <cstdint>

namespace unimux::csp::stm32
{
// 7 位地址 I2C 主机实现:阻塞接口走 HAL 轮询,异步接口走 DMA。
// 时钟、上拉和引脚由 CubeMX 初始化,本类不改变外设配置。
class Stm32I2c final : public I2cBus, public I2cAsync
{
public:
    static constexpr std::size_t DMA_STAGE_SIZE = 128U;

    explicit Stm32I2c(I2C_HandleTypeDef &handle) noexcept;
    ~Stm32I2c() override;

    Stm32I2c(const Stm32I2c &) = delete;
    Stm32I2c &operator=(const Stm32I2c &) = delete;

    bool write(std::uint8_t address, const std::uint8_t *data,
               std::size_t size, std::uint32_t timeout_ms) noexcept override;

    bool read(std::uint8_t address, std::uint8_t *data,
              std::size_t size, std::uint32_t timeout_ms) noexcept override;

    bool write_read(std::uint8_t address, const std::uint8_t *tx,
                    std::size_t tx_size, std::uint8_t *rx,
                    std::size_t rx_size, std::uint32_t timeout_ms) noexcept override;

    bool recover() noexcept override;

    bool submit(const I2cRequest &request, I2cCompletion done) noexcept override;
    bool abort() noexcept override;
    [[nodiscard]] bool is_busy() const noexcept override;

    // 供 HAL 回调入口使用,按句柄找到实例并收尾。
    static void dispatch_tx_complete(I2C_HandleTypeDef *handle) noexcept;
    static void dispatch_rx_complete(I2C_HandleTypeDef *handle) noexcept;
    static void dispatch_mem_rx_complete(I2C_HandleTypeDef *handle) noexcept;
    static void dispatch_error(I2C_HandleTypeDef *handle) noexcept;
    static void dispatch_abort(I2C_HandleTypeDef *handle) noexcept;

private:
    enum class State : std::uint8_t
    {
        Idle,
        Pending,
        Aborting,
    };

    // 地址范围、外设存在性、调用上下文和空闲状态。
    [[nodiscard]] bool can_start(std::uint8_t address) const noexcept;
    [[nodiscard]] bool claim_idle() noexcept;
    [[nodiscard]] static Stm32I2c *find(I2C_HandleTypeDef *handle) noexcept;

    // 中断上下文:拷回接收数据、释放状态、按需回调。
    void finish(bool is_ok) noexcept;

    I2C_HandleTypeDef &handle_;
    std::uint8_t slot_{0xFFU};

    // 任务与中断共同访问,读写都在 PRIMASK 临界区或 volatile 下进行。
    volatile State state_{State::Idle};
    std::uint16_t address_{0U};

    I2cRequest active_{};
    I2cCompletion done_{};
};
}    // namespace unimux::csp::stm32
