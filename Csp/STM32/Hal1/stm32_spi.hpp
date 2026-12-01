#pragma once
#include "Ports/spi.hpp"
#include "STM32/Hal1/stm32_hal.hpp"
#include <cstddef>
#include <cstdint>

namespace unimux::csp::stm32
{
// 基于 HAL 的 SPI。
// polling:调用任务逐字节搬运,阻塞返回。
// dma:异步为内核,transfer 是 submit + 等待的包装。
// MX_SPIx_Init 和片选引脚的输出配置都必须在调用前完成。
class Stm32Spi final : public SpiBus, public SpiAsync
{
public:
    // DMA 暂存缓冲大小。超过该长度的请求在 dma 模式下返回 false。
    static constexpr std::size_t DMA_STAGE_SIZE = 352U;

    explicit Stm32Spi(SPI_HandleTypeDef &handle,
                      SpiMode mode = SpiMode::Polling) noexcept;
    ~Stm32Spi() noexcept override;

    Stm32Spi(const Stm32Spi &) = delete;
    Stm32Spi &operator=(const Stm32Spi &) = delete;

    bool transfer(const SpiRequest &request, std::uint32_t timeout_ms) noexcept override;

    bool submit(const SpiRequest &request, SpiCompletion done) noexcept override;
    bool abort() noexcept override;
    [[nodiscard]] bool is_busy() const noexcept override;

    // 供 HAL 回调入口使用,按句柄找到实例并收尾。
    static void dispatch_complete(SPI_HandleTypeDef *handle) noexcept;
    static void dispatch_error(SPI_HandleTypeDef *handle) noexcept;

private:
    enum class State : std::uint8_t
    {
        Idle,
        Pending,
        Aborting,
    };

    // 轮询路径占用总线期间使用,离开作用域释放。
    class StateRelease
    {
    public:
        explicit StateRelease(Stm32Spi &owner) noexcept
            : owner_{owner}
        {
        }
        ~StateRelease()
        {
            owner_.release_idle();
        }

        StateRelease(const StateRelease &) = delete;
        StateRelease &operator=(const StateRelease &) = delete;

    private:
        Stm32Spi &owner_;
    };

    [[nodiscard]] bool is_ready() const noexcept;
    [[nodiscard]] bool claim_idle() noexcept;
    void release_idle() noexcept;

    bool transfer_polling(const SpiRequest &request, std::uint32_t timeout_ms) noexcept;
    bool wait_dma(std::uint32_t timeout_ms) noexcept;

    // 中断上下文,结束 DMA 事务、拉高片选并执行用户回调。
    void finish_dma(bool is_ok) noexcept;

    SPI_HandleTypeDef &handle_;
    SpiMode mode_;
    std::uint8_t slot_{0xFFU};

    // 任务与中断共同访问,读写都在 PRIMASK 临界区或 volatile 下进行。
    volatile State state_{State::Idle};
    volatile bool is_dma_ok_{false};

    SpiRequest active_{};
    SpiCompletion done_{};
    GPIO_TypeDef *cs_port_{nullptr};
    std::uint16_t cs_pin_{0U};
};
}    // namespace unimux::csp::stm32
