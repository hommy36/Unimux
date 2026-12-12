// ================================================================================
//
//           ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
//           ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
//           ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
//           ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
//           ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
//            ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
//
// ================================================================================

/**
 * @file stm32_uart.hpp
 * @brief 提供 STM32 HAL2 UART 端口的接口。
 * @date 2026-12-07
 */
#pragma once
#include "unimux/pal/ports/uart.hpp"
#include "unimux/pal/platform/stm32/hal2/stm32_hal.hpp"
#include "unimux/core/ring_buffer.hpp"
#include <array>
#include <cstddef>
#include <cstdint>

#if USE_HAL_UART_MODULE
namespace unimux::pal::stm32
{
// 发送采用 3 槽非阻塞队列(中断或 DMA 搬运)。
// 接收可选逐字节中断或 direct DMA + IDLE，两者都汇入同一个软件环形缓冲。
class STM32UART final : public UARTPort
{
public:
    static constexpr std::size_t RX_CAPACITY = 256U;
    static constexpr std::size_t DMA_RX_SIZE = 128U;
    static constexpr std::size_t TX_SLOTS = 3U;
    static constexpr std::size_t TX_SLOT_SIZE = 128U;

    explicit STM32UART(hal_uart_handle_t &uart, UARTMode mode = UARTMode::Interrupt) noexcept;
    ~STM32UART() override;

    STM32UART(const STM32UART &) = delete;
    STM32UART &operator=(const STM32UART &) = delete;

    /**
     * @brief 启动串口接收。
     * @note 已经启动时重复调用是幂等的,返回 Ok。
     * @return core::Status 状态
     */
    [[nodiscard]] core::Status start_rx() noexcept;

    /**
     * @brief 停止串口接收。
     * @note 未启动时调用是幂等的,返回 Ok。
     * @return core::Status 状态
     */
    [[nodiscard]] core::Status stop_rx() noexcept;

    /**
     * @brief 启动接收(Ports 契约),内部转调 start_rx()。
     * @return core::Status 状态
     */
    [[nodiscard]] core::Status start() noexcept override;

    /**
     * @brief 停止接收(Ports 契约),内部转调 stop_rx()。
     * @return core::Status 状态
     */
    [[nodiscard]] core::Status stop() noexcept override;

    core::Status write(const std::uint8_t *data, std::size_t size) noexcept override;
    core::Status write_blocking(const std::uint8_t *data, std::size_t size,
                                core::Duration timeout) noexcept override;
    [[nodiscard]] std::size_t tx_pending() const noexcept override;

    [[nodiscard]] std::uint32_t tx_drop_count() const noexcept;
    [[nodiscard]] bool is_running() const noexcept override;
    [[nodiscard]] std::uint32_t rx_restart_fail_count() const noexcept;

    [[nodiscard]] core::Result<std::size_t> read(std::uint8_t *data, std::size_t capacity) noexcept override;
    [[nodiscard]] core::Result<std::size_t> peek(std::uint8_t *data,
                                      std::size_t capacity) const noexcept override;
    void consume(std::size_t count) noexcept override;
    [[nodiscard]] std::size_t read_available() const noexcept override;

    // 端口事件模型：接收缓冲有新字节、发送完成、出错时触发。
    // 字节仍留在环形缓冲里，用 read() / peek() 取，钩子只负责「来读了」。
    // 运行期改绑安全：写侧关中断赋值，中断侧在临界区内取副本、临界区外调用。
    void set_event_hook(core::EventHook hook) noexcept override;

    // 供 HAL 回调入口使用。
    static void rx_complete(hal_uart_handle_t *uart, std::uint32_t size,
                            hal_uart_rx_event_types_t event) noexcept;
    static void rx_half(hal_uart_handle_t *uart) noexcept;
    static void rx_error(hal_uart_handle_t *uart) noexcept;
    static void tx_event(hal_uart_handle_t *uart) noexcept;

private:
    [[nodiscard]] static STM32UART *find(hal_uart_handle_t *uart) noexcept;
    core::Status ensure_callbacks_registered() noexcept;
    core::Status rearm_rx() noexcept;
    void track_rearm(core::Status status) noexcept;
    core::Status start_tx() noexcept;

    hal_uart_handle_t &uart_;
    UARTMode mode_;
    std::uint8_t slot_{0xFFU};
    bool is_started_{false};
    bool callbacks_registered_{false};
    std::uint32_t rx_restart_fail_count_{0U};

    alignas(32) std::array<std::uint8_t, DMA_RX_SIZE> dma_rx_{};
    std::uint8_t byte_{0U};
    core::RingBuffer<std::uint8_t, RX_CAPACITY> queue_{};

    // 端口事件钩子：只负责「来读了」，字节仍留在环形缓冲里。
    // 运行期改绑安全：写侧关中断赋值，中断侧在临界区内取副本、临界区外调用。
    core::EventHook event_hook_{};

    // 发送队列:任务态写 tx_tail_，中断态读 tx_head_，读写都在临界区内。
    std::uint8_t tx_head_{0U};
    std::uint8_t tx_tail_{0U};
    std::uint8_t tx_count_{0U};
    std::uint32_t tx_drop_count_{0U};
    std::uint16_t tx_size_[TX_SLOTS]{};
    alignas(32) std::array<std::array<std::uint8_t, TX_SLOT_SIZE>, TX_SLOTS> tx_stage_{};
};
}    // namespace unimux::pal::stm32
#endif
