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
 * @brief 提供 STM32 HAL1 串口传输的接口。
 * @date 2026-12-07
 */
#pragma once
#include "unimux/pal/ports/uart.hpp"
#include "unimux/pal/platform/stm32/hal1/stm32_hal.hpp"
#include "unimux/core/ring_buffer.hpp"
#include <cstddef>
#include <cstdint>

namespace unimux::pal::stm32
{
/**
 * @brief STM32 HAL1 串口后端。
 */
class STM32UART final : public UARTPort
{
public:
    static constexpr std::size_t RX_CAPACITY = 256U;      ///< 接收环形缓冲容量

    static constexpr std::size_t DMA_RX_SIZE = 128U;      ///< 单次 DMA 接收的长度

    static constexpr std::size_t TX_SLOTS = 3U;           ///< 发送队列槽位数

    static constexpr std::size_t TX_SLOT_SIZE = 128U;     ///< 每个发送槽的字节数

    /**
     * @brief 构造函数。
     * @param handle 串口外设句柄。
     * @param mode 工作方式,收发都按它选择中断或 DMA。
     */
    explicit STM32UART(UART_HandleTypeDef &handle,
                       UARTMode mode = UARTMode::Interrupt) noexcept;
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

    /**
     * @brief 发送数据,非阻塞
     * @param data 数据指针
     * @param size 数据大小
     * @return 发送状态
     */
    core::Status write(const std::uint8_t *data, std::size_t size) noexcept override;

    /**
     * @brief 发送数据,阻塞直到发送完成
     * @param data 数据指针
     * @param size 数据大小
     * @param timeout 超时时间
     * @return 发送状态
     */
    core::Status write_blocking(const std::uint8_t *data, std::size_t size,
                                core::Duration timeout) noexcept override;

    /**
     * @brief 获取发送队列中待发送数据的字节数。
     * @return 待发送数据字节数
     */
    [[nodiscard]] std::size_t tx_pending() const noexcept override;

    /**
     * @brief 因启动发送失败被丢弃的帧数。
     * @return std::uint32_t 累计丢帧数,用于排查“少一帧”这类问题
     * @note 发送由中断出队启动,失败时调用方早已收到 Ok,只能靠这个计数发现。
     */
    [[nodiscard]] std::uint32_t tx_drop_count() const noexcept;

    /**
     * @brief 接收是否仍在工作。
     * @return true 接收中断或 DMA 已挂起
     * @note 返回 false 时 read_available() 会一直是 0,可以据此区分“接收已停”和“暂时没数据”。
     */
    [[nodiscard]] bool is_running() const noexcept override;

    /**
     * @brief 接收重挂失败的累计次数。
     * @return std::uint32_t 累计失败次数
     * @note 中断里重挂失败会静默停在收不到数据的状态,靠这个计数定位线路或 DMA 配置问题。
     */
    [[nodiscard]] std::uint32_t rx_restart_fail_count() const noexcept;

    /**
     * @brief 从接收队列读取数据
     * @param data 数据指针
     * @param capacity 数据大小
     * @return core::Result<std::size_t> 成功时带实际拷贝字节数;暂时没有数据返回 NotReady;空指针或容量为 0 返回 InvalidArgument
     */
    [[nodiscard]] core::Result<std::size_t> read(std::uint8_t *data, std::size_t capacity) noexcept override;

    /**
     * @brief 查看接收队列中数据
     * @param data 数据指针
     * @param capacity 数据大小
     * @return 成功时带实际拷贝字节数;暂时没有数据返回 NotReady;空指针或容量为 0 返回 InvalidArgument
     */
    [[nodiscard]] core::Result<std::size_t> peek(std::uint8_t *data, std::size_t capacity) const noexcept override;

    /**
     * @brief 消费接收队列中数据
     * @param count 消费字节数
     */
    void consume(std::size_t count) noexcept override;

    /**
     * @brief 获取接收队列中可用数据的字节数
     * @return 可用数据字节数
     */
    [[nodiscard]] std::size_t read_available() const noexcept override;

    /**
     * @brief 绑定事件钩子:接收缓冲有新字节、发送完成或出错时触发。
     * @note 字节仍留在环形缓冲里,用 read() / peek() 取——钩子只负责「来读了」。
     * @note 运行期改绑安全:写侧关中断赋值,中断侧在临界区内取副本、临界区外调用。
     * @param hook 钩子,空钩子表示不通知
     */
    void set_event_hook(core::EventHook hook) noexcept override;

    /// 接收完成,供 HAL 回调入口转接
    static void dispatch_rx(UART_HandleTypeDef *handle) noexcept;
    /// 空闲线检测,交付已收到的字节并重挂 DMA
    static void dispatch_rx_event(UART_HandleTypeDef *handle, std::uint16_t size) noexcept;
    /// 发送完成,出队并启动下一帧
    static void dispatch_tx(UART_HandleTypeDef *handle) noexcept;
    /// 总线错误,供 HAL 回调入口转接,按句柄找到实例并收尾
    static void dispatch_error(UART_HandleTypeDef *handle) noexcept;

private:
    /**
     * @brief 根据句柄查找实例。
     * @param handle 串口外设句柄
     * @return STM32UART* 实例指针,找不到返回 nullptr
     */
    [[nodiscard]] static STM32UART *find(UART_HandleTypeDef *handle) noexcept;

    // HAL 回调收尾入口
    void on_rx() noexcept;
    void on_rx_event(std::uint16_t size) noexcept;
    void on_tx() noexcept;
    void on_error() noexcept;

    /**
     * @brief 重新启动接收。
     * @return core::Status 状态
     */
    core::Status rearm_rx() noexcept;
    // 记录重挂结果:成功保持运行,失败停接收并计数。
    void track_rearm(core::Status status) noexcept;
    // 从队列头取一帧启动 DMA/中断发送,失败时丢弃该帧。
    core::Status start_tx() noexcept;

    UART_HandleTypeDef &handle_;    // 串口外设句柄
    const UARTMode mode_;           // 中断或 DMA,收发共用
    std::size_t slot_;
    bool is_started_{false};
    std::uint32_t rx_restart_fail_count_{0U};    // 接收重挂失败次数
    core::RingBuffer<std::uint8_t, RX_CAPACITY> queue_{};
    std::uint8_t rx_byte_{0U};
    // 钩子按值保存,改绑在临界区内完成,中断侧取副本后调用
    core::EventHook event_hook_{};

    // 发送队列:任务态写 tx_tail_,中断态读 tx_head_,读写都在临界区内。
    std::uint8_t tx_head_{0U};    // 发送队列头指针
    std::uint8_t tx_tail_{0U};    // 发送队列尾指针
    std::uint8_t tx_count_{0U};
    std::uint32_t tx_drop_count_{0U};      // 启动失败被丢弃的帧数            // 发送队列中待发送数据的字节数
    std::uint16_t tx_size_[TX_SLOTS]{};    // 发送队列槽位大小
};
}    // namespace unimux::pal::stm32
