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
 * @file stm32_spi.hpp
 * @brief 提供 STM32 HAL1 SPI 传输的接口。
 * @date 2026-12-04
 */
#pragma once
#include "unimux/pal/ports/spi.hpp"
#include "unimux/pal/platform/stm32/hal1/stm32_hal.hpp"
#include <cstddef>
#include <cstdint>

namespace unimux::pal::stm32
{
/**
 * @brief STM32 HAL 的 SPI 实现。
 * @note MX_SPIx_Init 和片选引脚的输出配置都必须在调用前完成。
 * @note submit() 支持两种 DMA 路径:
 *       - 纯写(rx == nullptr && rx_size == 0): 走 HAL_SPI_Transmit_DMA,无需配置 RX DMA;
 *         <= DMA_STAGE_SIZE 拷入 .dma_buffer 暂存(兼容 DTCMRAM),257..65535 B 零拷贝直推(源缓冲须 DMA 可达)。
 *       - 全双工/纯读: 走 HAL_SPI_TransmitReceive_DMA,要求 TX+RX DMA,单次上限 DMA_STAGE_SIZE。
 */
class STM32SPI final : public SPIPort
{
public:
    static constexpr std::size_t DMA_STAGE_SIZE = 256U;    ///< 全双工/纯写暂存区上限(字节)

    /**
     * @brief 构造函数。
     * @param handle HAL SPI 句柄。
     */
    explicit STM32SPI(SPI_HandleTypeDef &handle) noexcept;

    /**
     * @brief 析构函数。
     */
    ~STM32SPI() noexcept override;

    STM32SPI(const STM32SPI &) = delete;
    STM32SPI &operator=(const STM32SPI &) = delete;

    /**
     * @brief 异步传输。
     * @param request 传输请求。
     * @param callback 传输完成回调。
     * @return core::Status 状态。
     */
    core::Status submit(const SPIRequest &request, SPICompletion callback) noexcept override;

    /**
     * @brief 取消异步传输。
     * @return core::Status 状态。
     */
    core::Status abort() noexcept override;

    /**
     * @brief 检查是否正在传输。
     * @return 是否正在传输。
     */
    [[nodiscard]] bool is_busy() const noexcept override;

    /// 传输完成,供 HAL 回调入口转接,按句柄找到实例并收尾
    static void dispatch_complete(SPI_HandleTypeDef *handle) noexcept;
    /// 总线错误,供 HAL 回调入口转接
    static void dispatch_error(SPI_HandleTypeDef *handle) noexcept;

protected:
    /**
     * @brief 同步传输。
     * @note Ports 契约里 transfer 是 protected:外部只能通过 write / read / write_read 使用。
     * @param request 传输请求。
     * @param timeout 超时时间,0 表示不等待,只尝试一次。
     * @return core::Status 状态,总线忙时返回 Busy。
     */
    core::Status transfer(const SPIRequest &request, core::Duration timeout) noexcept override;

private:
    /**
     * @brief 根据句柄查找实例。
     * @param handle SPI 句柄。
     * @return STM32SPI* 实例指针,找不到返回 nullptr。
     * @note 查表在临界区内完成,与析构的注销互斥。
     */
    [[nodiscard]] static STM32SPI *find(SPI_HandleTypeDef *handle) noexcept;

    /**
     * @brief SPI 状态机状态。
     */
    enum class State : std::uint8_t
    {
        Idle,
        Pending,       // 正在异步 DMA 传输
        Completing,    // 正在收尾 DMA 回调,防止中断嵌套重入
        Blocking,      // 正在阻塞轮询
        Aborting,
    };

    /**
     * @brief 检查是否可以占用总线。
     * @return 是否可以占用总线。
     */
    [[nodiscard]] bool is_ready() const noexcept;

    /**
     * @brief 尝试占用总线。
     * @param target 目标状态。
     * @return 是否成功占用总线。
     */
    [[nodiscard]] bool claim(State target) noexcept;

    /**
     * @brief 释放空闲状态。
     */
    void release_idle() noexcept;

    /**
     * @brief 中断上下文,结束 DMA 事务、拉高片选并执行用户回调。
     * @param status 本次传输的结果。
     */
    void finish_dma(core::Status status) noexcept;

    // 片选操作。空片选表示本次事务不控制片选,由调用方自己拉电平。
    void select_cs() noexcept
    {
        if (cs_ != nullptr)
        {
            cs_->select();
        }
    }
    void deselect_cs() noexcept
    {
        if (cs_ != nullptr)
        {
            cs_->deselect();
        }
    }

    SPI_HandleTypeDef &handle_;
    std::uint8_t slot_{0xFFU};

    // 任务与中断共同访问,读写都在 PRIMASK 临界区或 volatile 下进行。
    volatile State state_{State::Idle};

    // 异步只有单段,这里按值保存段信息,避免引用调用方的临时数据。
    SPISegment active_segment_{};
    std::size_t active_size_{0};    // 本次事务的时钟字节数
    SPICompletion done_callback_{};
    const CSPin *cs_{nullptr};      // 本次事务的片选,nullptr 表示不控制
};
}    // namespace unimux::pal::stm32
