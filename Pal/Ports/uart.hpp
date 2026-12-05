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
 * @brief 提供公共串口端口接口。
================================================================================
 */
#pragma once
#include "result.hpp"
#include "ring_buffer.hpp"
#include "status.hpp"
#include "time.hpp"
#include <cstddef>
#include <cstdint>

namespace unimux::pal
{
/**
 * @brief 串口工作方式。
 * @note 只表达字节由谁搬运,收发都按它选择;两个后端都使用 direct DMA + IDLE 重挂。
*/
enum class UartMode : std::uint8_t
{
    Interrupt,         // 中断收发
    Dma                // DMA 收发
};

// 字节流串口:发送受理后由 IT/DMA 异步搬走,接收由中断填入环形缓冲,读取不阻塞。
class UartPort
{
public:
    virtual ~UartPort() = default;

    /**
     * @brief 非阻塞发送
     * @note 数据会先复制到内部暂存区,返回后调用方缓冲可立即复用。
     * @param data 数据指针
     * @param size 字节数
     * @return core::Status 状态
     */
    virtual core::Status write(const std::uint8_t *data, std::size_t size) noexcept = 0;

    /**
     * @brief 阻塞发送,全部字节发完才返回。
     * @param data 数据指针
     * @param size 字节数
     * @param timeout 超时时间,0 表示不等待,只尝试一次
     * @return core::Status 状态
     */
    virtual core::Status write_blocking(const std::uint8_t *data, std::size_t size,
                                        core::Duration timeout) noexcept = 0;

    /**
     * @brief 已受理但还没发完的字节数
     * @return std::size_t 待发字节数,0 表示空闲
     */
    [[nodiscard]] virtual std::size_t tx_pending() const noexcept = 0;

    /**
     * @brief 非阻塞读取,读取即消费
     * @note 数据被拷贝到调用方缓冲后从队列中移除
     * @param data 目标缓冲
     * @param capacity 缓冲字节数
     * @return core::Result<std::size_t> 成功时带实际拷贝字节数;暂时没有数据返回 NotReady
     */
    [[nodiscard]] virtual core::Result<std::size_t> read(std::uint8_t *data,
                                                        std::size_t capacity) noexcept = 0;

    /**
     * @brief 只读视图:按顺序拷贝当前未读字节,不消费
     * @param data 数据指针
     * @param capacity 最大字节数
     * @return core::RingView 返回 view,用于 consume_to 消费数据
     */
    [[nodiscard]] virtual core::RingView peek(std::uint8_t *data, std::size_t capacity) const noexcept = 0;

    /**
     * @brief 消费到绝对序号 position 为止,只能前进
     * @param position 目标序号
     */
    virtual void consume_to(std::uint32_t position) noexcept = 0;

    /**
     * @brief 当前可读字节数
     * @return std::size_t 可读字节数
     */
    [[nodiscard]] virtual std::size_t read_available() const noexcept = 0;
};
}    // namespace unimux::pal
