#pragma once
#include "ring_buffer.hpp"
#include <cstddef>
#include <cstdint>

namespace unimux::csp
{
// 接收方式。DmaIdle 是普通 DMA + IDLE,DMA 每轮要重挂;CircularDmaIdle 是
// 循环 DMA + IDLE,DMA 不需要重挂。后端按自身能力支持其中一种,不支持的
// 取值在 start() 返回 false。
enum class UartRxMode : std::uint8_t
{
    Interrupt,
    DmaIdle,
    CircularDmaIdle
};

// 字节流串口:发送阻塞,接收由中断填入环形缓冲,读取不阻塞。
class UartPort
{
public:
    virtual ~UartPort() = default;

    // 阻塞发送全部字节。参数非法、HAL 失败或超时返回 false。
    virtual bool write(const std::uint8_t *data, std::size_t size,
                       std::uint32_t timeout_ms) noexcept = 0;

    // 非阻塞读取,返回实际拷贝的字节数,0 表示当前没有数据。
    // 读取即消费,数据被拷贝到调用方缓冲后从队列中移除。
    virtual std::size_t read(std::uint8_t *data, std::size_t capacity) noexcept = 0;

    // 只读视图:按顺序拷贝当前未读字节,不消费。
    // 返回的 view.begin 可用于随后的 consume_to。
    [[nodiscard]] virtual core::RingView peek(std::uint8_t *data,
                                              std::size_t capacity) const noexcept = 0;

    // 消费到绝对序号 position 为止,只能前进。
    virtual void consume_to(std::uint32_t position) noexcept = 0;

    // 当前可读字节数。
    [[nodiscard]] virtual std::size_t available() const noexcept = 0;
};
}    // namespace unimux::csp
