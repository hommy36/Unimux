#pragma once
#include "bytes.hpp"
#include "ring_buffer.hpp"
#include "status.hpp"
#include "time.hpp"
#include <cstddef>
#include <cstdint>

namespace unimux::csp
{
// USB CDC 虚拟串口。发送阻塞到整帧交给 USB 栈,接收侧按绝对序号消费。
class UsbCdcPort
{
public:
    virtual ~UsbCdcPort() = default;

    // 返回成功时传输完成。Busy 表示未提交，Timeout 表示已提交但尚未完成。
    // 发送缓冲由驱动持有，调用结束后调用方可释放或复用 data。
    [[nodiscard]] virtual core::Status write(core::ByteView data, core::Duration timeout) noexcept = 0;

    virtual std::size_t read(std::uint8_t *data, std::size_t capacity) noexcept = 0;
    [[nodiscard]] virtual core::RingView peek(std::uint8_t *data,
                                              std::size_t capacity) const noexcept = 0;
    virtual void consume_to(std::uint32_t position) noexcept = 0;
    [[nodiscard]] virtual std::size_t available() const noexcept = 0;
};
}    // namespace unimux::csp
