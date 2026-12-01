#pragma once
#include "callback.hpp"
#include "Ports/gpio.hpp"
#include <cstddef>
#include <cstdint>

// 同步 SPI 总线。一次调用完成一次事务:可选自动拉低/拉高片选,再收发字节。
// 同一条总线同一时刻只允许一个调用者;需要并发时由上层串行化。
namespace unimux::csp
{
// 表示本次事务不控制片选。
inline constexpr Pin NO_CS = 0xFFFFU;

// 实现方式。两种都是阻塞语义,返回时数据已经收完。
enum class SpiMode : std::uint8_t
{
    Polling,    // CPU 逐字节搬运
    Dma,        // DMA 搬运,调用者等待完成
};

struct SpiRequest
{
    Pin cs{NO_CS};                      // 片选引脚,NO_CS 表示由调用方自己控制
    const std::uint8_t *tx{nullptr};    // 发送缓冲,为空表示只接收
    std::uint8_t *rx{nullptr};          // 接收缓冲,为空表示只发送
    std::size_t size{0};                // 字节数,发送和接收共用
};

// 完成回调在中断上下文执行,只允许置标志、发信号量或写队列。
using SpiCompletion = core::Callback<void(bool)>;

class SpiBus
{
public:
    virtual ~SpiBus() = default;

    // 执行一次事务。size 为 0 时返回 true 且不碰片选;
    // tx 和 rx 都为空、片选编码非法、帧宽不是 8 bit 时返回 false。
    virtual bool transfer(const SpiRequest &request, std::uint32_t timeout_ms) noexcept = 0;
};

// 异步 SPI。只有 dma 后端支持;polling 后端的 submit 返回 false。
class SpiAsync
{
public:
    virtual ~SpiAsync() = default;

    // 返回 true 表示已交给 DMA;参数非法、总线忙或长度超限返回 false。
    // request.rx 必须活到回调触发,tx 在提交后即可释放。
    virtual bool submit(const SpiRequest &request, SpiCompletion done) noexcept = 0;

    // 中止当前事务,只能在任务上下文调用;中止后不回调。
    virtual bool abort() noexcept = 0;

    [[nodiscard]] virtual bool is_busy() const noexcept = 0;
};
}    // namespace unimux::csp
