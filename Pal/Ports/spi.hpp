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
 * @brief 提供公共 SPI 端口接口。
================================================================================
 */
#pragma once
#include "callback.hpp"
#include "Ports/gpio.hpp"
#include "time.hpp"
#include "status.hpp"
#include <cstddef>
#include <cstdint>
#include <span>

/**
 * @brief SPI 总线接口
 */
namespace unimux::pal
{
/**
 * @brief SPI 传输段
 * @note 时钟数取 tx_size 与 rx_size 的较大值
 */
struct SPISegment
{
    const std::uint8_t *tx{nullptr};    // 发送缓冲区，为空表示只接收
    std::size_t tx_size{0};             // 发送字节数
    std::uint8_t *rx{nullptr};          // 接收缓冲区，为空表示只发送
    std::size_t rx_size{0};             // 接收字节数
};

/**
 * @brief SPI 传输请求
 * @note 多个段在同一个片选窗口内连续执行
 */
struct SPIRequest
{
    // 片选对象。nullptr 表示本次事务不控制片选,由调用方自己拉电平。
    const CSPin *cs{nullptr};
    std::span<const SPISegment> segments;    // 传输段
};

/**
 * @brief SPI 传输完成回调
 * @note in_isr 由后端现场判定,不硬编码;第二个参数是本次传输的结果,core::Ok 表示成功。
 * @note 签名带 noexcept:完成回调通常在 DMA 中断里触发,异常穿过中断边界没有兜底。
 * @note 回调在后端的临界区外触发,因此可能被更高优先级中断重入;目标必须可重入。
 */
using SPICompletion = core::Callback<void(bool in_isr, core::Status) noexcept>;

class SPIBus
{
public:
    virtual ~SPIBus() = default;

    // 总线契约:一次 transfer 在总线层面是原子的,不会与同总线的其它传输交错。
    // 同一总线的并发调用由调用方串行化——框架不隐式加锁:隐式加锁会让中断里的
    // 调用卡死,而异步完成回调就运行在中断里。冲突时后端返回 Busy,调用方可退避重试。

    /**
     * @brief 只发送,接收到的数据丢弃
     * @param cs 片选对象,nullptr 表示不控制片选
     * @param data 发送缓冲区
     * @param timeout 超时时间,0 表示不等待,只尝试一次
     * @return core::Status 状态
     */
    [[nodiscard]] core::Status write(const CSPin *cs, std::span<const std::uint8_t> data,
                                     core::Duration timeout) noexcept
    {
        const SPISegment segment{data.data(), data.size(), nullptr, 0U};
        return transfer(SPIRequest{cs, {&segment, 1U}}, timeout);
    }

    /**
     * @brief 只接收,发送 0xFF 填充产生时钟
     * @param cs 片选对象,nullptr 表示不控制片选
     * @param out 接收缓冲区
     * @param timeout 超时时间,0 表示不等待,只尝试一次
     * @return core::Status 状态
     */
    [[nodiscard]] core::Status read(const CSPin *cs, std::span<std::uint8_t> out,
                                    core::Duration timeout) noexcept
    {
        const SPISegment segment{nullptr, 0U, out.data(), out.size()};
        return transfer(SPIRequest{cs, {&segment, 1U}}, timeout);
    }

    /**
     * @brief 全双工收发数据
     * @param cs 片选对象,nullptr 表示不控制片选
     * @param tx 发送缓冲区,可以比 rx 短,不足部分由实现补 0xFF
     * @param rx 接收缓冲区,不能比 tx 短
     * @param timeout 超时时间,0 表示不等待,只尝试一次
     * @return core::Status 状态
     * @note 典型用法是"命令 + 读数据":tx 给命令,rx 给完整接收长度
     */
    [[nodiscard]] core::Status write_read(const CSPin *cs, std::span<const std::uint8_t> tx,
                                          std::span<std::uint8_t> rx,
                                          core::Duration timeout) noexcept
    {
        if (rx.size() < tx.size())
        {
            return {core::StatusCode::InvalidArgument, core::Source::Pal};
        }
        const SPISegment segment{tx.data(), tx.size(), rx.data(), rx.size()};
        return transfer(SPIRequest{cs, {&segment, 1U}}, timeout);
    }

protected:
    /**
     * @brief 执行一次 SPI 传输
     * @note 在总线层面是原子的;同总线的并发调用由调用方串行化。
     * @param request SPI 传输请求
     * @param timeout 超时时间,0 表示不等待,只尝试一次
     * @return core::Status 状态,总线忙时返回 Busy
     */
    virtual core::Status transfer(const SPIRequest &request, core::Duration timeout) noexcept = 0;
};

/**
 * @brief SPI 异步传输接口
 */
class SPIAsync
{
public:
    virtual ~SPIAsync() = default;

    /**
     * @brief 提交异步 SPI 传输
     * @param request SPI 传输请求
     * @param callback 传输完成回调
     * @return core::Status 状态,只表示是否受理,不代表传输结果
     */
    virtual core::Status submit(const SPIRequest &request, SPICompletion callback) noexcept = 0;

    /**
     * @brief 中止当前异步 SPI 传输
     * @return core::Status 状态
     */
    virtual core::Status abort() noexcept = 0;

    [[nodiscard]] virtual bool is_busy() const noexcept = 0;
};
}    // namespace unimux::pal
