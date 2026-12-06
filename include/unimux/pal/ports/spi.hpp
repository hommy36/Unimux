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
#include "unimux/core/callback.hpp"
#include "unimux/pal/ports/gpio.hpp"
#include "unimux/core/time.hpp"
#include "unimux/core/status.hpp"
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

/**
 * @brief SPI 端口:同步阻塞收发 + 可选的异步提交
 * @note 同步与异步是同一台状态机的两个入口,不是两种总线:同一条总线上二者互斥。
 *       所以它们放在一个契约里,而不是拆成两个类型——拆开会让「总线忙不忙」这个
 *       纯总线属性被迫挂在异步接口上,同步调用方反而问不到。
 * @note 没有 DMA 的后端只实现 transfer,submit / abort 沿用默认的 Unsupported。
 */
class SPIPort
{
public:
    virtual ~SPIPort() = default;

    /**
     * @brief 总线是否正被占用(阻塞传输与异步传输都算)
     * @note 这是总线属性,与调用方用哪种方式收发无关。
     * @return true 忙
     * @return false 空闲
     */
    [[nodiscard]] virtual bool is_busy() const noexcept
    {
        return false;
    }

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

    // ---- 异步:默认不支持,后端按需覆写。设备持有一个引用就同时具备两种能力 ----

    /**
     * @brief 提交异步 SPI 传输
     * @note 默认返回 Unsupported:没有 DMA 的后端不需要为它写空实现。
     * @note 允许在中断里提交。「数据就绪中断直接发起 DMA」是支持的用法,后端不得
     *       以「上下文不允许」为由拒绝;总线上已有事务时返回 Busy,由调用方退避。
     * @note 允许在完成回调里再提交下一次传输(链式提交)。后端必须保证调用回调
     *       之前已经释放总线状态,否则链式提交会拿到假的 Busy。
     * @note request 里的 tx / rx 缓冲必须活到回调触发,不得是栈上临时对象。
     * @param request SPI 传输请求
     * @param callback 传输完成回调
     * @return core::Status 状态,只表示是否受理,不代表传输结果
     */
    virtual core::Status submit(const SPIRequest &request, SPICompletion callback) noexcept
    {
        (void)request;
        (void)callback;
        return {core::StatusCode::Unsupported, core::Source::Pal};
    }

    /**
     * @brief 中止当前异步 SPI 传输
     * @return core::Status 状态
     */
    virtual core::Status abort() noexcept
    {
        return {core::StatusCode::Unsupported, core::Source::Pal};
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
}    // namespace unimux::pal
