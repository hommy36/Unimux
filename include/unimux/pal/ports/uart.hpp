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
 * @file uart.hpp
 * @brief 提供公共串口端口接口。
 * @date 2026-12-07
 */
#pragma once
#include "unimux/core/event_hook.hpp"
#include "unimux/core/result.hpp"
#include "unimux/core/status.hpp"
#include "unimux/core/time.hpp"
#include <cstddef>
#include <cstdint>

namespace unimux::pal
{
/**
 * @brief 串口工作方式。
 * @note 只表达字节由谁搬运,收发都按它选择;两个后端都使用 direct DMA + IDLE 重挂。
*/
enum class UARTMode : std::uint8_t
{
    Interrupt,         // 中断收发
    DMA                // DMA 收发
};

/**
 * @brief 字节流串口端口
 * @details 发送受理后由中断或 DMA 异步搬走,接收由中断填入环形缓冲,读取不阻塞。
 *          收发的搬运方式由 UARTMode 选择,两个后端都使用 direct DMA 加 IDLE 重挂。
 * @note 字节流没有帧边界:帧同步由调用方按偏移自己算。
 */
class UARTPort
{
public:
    virtual ~UARTPort() = default;

    /**
     * @brief 启动接收:使能接收中断,收到的字节进环形缓冲
     * @note 外设初始化由 CubeMX 生成的代码负责,本接口只管「开始收」。
     *       发送不需要显式启动,write() 会自己启动。
     * @return core::Status 状态
     */
    [[nodiscard]] virtual core::Status start() noexcept
    {
        return {core::StatusCode::Unsupported, core::Source::Pal};
    }

    /**
     * @brief 停止接收:关闭接收中断,缓冲里已收到的字节仍可读
     * @note 默认不支持;支持 start() 的后端应当一并覆写。
     * @return core::Status 状态
     */
    [[nodiscard]] virtual core::Status stop() noexcept
    {
        return {core::StatusCode::Unsupported, core::Source::Pal};
    }

    /**
     * @brief 端口是否在运行
     * @note 表示「已 start 且接收链路仍然活着」。中断重挂失败会让它变 false,
     *       所以它同时是诊断口子:返回 false 时 read_available() 会一直是 0。
     * @return true 在运行
     * @return false 未启动或接收已停
     */
    [[nodiscard]] virtual bool is_running() const noexcept
    {
        return false;
    }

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
     * @note 拷贝期间必须没有并发写入,否则可能读到新旧混合的数据;
     *       需要并发就从 read() 取,不要用 peek。契约里不再暴露 RingView 与绝对序号,
     *       字节流的帧同步由调用方按偏移自己算。
     * @param data 数据指针
     * @param capacity 最大字节数
     * @return core::Result<std::size_t> 成功时带实际拷贝字节数(可能为 0);
     *         空指针或容量为 0 返回 InvalidArgument
     */
    [[nodiscard]] virtual core::Result<std::size_t> peek(std::uint8_t *data,
                                                        std::size_t capacity) const noexcept = 0;

    /**
     * @brief 消费头部的 count 个字节,只能前进
     * @note count 由上一次 peek() 的返回值得出;超过当前可读量时后端按可读量钳位。
     * @param count 要消费的字节数
     */
    virtual void consume(std::size_t count) noexcept = 0;

    /**
     * @brief 当前可读字节数
     * @return std::size_t 可读字节数
     */
    [[nodiscard]] virtual std::size_t read_available() const noexcept = 0;

    /**
     * @brief 绑定事件钩子:接收缓冲有新字节、发送完成或出错时触发
     * @note 字节仍留在环形缓冲里,用 read() / peek() 取——钩子只负责「来读了」。
     * @note 触发粒度:发送完成按帧触发(每帧一次 HAL 回调),不是队列排空;中断模式下每收到 1 字节触发一次。
     * @note 运行期改绑由后端保证安全:改绑与触发不会互相看到半份回调,
     *       旧回调可能仍在执行最后一次调用。
     *       没有异步数据源的后端不实现,钩子不会被触发。
     * @note 钩子在后端的临界区外触发,因此可能被更高优先级中断重入;目标必须可重入。
     * @param hook 钩子,空钩子表示不通知
     */
    virtual void set_event_hook(core::EventHook hook) noexcept { (void)hook; }
};
}    // namespace unimux::pal
