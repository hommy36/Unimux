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
#include "event_hook.hpp"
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
enum class UARTMode : std::uint8_t
{
    Interrupt,         // 中断收发
    DMA                // DMA 收发
};

// 字节流串口:发送受理后由 IT/DMA 异步搬走,接收由中断填入环形缓冲,读取不阻塞。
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

    /**
     * @brief 绑定事件钩子:接收缓冲有新字节、发送完成或出错时触发
     * @note 字节仍留在环形缓冲里,用 read() / peek() 取——钩子只负责「来读了」。
     * @note 触发粒度:发送完成按帧触发(每帧一次 HAL 回调),不是队列排空;中断模式下每收到 1 字节触发一次。
     * @note 只允许在启动外设之前绑定;运行期改绑需要平台临界区保护。
     *       没有异步数据源的后端不实现,钩子不会被触发。
     * @param hook 钩子,空钩子表示不通知
     */
    virtual void set_event_hook(core::EventHook hook) noexcept { (void)hook; }
};
}    // namespace unimux::pal
