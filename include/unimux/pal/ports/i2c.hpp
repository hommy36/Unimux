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
 * @brief 提供公共 I2C 端口接口。
================================================================================
 */
#pragma once
#include "unimux/core/callback.hpp"
#include "unimux/core/status.hpp"
#include "unimux/core/time.hpp"
#include <cstddef>
#include <cstdint>

namespace unimux::pal
{
/**
 * @brief I2C 请求
 */
struct I2CRequest
{
    std::uint8_t address{0U};           // 右对齐 7 位地址
    const std::uint8_t *tx{nullptr};    // 发送数据
    std::size_t tx_size{0U};            // 发送数据长度
    std::uint8_t *rx{nullptr};          // 接收数据
    std::size_t rx_size{0U};            // 接收数据长度
};

/**
 * @brief I2C 完成回调,第二个参数为是否成功完成
 * @note in_isr 由后端现场判定,不硬编码;签名带 noexcept,回调通常在中断里触发。
 */
using I2CCompletion = core::Callback<void(bool in_isr, core::Status status) noexcept>;

/**
 * @brief I2C 端口:同步阻塞收发 + 可选的异步提交
 * @note 与 SPIPort 同构:同步与异步是同一台状态机的两个入口,同一条总线上二者互斥,
 *       所以「总线忙不忙」属于这个契约,不属于异步那一半。
 */
class I2CPort
{
public:
    virtual ~I2CPort() = default;

    /**
     * @brief 总线是否正被占用(阻塞传输与异步传输都算)
     * @return true 忙
     * @return false 空闲
     */
    [[nodiscard]] virtual bool is_busy() const noexcept
    {
        return false;
    }

    // 总线契约:一次传输在总线层面是原子的,不会与同总线的其它传输交错。
    // 同一总线的并发调用由调用方串行化——框架不隐式加锁:隐式加锁会让中断里的
    // 调用卡死,而异步完成回调就运行在中断里。冲突时后端返回 Busy,调用方可退避重试。

    /**
     * @brief 主机发送
     * @param address 右对齐 7 位地址
     * @param data 数据指针
     * @param size 数据长度
     * @param timeout 超时时间,单位毫秒
     * @return core::Status 状态
     */
    virtual core::Status write(std::uint8_t address, const std::uint8_t *data,
                               std::size_t size, core::Duration timeout) noexcept = 0;

    /**
     * @brief 主机接收
     * @param address 右对齐 7 位地址
     * @param data 数据指针
     * @param size 数据长度
     * @param timeout 超时时间,单位毫秒
     * @return core::Status 状态
     */
    virtual core::Status read(std::uint8_t address, std::uint8_t *data,
                              std::size_t size, core::Duration timeout) noexcept = 0;

    /**
     * @brief 主机发送并接收
     * @param address 右对齐 7 位地址
     * @param tx 发送数据指针
     * @param tx_size 发送数据长度
     * @param rx 接收数据指针
     * @param rx_size 接收数据长度
     * @param timeout 超时时间,单位毫秒
     * @return core::Status 状态
     */
    virtual core::Status write_read(std::uint8_t address, const std::uint8_t *tx,
                                    std::size_t tx_size, std::uint8_t *rx,
                                    std::size_t rx_size, core::Duration timeout) noexcept = 0;

    /**
     * @brief 复位控制器状态
     * @return core::Status 状态
     */
    virtual core::Status recover() noexcept = 0;

    // ---- 异步:默认不支持,后端按需覆写 ----

    /**
     * @brief 提交 I2C 请求
     * @note tx/rx 指向的缓冲在回调触发前必须保持有效,不得是栈上临时对象。
     * @note 允许在中断里提交;总线上已有事务时返回 Busy,由调用方退避。
     * @note 允许在完成回调里再提交下一次传输(链式提交)。后端必须保证调用回调
     *       之前已经释放总线状态。
     * @param request I2C 请求
     * @param callback 完成回调
     * @return core::Status 状态
     */
    virtual core::Status submit(const I2CRequest &request, I2CCompletion callback) noexcept
    {
        (void)request;
        (void)callback;
        return {core::StatusCode::Unsupported, core::Source::Pal};
    }

    /**
     * @brief 中止 I2C 请求
     * @return core::Status 状态
     */
    virtual core::Status abort() noexcept
    {
        return {core::StatusCode::Unsupported, core::Source::Pal};
    }
};
}    // namespace unimux::pal
