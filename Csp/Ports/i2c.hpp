#pragma once
#include "callback.hpp"
#include <cstddef>
#include <cstdint>

namespace unimux::csp
{
/**
 * @brief I2C 请求
 */
struct I2cRequest
{
    std::uint8_t address{0U};           // 7 位地址
    const std::uint8_t *tx{nullptr};    // 发送数据
    std::size_t tx_size{0U};            // 发送数据长度
    std::uint8_t *rx{nullptr};          // 接收数据
    std::size_t rx_size{0U};            // 接收数据长度
};

/**
 * @brief I2C 完成回调,参数为是否成功完成
 */
using I2cCompletion = core::Callback<void(bool)>;

/**
 * @brief I2C 总线接口
 */
class I2cBus
{
public:
    virtual ~I2cBus() = default;

    // 主机发送。地址无应答、总线忙、参数非法或超时返回 false。
    virtual bool write(std::uint8_t address, const std::uint8_t *data,
                       std::size_t size, std::uint32_t timeout_ms) noexcept = 0;

    // 主机接收。语义与 write 相同。
    virtual bool read(std::uint8_t address, std::uint8_t *data,
                      std::size_t size, std::uint32_t timeout_ms) noexcept = 0;

    // 组合事务:START + 写 tx + repeated START + 读 rx + STOP。
    // 读寄存器必须用这个接口;拆成两次独立事务会在中间插入 STOP,
    // 部分从机会因此丢失地址指针。
    virtual bool write_read(std::uint8_t address, const std::uint8_t *tx,
                            std::size_t tx_size, std::uint8_t *rx,
                            std::size_t rx_size, std::uint32_t timeout_ms) noexcept = 0;

    // 复位控制器状态,清除 HAL 的 BUSY 卡死。
    // 只重置外设;从机持续拉低 SDA 的物理卡死需要板级 GPIO 时序恢复,
    // 不在本接口内。只能在任务上下文、确认没有在途事务时调用。
    virtual bool recover() noexcept = 0;
};

// 异步 I2C:提交后立即返回,完成时回调,语义与 SpiAsync 对齐。
class I2cAsync
{
public:
    virtual ~I2cAsync() = default;

    // 返回 true 表示已交给 DMA;参数非法、总线忙或长度超限返回 false。
    // tx 在提交时复制,返回后可释放;rx 必须活到回调触发。
    // rx_size 为 0 时执行纯发送,tx_size 为 0 时执行纯接收。
    virtual bool submit(const I2cRequest &request, I2cCompletion done) noexcept = 0;

    // 请求中止,只能在任务上下文调用。中止完成前 is_busy() 仍为 true,
    // 且不会触发完成回调。
    virtual bool abort() noexcept = 0;

    [[nodiscard]] virtual bool is_busy() const noexcept = 0;
};
}    // namespace unimux::csp
