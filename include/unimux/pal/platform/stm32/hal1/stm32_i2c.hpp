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
 * @file stm32_i2c.hpp
 * @brief 提供 STM32 HAL1 I2C 主机的接口声明。
 * @date 2026-12-03
  * @note 阻塞接口走 HAL 轮询,异步接口走 DMA;同一总线上的并发由内部状态机串行化。
 */
#pragma once
#include "unimux/pal/ports/i2c.hpp"
#include "unimux/pal/platform/stm32/hal1/stm32_hal.hpp"
#include <cstddef>
#include <cstdint>

namespace unimux::pal::stm32
{
/**
 * @brief 7 位地址 I2C 主机 STM32 HAL1 实现:阻塞接口走 HAL 轮询,异步接口走 DMA。
 * @note 仅支持 7 位地址,不支持 10 位地址。
 * @note 阻塞模式无上限限制，会自动分块，每块独立 START/STOP，DMA 模式上限取决于 DMA 缓冲区大小。
 */
class STM32I2C final : public I2CPort
{
public:
    static constexpr std::size_t DMA_STAGE_SIZE = 256U;    ///< DMA 单次传输上限,与 HAL2 对齐,覆盖 OLED 129 字节页传输

    /**
     * @brief 构造函数
     * @param handle I2C 处柄
     */
    explicit STM32I2C(I2C_HandleTypeDef &handle) noexcept;

    /**
     * @brief 析构函数
     */
    ~STM32I2C() override;

    STM32I2C(const STM32I2C &) = delete;
    STM32I2C &operator=(const STM32I2C &) = delete;

    /**
     * @brief 主机发送
     * @param address 右对齐 7 位地址
     * @param data 数据指针
     * @param size 数据长度
     * @param timeout 超时时间
     * @return core::Status 状态
     */
    core::Status write(std::uint8_t address, const std::uint8_t *data,
                       std::size_t size, core::Duration timeout) noexcept override;

    /**
     * @brief 主机接收
     * @param address 右对齐 7 位地址
     * @param data 数据指针
     * @param size 数据长度
     * @param timeout 超时时间
     * @return core::Status 状态
     */
    core::Status read(std::uint8_t address, std::uint8_t *data,
                      std::size_t size, core::Duration timeout) noexcept override;

    /**
     * @brief 主机发送接收
     * @param address 右对齐 7 位地址
     * @param tx 发送数据指针
     * @param tx_size 发送数据长度
     * @param rx 接收数据指针
     * @param rx_size 接收数据长度
     * @param timeout 超时时间
     * @return core::Status 状态
     */
    core::Status write_read(std::uint8_t address, const std::uint8_t *tx,
                            std::size_t tx_size, std::uint8_t *rx,
                            std::size_t rx_size, core::Duration timeout) noexcept override;

    /**
     * @brief 主机恢复
     * @return core::Status 状态
     */
    core::Status recover() noexcept override;

    /**
     * @brief 主机提交请求
     * @param request 请求
     * @param callback 完成回调
     * @return core::Status 状态
     */
    core::Status submit(const I2CRequest &request, I2CCompletion callback) noexcept override;

    /**
     * @brief 主机取消请求
     * @note 只对异步 DMA 请求有效。阻塞传输在途时返回 Busy 且不中断，由阻塞调用自己的超时结束
     * @return core::Status 状态
     */
    core::Status abort() noexcept override;

    /**
     * @brief 主机是否繁忙
     * @return true 繁忙 false 未繁忙
     */
    [[nodiscard]] bool is_busy() const noexcept override;

    /// 发送完成,供 HAL 回调入口转接
    static void dispatch_tx_complete(I2C_HandleTypeDef *handle) noexcept;
    /// 接收完成,供 HAL 回调入口转接
    static void dispatch_rx_complete(I2C_HandleTypeDef *handle) noexcept;
    /// 寄存器读的接收完成,供 HAL 回调入口转接
    static void dispatch_mem_rx_complete(I2C_HandleTypeDef *handle) noexcept;
    /// 总线错误,供 HAL 回调入口转接,按句柄找到实例并收尾
    static void dispatch_error(I2C_HandleTypeDef *handle) noexcept;
    /// 传输中止,供 HAL 回调入口转接
    static void dispatch_abort(I2C_HandleTypeDef *handle) noexcept;

private:
    enum class State : std::uint8_t
    {
        Idle,
        Pending,       // 正在异步 DMA 传输
        Completing,    // 正在收尾 DMA 回调,防止中断嵌套重入
        Blocking,      // 正在阻塞轮询
        Aborting,
        Recovering,    // 正在做 DeInit/Init,期间独占总线
    };

    /**
     * @brief 校验参数是否符合要求
     * @note 只校验参数,不校验调用上下文——阻塞接口自己检查上下文,
     *       这样 submit() 才能在中断里使用。
     * @param address 右对齐 7 位地址
     * @return core::Status Ok 表示可以继续
     */
    [[nodiscard]] core::Status check_request(std::uint8_t address) const noexcept;

    /**
     * @brief 检查是否可以开始传输
     * @return true 可以开始传输 
     * @return false 不能开始传输
     */
    [[nodiscard]] bool can_start() const noexcept;

    /**
     * @brief 抢占空闲状态
     * @param target 抢占成功后要置位的状态,异步 DMA 用 Pending,阻塞轮询用 Blocking
     * @return true 抢占成功 
     * @return false 抢占失败
     */
    [[nodiscard]] bool claim(State target) noexcept;

    /**
     * @brief 释放总线占用,置回空闲
     */
    void release_idle() noexcept;

    /**
     * @brief 根据句柄查找实例
     * @param handle I2C 处柄
     * @return STM32I2C* 实例指针
     */
    [[nodiscard]] static STM32I2C *find(I2C_HandleTypeDef *handle) noexcept;

    /**
     * @brief 完成传输,拷回接收数据、释放状态、按需回调
     * @param status 状态
     */
    void finish(core::Status status) noexcept;

    static constexpr std::uint8_t INVALID_SLOT = 0xFFU;    // 无效槽号

    I2C_HandleTypeDef &handle_;          // HAL I2C 句柄
    std::uint8_t slot_{INVALID_SLOT};    // 实例在注册表中的槽号

    volatile State state_{State::Idle};    // 传输状态
    std::uint16_t address_{0U};            // 当前地址

    I2CRequest active_;                // 当前请求
    I2CCompletion done_callback_{};    // 当前完成回调
};
}    // namespace unimux::pal::stm32
