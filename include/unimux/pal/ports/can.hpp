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
 * @file can.hpp
 * @brief 提供公共 CAN 端口接口。
 * @date 2026-12-07
 */
#pragma once
#include "unimux/core/callback.hpp"
#include "unimux/core/event_hook.hpp"
#include "unimux/core/result.hpp"
#include "unimux/core/status.hpp"
#include "unimux/core/time.hpp"
#include <cstddef>
#include <cstdint>

/**
 * @namespace unimux::pal
 * @brief 平台抽象层:上层只依赖端口契约,不接触任何 HAL 类型。
 * @details 由 Ports 与 Platform 两部分组成:Ports 是端口契约,Platform 是平台选择入口与后端实现。
 *          设备与模块代码只包含 Ports 与 platform.hpp,不直接包含任何后端头文件。
 */
namespace unimux::pal
{
/**
 * @brief CAN 标识符
 * 区分标准帧 11 位与扩展帧 29 位
 */
struct CANId
{
    static constexpr std::uint32_t standard_max = 0x7FF;         ///< 标准帧 id 上限,11 位
    static constexpr std::uint32_t extended_max = 0x1FFFFFFF;    ///< 扩展帧 id 上限,29 位

    std::uint32_t value{0};     ///< id 数值,是否有效由 is_valid() 按帧类型判断
    bool is_extended{false};    ///< 是否为扩展帧

    /**
     * @brief 检查帧id是否为有效值
     * @return true 有效
     * @return false 无效
     */
    constexpr bool is_valid() const
    {
        return is_extended ? value <= extended_max : value <= standard_max;
    }

    /**
     * @brief 允许 CANId 之间的比较操作
     * @return true id 值相同 且帧类型相同
     * @return false id 值或帧类型不同或为无效帧
     */
    friend constexpr bool operator==(const CANId &, const CANId &) = default;
};

/**
 * @brief 经典 CAN 帧，数据长度 0~8
 */
struct CANFrame
{
    CANId id{};                ///< 帧标识
    std::uint8_t data[8]{};    ///< 数据段,只前 size 字节有效
    std::uint8_t size{0};      ///< 有效数据长度,0 到 8
};

/**
 * @brief CAN FD 帧，数据长度 0~64
 */
struct CANFDFrame
{
    static constexpr std::size_t MAX_DATA = 64U;    ///< 单帧数据上限

    CANId id{};                       ///< 帧标识
    std::uint8_t data[MAX_DATA]{};    ///< 数据段,只前 size 字节有效
    std::uint8_t size{0};             ///< 有效数据长度,0 到 64
    bool brs{false};                  ///< 数据段是否变速,即 CAN FD 的 BRS 位
};

/**
 * @brief 公用 CAN 端口接口
 */
class CANPort
{
public:
    virtual ~CANPort() = default;

    /**
     * @brief 启动接收:使能 FIFO 中断,之后收到的帧进队列并触发回调
     * @note 外设本身的初始化(时钟、引脚、过滤器)由 CubeMX 生成的代码负责,
     *       本接口只管「开始收」。没有接收能力的后端返回 Unsupported。
     * @return core::Status 状态
     */
    [[nodiscard]] virtual core::Status start() noexcept
    {
        return {core::StatusCode::Unsupported, core::Source::Pal};
    }

    /**
     * @brief 停止接收:关闭 FIFO 中断,不再进队列也不再触发回调
     * @note 默认不支持;支持 start() 的后端应当一并覆写。
     * @return core::Status 状态
     */
    [[nodiscard]] virtual core::Status stop() noexcept
    {
        return {core::StatusCode::Unsupported, core::Source::Pal};
    }

    /**
     * @brief 收到一帧时调用
     * @note in_isr 由后端现场判定,不硬编码;签名带 noexcept——
     *       异常穿过中断边界在裸机是 HardFault,没有兜底。
     * @note 回调与 receive() 队列是两条独立消费路径,使用者选其一,不要两边都取。
     *       回调只在中断收帧路径 fire;轮询 receive() 不触发回调。
     *       后端先入队再 fire,保证回调里调 receive() 能取到本帧;
     *       队列满时帧照旧丢弃并计入 dropped(),但回调仍然 fire——帧按引用传入,不丢数据。
     */
    using RXCallback = core::Callback<void(bool in_isr, const CANFrame &) noexcept>;
    /// 经典帧接收回调签名,语义见上方 RXCallback 的说明
    using FDRXCallback = core::Callback<void(bool in_isr, const CANFDFrame &) noexcept>;

    /**
     * @brief 绑定经典帧接收回调
     * @note 运行期改绑由后端保证安全:改绑与触发不会互相看到半份回调,
     *       旧回调可能仍在执行最后一次调用。
     *       没有异步数据源的后端不实现,回调不会被触发。
     * @note 回调在后端的临界区外触发,因此可能被更高优先级中断重入;
     *       目标必须是可重入的(同一帧不会被重复投递,但两次调用可以嵌套)。
     * @param callback 回调,空回调表示不通知
     */
    virtual void set_rx_callback(RXCallback callback) noexcept { (void)callback; }

    /**
     * @brief 绑定 FD 帧接收回调,没有 FD 能力的后端不实现
     * @param callback 回调,空回调表示不通知
     */
    virtual void set_fd_rx_callback(FDRXCallback callback) noexcept { (void)callback; }

    /**
     * @brief 绑定不带数据的事件钩子:错误、bus-off、error-passive 等错误事件
     * @note 发送完成还没有接中断源(需要新增 FDCAN_IT_TX_COMPLETE / CAN_IT_TX 并实现对应 HAL 回调),
     *       当前后端不会在发送完成时 fire。
     * @param hook 钩子,空钩子表示不通知
     */
    virtual void set_event_hook(core::EventHook hook) noexcept { (void)hook; }

    /**
     * @brief 发送经典 CAN 帧，等待邮箱为空直到超过规定时间
     * @param frame 要发送的经典 CAN 帧
     * @param timeout 超时时间
     * @return core::Status 发送状态
     */
    [[nodiscard]] virtual core::Status send(const CANFrame &frame, core::Duration timeout) noexcept = 0;

    /**
     * @brief 发送 CAN FD 帧，等待邮箱为空直到超过规定时间
     * @note 默认不支持 FD 帧，如果后端支持要自行覆写该函数。
     *       两个形参未命名,含义与经典帧版本一致:第一个是要发送的 FD 帧,第二个是超时时间。
     * @return core::Status 发送状态
     */
    [[nodiscard]] virtual core::Status send(const CANFDFrame &, core::Duration) noexcept
    {
        return {core::StatusCode::Unsupported, core::Source::Pal};
    }

    /**
     * @brief 取出一帧经典 CAN 帧
     * @return core::Result<CANFrame> 成功时带帧;暂时没有数据返回 NotReady
     */
    [[nodiscard]] virtual core::Result<CANFrame> receive() noexcept = 0;

    /**
     * @brief 取出一帧 CAN FD 帧
     * @note 默认不支持 FD 帧，后端支持时覆写
     * @return core::Result<CANFDFrame> 成功时带帧;不支持返回 Unsupported
     */
    [[nodiscard]] virtual core::Result<CANFDFrame> receive_fd() noexcept
    {
        return {core::StatusCode::Unsupported, core::Source::Pal};
    }

    /**
     * @brief 检查总线是否正常
     * @return true 总线正常
     * @return false 总线异常
     */
    [[nodiscard]] virtual bool is_bus_ok() const noexcept = 0;

    /**
     * @brief 获取已丢弃的帧数，默认返回 0，支持的后端需覆盖实现
     * @return std::uint32_t 丢弃的帧数
     */
    [[nodiscard]] virtual std::uint32_t dropped() const noexcept
    {
        return 0;
    }

    /**
     * @brief 获取错误事件数，默认返回 0，支持的后端需覆盖实现
     * @return std::uint32_t 错误事件数
     */
    [[nodiscard]] virtual std::uint32_t error_events() const noexcept
    {
        return 0;
    }
};
}    // namespace unimux::pal
