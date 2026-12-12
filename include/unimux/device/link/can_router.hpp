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
 * @file can_router.hpp
 * @brief 提供按 CAN ID 分发帧的路由表。
 * @date 2026-12-06
 * @details 注册在初始化阶段完成,运行期只做线性查找。经典帧与 FD 帧是两张独立的表,
 *          互不影响。支持掩码匹配,重叠时按注册顺序命中第一个。
 * @note 回调用收紧成 noexcept 的变体:handler 可能从 CAN 接收中断里被直接调用,
 *       异常穿过中断边界没有兜底,非 noexcept 目标在编译期就被 static_assert 拒掉。
 */
#pragma once
#include "unimux/core/callback.hpp"
#include "unimux/core/result.hpp"
#include "unimux/core/status.hpp"
#include "unimux/pal/ports/can.hpp"
#include <atomic>
#include <cstddef>
#include <cstdint>

namespace unimux::device
{
/**
 * @brief CAN 帧路由表
 */
class CANRouter
{
public:
    /// 经典帧的处理器,目标必须 noexcept
    using Handler = core::Callback<void(const pal::CANFrame &) noexcept>;
    /// FD 帧的处理器,目标必须 noexcept
    using FDHandler = core::Callback<void(const pal::CANFDFrame &) noexcept>;

    static constexpr std::size_t MAX_ROUTES = 16U;      ///< 经典帧路由数上限
    static constexpr std::size_t MAX_FD_ROUTES = 8U;    ///< FD 帧路由数上限

    /// 构造空路由表
    CANRouter() noexcept = default;

    /// 不可拷贝:内部持有处理器回调
    CANRouter(const CANRouter &) = delete;
    CANRouter &operator=(const CANRouter &) = delete;

    /**
     * @brief 注册一条精确匹配的经典帧路由
     * @param id 帧标识
     * @param handler 处理器
     * @return 成功返回 Ok;空回调或非法 ID 返回 InvalidArgument;
     *         ID 已注册返回 Busy;表满返回 Overflow
     */
    [[nodiscard]] core::Status add(pal::CANId id, Handler handler) noexcept;

    /**
     * @brief 注册一条掩码匹配的经典帧路由
     * @param id 帧标识
     * @param mask 掩码,为 1 的位参与比较
     * @param handler 处理器
     * @return 成功返回 Ok;空回调或非法 ID 返回 InvalidArgument;
     *         ID 已注册返回 Busy;表满返回 Overflow
     * @note 重叠时按注册顺序分发给第一个匹配项。
     */
    [[nodiscard]] core::Status add_masked(pal::CANId id, std::uint32_t mask, Handler handler) noexcept;

    /**
     * @brief 分发一帧经典帧
     * @param frame 收到的帧
     * @return true 表示命中路由
     * @note 没有匹配路由时计入 dropped。返回值是业务语义,不是错误。
     */
    bool dispatch(const pal::CANFrame &frame) noexcept;

    /**
     * @brief 从端口取帧并分发
     * @param can CAN 端口
     * @param budget 本次最多消费的帧数
     * @return 成功时带已消费帧数;队列空(NotReady)视为正常收工;
     *         其他状态码说明后端异常,原样向上传
     */
    [[nodiscard]] core::Result<std::size_t> poll(pal::CANPort &can,
                                                 std::size_t budget = MAX_ROUTES) noexcept;

    /**
     * @brief 注册一条精确匹配的 FD 帧路由
     * @param id 帧标识
     * @param handler 处理器
     * @return 成功返回 Ok;空回调或非法 ID 返回 InvalidArgument;
     *         ID 已注册返回 Busy;表满返回 Overflow
     */
    [[nodiscard]] core::Status add_fd(pal::CANId id, FDHandler handler) noexcept;

    /**
     * @brief 注册一条掩码匹配的 FD 帧路由
     * @param id 帧标识
     * @param mask 掩码,为 1 的位参与比较
     * @param handler 处理器
     * @return 成功返回 Ok;空回调或非法 ID 返回 InvalidArgument;
     *         ID 已注册返回 Busy;表满返回 Overflow
     */
    [[nodiscard]] core::Status add_masked_fd(pal::CANId id, std::uint32_t mask,
                                             FDHandler handler) noexcept;

    /**
     * @brief 分发一帧 FD 帧
     * @param frame 收到的帧
     * @return true 表示命中路由
     * @note 没有匹配路由时计入 fd_dropped。
     */
    bool dispatch(const pal::CANFDFrame &frame) noexcept;

    /**
     * @brief 从端口取 FD 帧并分发
     * @param can CAN 端口
     * @param budget 本次最多消费的帧数
     * @return 语义同 poll
     */
    [[nodiscard]] core::Result<std::size_t> poll_fd(pal::CANPort &can,
                                                    std::size_t budget = MAX_FD_ROUTES) noexcept;

    /**
     * @brief 已注册的经典帧路由数
     * @return 路由数
     */
    [[nodiscard]] std::size_t count() const noexcept;

    /**
     * @brief 累计未命中路由的经典帧数
     * @return 帧数
     */
    [[nodiscard]] std::uint32_t dropped() const noexcept;

    /**
     * @brief 已注册的 FD 帧路由数
     * @return 路由数
     */
    [[nodiscard]] std::size_t fd_count() const noexcept;

    /**
     * @brief 累计未命中路由的 FD 帧数
     * @return 帧数
     */
    [[nodiscard]] std::uint32_t fd_dropped() const noexcept;

private:
    /**
     * @brief 一条经典帧路由
     */
    struct Route
    {
        pal::CANId id{};         ///< 帧标识
        std::uint32_t mask{0U};    ///< 掩码,为 1 的位参与比较
        Handler handler{};       ///< 处理器
    };

    /**
     * @brief 一条 FD 帧路由
     */
    struct FDRoute
    {
        pal::CANId id{};         ///< 帧标识
        std::uint32_t mask{0U};    ///< 掩码,为 1 的位参与比较
        FDHandler handler{};     ///< 处理器
    };

    Route routes_[MAX_ROUTES]{};          ///< 经典帧路由表
    FDRoute fd_routes_[MAX_FD_ROUTES]{};  ///< FD 帧路由表
    std::size_t count_{0U};               ///< 已注册经典路由数
    std::size_t fd_count_{0U};            ///< 已注册 FD 路由数
    std::atomic<std::uint32_t> dropped_{0U};           ///< 未命中的经典帧数
    std::atomic<std::uint32_t> fd_dropped_{0U};        ///< 未命中的 FD 帧数
};
}    // namespace unimux::device
