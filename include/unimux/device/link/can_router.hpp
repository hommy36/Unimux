/**
================================================================================

          ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
          ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
          ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
          ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
          ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
           ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
last update: 2026-12-06
================================================================================
 * @brief unimux 库文件:include/unimux/device/link/can_router.hpp
================================================================================
 */
#pragma once
#include "unimux/core/callback.hpp"
#include "unimux/pal/ports/can.hpp"
#include "unimux/core/result.hpp"
#include "unimux/core/status.hpp"
#include <cstddef>
#include <cstdint>

namespace unimux::device
{
// 按标准帧或扩展帧 ID 分发 CAN 帧。注册在初始化阶段完成,运行期只做线性查找。
class CANRouter
{
public:
    // handler 可能从 CAN 接收中断里被 dispatch 直接调用,异常穿过中断边界没有兜底,
    // 所以收紧成 noexcept 变体:非 noexcept 目标在编译期就被 static_assert 拒掉。
    using Handler = core::Callback<void(const pal::CANFrame &) noexcept>;
    using FDHandler = core::Callback<void(const pal::CANFDFrame &) noexcept>;

    static constexpr std::size_t MAX_ROUTES = 16U;
    static constexpr std::size_t MAX_FD_ROUTES = 8U;

    CANRouter() noexcept = default;

    CANRouter(const CANRouter &) = delete;
    CANRouter &operator=(const CANRouter &) = delete;

    // 空回调或非法 ID/掩码返回 InvalidArgument,ID 已注册返回 Busy,表满返回 Overflow。
    [[nodiscard]] core::Status add(pal::CANId id, Handler handler) noexcept;

    // 掩码为 1 的位参与比较。重叠时按注册顺序分发给第一个匹配项。
    [[nodiscard]] core::Status add_masked(pal::CANId id, std::uint32_t mask, Handler handler) noexcept;

    // 分发一帧。没有匹配路由时计入 dropped。返回是否命中路由(业务语义,不是错误)。
    bool dispatch(const pal::CANFrame &frame) noexcept;

    // 每次最多消费 budget 帧。队列空(NotReady)视为正常收工并返回已消费帧数;
    // 其他状态码说明后端异常,原样向上传。
    [[nodiscard]] core::Result<std::size_t> poll(pal::CANPort &can,
                                                 std::size_t budget = MAX_ROUTES) noexcept;

    // FD 路由。与经典路由是两张独立的表,互不影响。
    [[nodiscard]] core::Status add_fd(pal::CANId id, FDHandler handler) noexcept;
    [[nodiscard]] core::Status add_masked_fd(pal::CANId id, std::uint32_t mask,
                                             FDHandler handler) noexcept;

    // 分发一帧 FD。没有匹配路由时计入 fd_dropped。
    bool dispatch(const pal::CANFDFrame &frame) noexcept;

    // 每次最多消费 budget 帧 FD,语义同 poll。
    [[nodiscard]] core::Result<std::size_t> poll_fd(pal::CANPort &can,
                                                    std::size_t budget = MAX_FD_ROUTES) noexcept;

    [[nodiscard]] std::size_t count() const noexcept;
    [[nodiscard]] std::uint32_t dropped() const noexcept;
    [[nodiscard]] std::size_t fd_count() const noexcept;
    [[nodiscard]] std::uint32_t fd_dropped() const noexcept;

private:
    struct Route
    {
        pal::CANId id{};
        std::uint32_t mask{0U};
        Handler handler{};
    };

    struct FDRoute
    {
        pal::CANId id{};
        std::uint32_t mask{0U};
        FDHandler handler{};
    };

    Route routes_[MAX_ROUTES]{};
    FDRoute fd_routes_[MAX_FD_ROUTES]{};
    std::size_t count_{0U};
    std::size_t fd_count_{0U};
    std::uint32_t dropped_{0U};
    std::uint32_t fd_dropped_{0U};
};
}    // namespace unimux::device
