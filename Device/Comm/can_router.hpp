#pragma once
#include "callback.hpp"
#include "Ports/can.hpp"
#include <cstddef>
#include <cstdint>

namespace unimux::device
{
// 按标准帧或扩展帧 ID 分发 CAN 帧。注册在初始化阶段完成,运行期只做线性查找。
class CanRouter
{
public:
    using Handler = core::Callback<void(const csp::CanFrame &)>;
    using FdHandler = core::Callback<void(const csp::CanFdFrame &)>;

    static constexpr std::size_t MAX_ROUTES = 16U;
    static constexpr std::size_t MAX_FD_ROUTES = 8U;

    CanRouter() noexcept = default;

    CanRouter(const CanRouter &) = delete;
    CanRouter &operator=(const CanRouter &) = delete;

    // ID 已注册或路由表已满时返回 false。
    bool add(csp::CanId id, Handler handler) noexcept;

    // 掩码为 1 的位参与比较。重叠时按注册顺序分发给第一个匹配项。
    bool add_masked(csp::CanId id, std::uint32_t mask, Handler handler) noexcept;

    // 分发一帧。没有匹配路由时计入 dropped。
    bool dispatch(const csp::CanFrame &frame) noexcept;

    // 每次最多消费 budget 帧，返回已消费帧数。
    std::size_t poll(csp::CanPort &can, std::size_t budget = MAX_ROUTES) noexcept;

    // FD 路由。与经典路由是两张独立的表,互不影响。
    bool add_fd(csp::CanId id, FdHandler handler) noexcept;
    bool add_masked_fd(csp::CanId id, std::uint32_t mask, FdHandler handler) noexcept;

    // 分发一帧 FD。没有匹配路由时计入 fd_dropped。
    bool dispatch(const csp::CanFdFrame &frame) noexcept;

    // 每次最多消费 budget 帧 FD，返回已消费帧数。
    std::size_t poll_fd(csp::CanPort &can, std::size_t budget = MAX_FD_ROUTES) noexcept;

    [[nodiscard]] std::size_t count() const noexcept;
    [[nodiscard]] std::uint32_t dropped() const noexcept;
    [[nodiscard]] std::size_t fd_count() const noexcept;
    [[nodiscard]] std::uint32_t fd_dropped() const noexcept;

private:
    struct Route
    {
        csp::CanId id{};
        std::uint32_t mask{0U};
        Handler handler{};
    };

    struct FdRoute
    {
        csp::CanId id{};
        std::uint32_t mask{0U};
        FdHandler handler{};
    };

    Route routes_[MAX_ROUTES]{};
    FdRoute fd_routes_[MAX_FD_ROUTES]{};
    std::size_t count_{0U};
    std::size_t fd_count_{0U};
    std::uint32_t dropped_{0U};
    std::uint32_t fd_dropped_{0U};
};
}    // namespace unimux::device
