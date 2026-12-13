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
 * @brief unimux 库文件:device/link/can_router.cpp
================================================================================
 */
#include "unimux/device/link/can_router.hpp"

namespace unimux::device
{
core::Status CANRouter::add(pal::CANId id, Handler handler) noexcept
{
    return add_masked(id, id.is_extended ? pal::CANId::extended_max : pal::CANId::standard_max,
                      handler);
}

core::Status CANRouter::add_masked(pal::CANId id, std::uint32_t mask, Handler handler) noexcept
{
    const auto max_mask = id.is_extended ? pal::CANId::extended_max : pal::CANId::standard_max;
    if (!handler.is_valid() || !id.is_valid() || mask > max_mask)
    {
        return {core::StatusCode::InvalidArgument, core::Source::Device};
    }
    if (count_ >= MAX_ROUTES)
    {
        return {core::StatusCode::Overflow, core::Source::Device};
    }

    id.value &= mask;
    for (std::size_t index = 0U; index < count_; ++index)
    {
        if (routes_[index].id == id && routes_[index].mask == mask)
        {
            return {core::StatusCode::Busy, core::Source::Device};    // 该 ID 已注册
        }
    }

    routes_[count_] = Route{id, mask, handler};
    ++count_;
    return core::Ok;
}

core::Status CANRouter::add_device(
    pal::CANId id,
    void *context,
    DeviceFeed feed) noexcept
{
    const auto max_mask = id.is_extended ? pal::CANId::extended_max : pal::CANId::standard_max;
    if (context == nullptr || feed == nullptr || !id.is_valid())
    {
        return {core::StatusCode::InvalidArgument, core::Source::Device};
    }
    if (count_ >= MAX_ROUTES)
    {
        return {core::StatusCode::Overflow, core::Source::Device};
    }

    for (std::size_t index = 0U; index < count_; ++index)
    {
        if (routes_[index].id == id && routes_[index].mask == max_mask)
        {
            return {core::StatusCode::Busy, core::Source::Device};
        }
    }

    Route &route = routes_[count_++];
    route.id = id;
    route.mask = max_mask;
    route.device_context = context;
    route.device_feed = feed;
    return core::Ok;
}

bool CANRouter::dispatch(const pal::CANFrame &frame) noexcept
{
    for (std::size_t index = 0U; index < count_; ++index)
    {
        const auto &route = routes_[index];
        if (route.id.is_extended == frame.id.is_extended &&
            route.id.value == (frame.id.value & route.mask))
        {
            const Route &route = routes_[index];
            if (route.device_feed != nullptr)
            {
                route.device_feed(route.device_context, frame, time_source_());
            }
            else
            {
                route.handler(frame);
            }
            return true;
        }
    }

    dropped_.fetch_add(1U, std::memory_order_relaxed);
    return false;
}

core::Result<std::size_t> CANRouter::poll(pal::CANPort &can, std::size_t budget) noexcept
{
    std::size_t handled = 0U;
    while (handled < budget)
    {
        const core::Result<pal::CANFrame> frame = can.receive();
        if (!frame.is_ok())
        {
            // 队列空是正常的收工条件;Unsupported(如远程帧)跳过继续排空,其余后端错误向上传
            if (frame.status().code == core::StatusCode::NotReady)
            {
                return handled;
            }
            if (frame.status().code == core::StatusCode::Unsupported)
            {
                dropped_.fetch_add(1U, std::memory_order_relaxed);
                ++handled;
                continue;
            }
            return frame.status();
        }
        dispatch(frame.value());
        ++handled;
    }
    return handled;
}

std::size_t CANRouter::count() const noexcept
{
    return count_;
}

std::uint32_t CANRouter::dropped() const noexcept
{
    return dropped_.load(std::memory_order_relaxed);
}

core::Status CANRouter::add_fd(pal::CANId id, FDHandler handler) noexcept
{
    return add_masked_fd(id, id.is_extended ? pal::CANId::extended_max : pal::CANId::standard_max,
                         handler);
}

core::Status CANRouter::add_masked_fd(pal::CANId id, std::uint32_t mask, FDHandler handler) noexcept
{
    const auto max_mask = id.is_extended ? pal::CANId::extended_max : pal::CANId::standard_max;
    if (!handler.is_valid() || !id.is_valid() || mask > max_mask)
    {
        return {core::StatusCode::InvalidArgument, core::Source::Device};
    }
    if (fd_count_ >= MAX_FD_ROUTES)
    {
        return {core::StatusCode::Overflow, core::Source::Device};
    }

    id.value &= mask;
    for (std::size_t index = 0U; index < fd_count_; ++index)
    {
        if (fd_routes_[index].id == id && fd_routes_[index].mask == mask)
        {
            return {core::StatusCode::Busy, core::Source::Device};    // 该 ID 已注册
        }
    }

    fd_routes_[fd_count_] = FDRoute{id, mask, handler};
    ++fd_count_;
    return core::Ok;
}

bool CANRouter::dispatch(const pal::CANFDFrame &frame) noexcept
{
    for (std::size_t index = 0U; index < fd_count_; ++index)
    {
        const auto &route = fd_routes_[index];
        if (route.id.is_extended == frame.id.is_extended &&
            route.id.value == (frame.id.value & route.mask))
        {
            fd_routes_[index].handler(frame);
            return true;
        }
    }

    fd_dropped_.fetch_add(1U, std::memory_order_relaxed);
    return false;
}

core::Result<std::size_t> CANRouter::poll_fd(pal::CANPort &can, std::size_t budget) noexcept
{
    std::size_t handled = 0U;
    while (handled < budget)
    {
        const core::Result<pal::CANFDFrame> frame = can.receive_fd();
        if (!frame.is_ok())
        {
            if (frame.status().code == core::StatusCode::NotReady)
            {
                return handled;
            }
            return frame.status();
        }
        dispatch(frame.value());
        ++handled;
    }
    return handled;
}

std::size_t CANRouter::fd_count() const noexcept
{
    return fd_count_;
}

std::uint32_t CANRouter::fd_dropped() const noexcept
{
    return fd_dropped_.load(std::memory_order_relaxed);
}
}    // namespace unimux::device
