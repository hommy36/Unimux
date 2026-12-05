#include "Comm/can_router.hpp"

namespace unimux::device
{
core::Status CanRouter::add(pal::CanId id, Handler handler) noexcept
{
    return add_masked(id, id.is_extended ? pal::CanId::extended_max : pal::CanId::standard_max,
                      handler);
}

core::Status CanRouter::add_masked(pal::CanId id, std::uint32_t mask, Handler handler) noexcept
{
    const auto max_mask = id.is_extended ? pal::CanId::extended_max : pal::CanId::standard_max;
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

bool CanRouter::dispatch(const pal::CanFrame &frame) noexcept
{
    for (std::size_t index = 0U; index < count_; ++index)
    {
        const auto &route = routes_[index];
        if (route.id.is_extended == frame.id.is_extended &&
            route.id.value == (frame.id.value & route.mask))
        {
            routes_[index].handler(frame);
            return true;
        }
    }

    ++dropped_;
    return false;
}

core::Result<std::size_t> CanRouter::poll(pal::CanPort &can, std::size_t budget) noexcept
{
    std::size_t handled = 0U;
    while (handled < budget)
    {
        const core::Result<pal::CanFrame> frame = can.receive();
        if (!frame.is_ok())
        {
            // 队列空是正常的收工条件;其他状态码说明后端出了问题,原样向上传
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

std::size_t CanRouter::count() const noexcept
{
    return count_;
}

std::uint32_t CanRouter::dropped() const noexcept
{
    return dropped_;
}

core::Status CanRouter::add_fd(pal::CanId id, FdHandler handler) noexcept
{
    return add_masked_fd(id, id.is_extended ? pal::CanId::extended_max : pal::CanId::standard_max,
                         handler);
}

core::Status CanRouter::add_masked_fd(pal::CanId id, std::uint32_t mask, FdHandler handler) noexcept
{
    const auto max_mask = id.is_extended ? pal::CanId::extended_max : pal::CanId::standard_max;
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

    fd_routes_[fd_count_] = FdRoute{id, mask, handler};
    ++fd_count_;
    return core::Ok;
}

bool CanRouter::dispatch(const pal::CanFdFrame &frame) noexcept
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

    ++fd_dropped_;
    return false;
}

core::Result<std::size_t> CanRouter::poll_fd(pal::CanPort &can, std::size_t budget) noexcept
{
    std::size_t handled = 0U;
    while (handled < budget)
    {
        const core::Result<pal::CanFdFrame> frame = can.receive_fd();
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

std::size_t CanRouter::fd_count() const noexcept
{
    return fd_count_;
}

std::uint32_t CanRouter::fd_dropped() const noexcept
{
    return fd_dropped_;
}
}    // namespace unimux::device
