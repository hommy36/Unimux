#include "Comm/can_router.hpp"

namespace unimux::device
{
bool CanRouter::add(csp::CanId id, Handler handler) noexcept
{
    return add_masked(id, id.is_extended ? csp::CanId::extended_max : csp::CanId::standard_max,
                      handler);
}

bool CanRouter::add_masked(csp::CanId id, std::uint32_t mask, Handler handler) noexcept
{
    const auto max_mask = id.is_extended ? csp::CanId::extended_max : csp::CanId::standard_max;
    if (!handler.is_valid() || count_ >= MAX_ROUTES || !id.is_valid() || mask > max_mask)
    {
        return false;
    }

    id.value &= mask;
    for (std::size_t index = 0U; index < count_; ++index)
    {
        if (routes_[index].id == id && routes_[index].mask == mask)
        {
            return false;
        }
    }

    routes_[count_] = Route{id, mask, handler};
    ++count_;
    return true;
}

bool CanRouter::dispatch(const csp::CanFrame &frame) noexcept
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

std::size_t CanRouter::poll(csp::CanPort &can, std::size_t budget) noexcept
{
    std::size_t handled = 0U;
    csp::CanFrame frame{};
    while (handled < budget && can.receive(frame))
    {
        dispatch(frame);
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

bool CanRouter::add_fd(csp::CanId id, FdHandler handler) noexcept
{
    return add_masked_fd(id, id.is_extended ? csp::CanId::extended_max : csp::CanId::standard_max,
                         handler);
}

bool CanRouter::add_masked_fd(csp::CanId id, std::uint32_t mask, FdHandler handler) noexcept
{
    const auto max_mask = id.is_extended ? csp::CanId::extended_max : csp::CanId::standard_max;
    if (!handler.is_valid() || fd_count_ >= MAX_FD_ROUTES || !id.is_valid() || mask > max_mask)
    {
        return false;
    }

    id.value &= mask;
    for (std::size_t index = 0U; index < fd_count_; ++index)
    {
        if (fd_routes_[index].id == id && fd_routes_[index].mask == mask)
        {
            return false;
        }
    }

    fd_routes_[fd_count_] = FdRoute{id, mask, handler};
    ++fd_count_;
    return true;
}

bool CanRouter::dispatch(const csp::CanFdFrame &frame) noexcept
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

std::size_t CanRouter::poll_fd(csp::CanPort &can, std::size_t budget) noexcept
{
    std::size_t handled = 0U;
    csp::CanFdFrame frame{};
    while (handled < budget && can.receive(frame))
    {
        dispatch(frame);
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
