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
 * @brief unimux 库文件:include/unimux/system/communication/snapshot.hpp
================================================================================
 */
#pragma once
#include <cstdint>
#include <type_traits>

namespace unimux::system
{
// Guard 的作用域必须覆盖写者和所有读者。单核任务/ISR 可用保存并恢复中断屏蔽的 Guard。
template <typename T, typename Guard>
class Snapshot
{
    static_assert(std::is_trivially_copyable_v<T>);
    static_assert(std::is_nothrow_default_constructible_v<Guard>);
    static_assert(std::is_nothrow_destructible_v<Guard>);

public:
    struct Reading
    {
        T value{};
        std::uint32_t version{0U};
    };

    Snapshot() noexcept = default;
    explicit Snapshot(const T &initial) noexcept
        : reading_{initial, 1U}
    {
    }

    Snapshot(const Snapshot &) = delete;
    Snapshot &operator=(const Snapshot &) = delete;

    void write(const T &value) noexcept
    {
        const Guard guard;
        reading_.value = value;
        ++reading_.version;
    }

    [[nodiscard]] Reading read() const noexcept
    {
        const Guard guard;
        return reading_;
    }

private:
    Reading reading_{};
};
}    // namespace unimux::system
