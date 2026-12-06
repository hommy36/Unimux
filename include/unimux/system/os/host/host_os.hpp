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
 * @brief unimux 库文件:include/unimux/system/os/host/host_os.hpp
================================================================================
 */
#pragma once
#include "unimux/core/time.hpp"

#include <cstddef>
#include <cstdint>

// 主机 OS 后端的测试控制面。unimux/system/os/os.hpp 的主机实现把时间与等待全部挂在这一层:
// 时钟可注入,等待类调用(PeriodicTimer / Signal / Mutex / delay)都按注入的时钟到期。
//
// 语义:
//   - 默认用真实时钟;use_manual_clock() 之后 now() 只由 advance() 推进。
//   - 任务跑在 std::thread 上:os.hpp 的 Task 入口是 void(),没有让出点,
//     单进程里跑多个任务只能靠线程。
//   - 线程在 start() 时分离,存活性由本层跟踪;测试结束前调用 join_all()。
//   - block_count() / wait_for_blocked() 让测试不依赖真实时间:
//     先记下标记,再等到下一次阻塞发生,然后才断言。
namespace unimux::system::host
{
// 切到手动时钟,从 start 开始计。
void use_manual_clock(core::TimePoint start) noexcept;

// 切回真实时钟(默认)。
void use_real_clock() noexcept;

// 手动时钟推进 duration 并唤醒所有等待者;真实时钟下不做事。
void advance(core::Duration duration) noexcept;

// 当前时钟读数,语义与 unimux::system::now() 一致。
[[nodiscard]] core::TimePoint now() noexcept;

// 累计进入等待的次数,单调递增。
[[nodiscard]] std::uint64_t block_count() noexcept;

// 等到 block_count() 至少达到 target。
void wait_for_blocked(std::uint64_t target) noexcept;

// 等到所有已启动任务都阻塞在等待里(或已结束):没有任务正在运行。
// 推进时钟前后各调用一次,测试就能按节拍单步驱动整个运行时。
void wait_until_idle() noexcept;

// 已启动且尚未结束的任务数。
[[nodiscard]] std::size_t running_tasks() noexcept;

// 等所有已启动任务结束并清空登记表。任务入口必须能自行退出。
void join_all() noexcept;
}    // namespace unimux::system::host
