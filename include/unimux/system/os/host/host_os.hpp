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
 * @file host_os.hpp
 * @brief 主机 OS 后端的测试控制面:可注入时钟与阻塞观测。
 * @date 2026-12-06
 * @details os.hpp 的主机实现把时间与等待全部挂在这一层:时钟可注入,
 *          PeriodicTimer、Signal、Mutex、os_delay 都按注入的时钟到期。
 *          这样测试既不依赖真实时间,也不需要 sleep 之类的外部等待。
 */

/**
 * @namespace unimux::system::host
 * @brief 主机侧的 OS 后端测试控制面。
 * @note 任务跑在 std::thread 上:os.hpp 的 StaticTask 入口是 void(),没有让出点,
 *       单进程里跑多个任务只能靠线程。线程在 start() 时分离,存活性由本层跟踪,
 *       测试结束前调用 join_all()。
 * @note 契约外的动态 Task 不进本层的登记表:running_tasks() 与 join_all() 都不覆盖它,
 *       要等它退出请用 Task::join()。
 * @note block_count() 与 wait_for_blocked() 让测试不依赖真实时间:先记下标记,
 *       再等到下一次阻塞发生,然后才断言。
 */
#pragma once
#include "unimux/core/time.hpp"

#include <cstddef>
#include <cstdint>

namespace unimux::system::host
{
/**
 * @brief 切到手动时钟
 * @param start 手动时钟的起点
 * @note 切换后 now() 只由 advance() 推进。
 */
void use_manual_clock(core::TimePoint start) noexcept;

/// 切回真实时钟,这是默认状态
void use_real_clock() noexcept;

/**
 * @brief 推进手动时钟并唤醒所有等待者
 * @param duration 推进的时长
 * @note 真实时钟下不做事。
 */
void advance(core::Duration duration) noexcept;

/**
 * @brief 当前时钟读数
 * @return 时间点,语义与 unimux::system::now() 一致
 */
[[nodiscard]] core::TimePoint now() noexcept;

/**
 * @brief 累计进入等待的次数
 * @return 次数,单调递增
 */
[[nodiscard]] std::uint64_t block_count() noexcept;

/**
 * @brief 等到阻塞次数达到给定值
 * @param target 目标次数
 */
void wait_for_blocked(std::uint64_t target) noexcept;

/**
 * @brief 等到所有已启动任务都阻塞在等待里或已结束
 * @note 推进时钟前后各调用一次,测试就能按节拍单步驱动整个运行时。
 */
void wait_until_idle() noexcept;

/**
 * @brief 已启动且尚未结束的任务数
 * @return 任务数
 */
[[nodiscard]] std::size_t running_tasks() noexcept;

/**
 * @brief 让下一次动态任务创建失败
 * @param enable true 表示下一次 task_backend::create() 返回 PlatformError
 * @note 只影响契约外的动态 Task,不影响 StaticTask。
 *       主机后端真实的线程创建失败会直接终止进程,没有可注入的失败路径。
 */
void fail_next_task_create(bool enable) noexcept;

/// 等所有已启动任务结束并清空登记表;任务入口必须能自行退出
void join_all() noexcept;
}    // namespace unimux::system::host
