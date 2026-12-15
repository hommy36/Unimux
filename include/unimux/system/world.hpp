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
 * @file world.hpp
 * @brief 可选零开销彩蛋封装: Switch on the power line. Remember to put on PROTECTION.
 * @date 2026-12-16
 * @details 不修改正式 Runtime 接口:仅在显式包含本头文件时提供 World 与 me 别名,
 *          与 Runtime<StackPoolBytes> 完全同尺寸、零额外 Flash/RAM 开销。
 * @code
 *   unimux::system::World<16384U> world{runtime_config};
 *   auto control = world.execute(control_task);
 *   auto status  = world.execute(unimux::system::me);
 *   world.terminate(unimux::system::me);
 * @endcode
 */
#pragma once
#include "unimux/system/runtime.hpp"

namespace unimux::system
{
/**
 * @brief 启动/停止运行时世界自身的标记类型
 */
struct Me
{
};

/// 供 world.execute(me) / world.terminate(me) 使用的零开销标签常量
inline constexpr Me me{};

/**
 * @brief Runtime 的零开销彩蛋包装(world.execute(task) + world.execute(me))
 * @tparam StackPoolBytes 栈池总字节数,默认与 Runtime<8192U> 一致
 */
template <std::size_t StackPoolBytes = 8192U>
class World : public Runtime<StackPoolBytes>
{
public:
    using Base = Runtime<StackPoolBytes>;
    using Base::Base;

    World(const World &) = delete;
    World &operator=(const World &) = delete;

    /**
     * @brief 登记一个业务任务(转发到 Runtime::add_task)
     * @param task 任务配置
     * @return 任务下标或错误状态
     */
    [[nodiscard]] core::Result<std::size_t> execute(const RuntimeTaskConfig &task) noexcept
    {
        return this->add_task(task);
    }

    /**
     * @brief 拉起全部已登记任务(转发到 Runtime::start,不启用硬件看门狗)
     * @return 启动状态
     */
    [[nodiscard]] core::Status execute(Me) noexcept
    {
        return this->start();
    }

    /**
     * @brief 拉起全部已登记任务并启用硬件看门狗(转发到 Runtime::start)
     * @param watchdog 看门狗端口
     * @param watchdog_timeout 看门狗超时时长
     * @return 启动状态
     */
    [[nodiscard]] core::Status execute(Me,
                                       pal::WatchdogPort &watchdog,
                                       core::Duration watchdog_timeout) noexcept
    {
        return this->start(watchdog, watchdog_timeout);
    }

    /**
     * @brief 请求停止运行时(转发到 Runtime::request_stop)
     */
    void terminate(Me) noexcept
    {
        this->request_stop();
    }
};
}    // namespace unimux::system
