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
 * @file task.hpp
 * @brief 动态任务:栈与控制块由后端从堆里分配。
 * @date 2026-12-08
 * @details 这是契约外的逃生舱。os.hpp 的 StaticTask 才是库内使用的路径:
 *          静态任务的内存上界在编译期与登记期就能算出来,动态任务不行。
 * @note 动态任务不进 WatchdogSupervisor 与 TaskMonitor:那两张表没有注销入口,
 *       已退出的条目会被判超期并让 update() 永不喂狗。卡死由调用方自己负责。
 * @note 用它的人自己承担堆预算、碎片与栈溢出的风险。
 */
#pragma once
#include "unimux/system/os/os.hpp"
#include "unimux/core/assert.hpp"
#include "unimux/core/status.hpp"
#include "unimux/core/time.hpp"

#include <atomic>
#include <cstdint>

namespace unimux::system
{
namespace task_backend
{
/**
 * @brief 创建动态任务
 * @param handle 输出后端句柄,失败时保持不变
 * @param context 任务上下文,必须是 Task *
 * @param name 任务名,生命周期需覆盖任务
 * @param stack_bytes 栈字节数
 * @param priority 优先级,数值越大越紧急
 * @return Ok;堆不足返回 PlatformError;栈深度超出后端深度类型返回 OutOfRange
 * @note 后端负责在 context->trampoline() 返回之后删除任务自身,并且此后不再触碰 context。
 */
[[nodiscard]] core::Status create(void **handle, void *context, const char *name,
                                  std::uint32_t stack_bytes, std::uint32_t priority) noexcept;
}    // namespace task_backend

/**
 * @brief 动态任务:栈与控制块由后端从堆里分配
 * @note 生命周期:start() 之后必须 join() 成功才能析构或重新 start()。
 *       入口仍在跑时析构会触发断言,但入口刚返回、后端还没收尾时断言拦不住,
 *       所以析构前必须 join()。
 * @note 入口仍是 TaskFunction(core::Callback<>):零堆,捕获上限 2 * sizeof(void *)。
 */
class Task
{
public:
    Task() noexcept = default;
    ~Task() noexcept;

    Task(const Task &) = delete;
    Task &operator=(const Task &) = delete;

    /**
     * @brief 启动任务
     * @param name 任务名,生命周期需覆盖任务
     * @param function 任务入口
     * @param stack_bytes 栈字节数,必须大于 0
     * @param priority 优先级,数值越大越紧急,不得超过 max_task_priority()
     * @return 入口仍在跑返回 Busy;名字、入口或栈长非法返回 InvalidArgument;
     *         优先级越界返回 OutOfRange;后端分配失败返回 PlatformError
     */
    [[nodiscard]] core::Status start(const char *name, TaskFunction function,
                                     std::uint32_t stack_bytes, std::uint32_t priority) noexcept;

    /// 请求入口退出:置标志并唤醒 wait_stop();入口自己决定何时返回
    void request_stop() noexcept;

    /// 是否请求过停止
    [[nodiscard]] bool stop_requested() const noexcept;

    /**
     * @brief 等到请求停止或超时
     * @param timeout 等待时长
     * @return true 表示已请求停止;false 表示超时
     * @note 入口用它代替自己轮询,任务上下文里要能拿到本对象。
     */
    [[nodiscard]] bool wait_stop(core::Duration timeout) noexcept;

    /**
     * @brief 等入口返回
     * @param timeout 等待时长
     * @return 未启动过返回 InvalidArgument;等到了入口返回 Ok;超时返回 Timeout
     * @note 由对象持有者调用:入口自身要退出请用 wait_stop(),不能在自己的入口里 join() 自己。
     * @note Ok 保证后端已经不再触碰本对象,此时才可以析构或重新 start()。
     */
    [[nodiscard]] core::Status join(core::Duration timeout) noexcept;

    /// 入口是否还在跑
    [[nodiscard]] bool is_running() const noexcept;

    /**
     * @brief 后端专用:跑入口,返回后置完成标志并唤醒 join()
     * @note 后端在它返回之后删除任务自身,此后不得再触碰本对象。
     */
    void trampoline() noexcept;

private:
    const char *name_{nullptr};                  ///< 任务名
    TaskFunction function_{};                    ///< 任务入口
    std::uint32_t stack_bytes_{0U};              ///< 栈字节数
    std::uint32_t priority_{0U};                 ///< 优先级
    void *handle_{nullptr};                      ///< 后端句柄,当前不用于删除
    std::atomic<bool> started_{false};           ///< 是否启动过
    std::atomic<bool> running_{false};           ///< 入口是否还在跑
    std::atomic<bool> stop_requested_{false};    ///< 是否请求过停止
    std::atomic<bool> joined_{false};            ///< join() 是否已经等到入口返回
    Signal stop_signal_{};                       ///< 唤醒等停止的入口
    Signal done_signal_{};                       ///< 唤醒 join()
};

inline Task::~Task() noexcept
{
    UNIMUX_ASSERT(!running_.load());
}

inline core::Status Task::start(const char *name, TaskFunction function,
                                std::uint32_t stack_bytes, std::uint32_t priority) noexcept
{
    // 上一次启动尚未 join() 之前禁止再次启动,避免旧线程的 done_signal_.notify() 误唤醒新任务
    if (running_.load() || (started_.load() && !joined_.load()))
    {
        return {core::StatusCode::Busy, core::Source::System};
    }
    if (name == nullptr || !function.is_valid() || stack_bytes == 0U)
    {
        return {core::StatusCode::InvalidArgument, core::Source::System};
    }
    if (priority > max_task_priority())
    {
        return {core::StatusCode::OutOfRange, core::Source::System};
    }

    const bool prev_joined = joined_.load();
    name_ = name;
    function_ = function;
    stack_bytes_ = stack_bytes;
    priority_ = priority;
    stop_requested_.store(false);
    joined_.store(false);
    stop_signal_.clear();
    done_signal_.clear();
    running_.store(true);

    void *handle = nullptr;
    const core::Status status = task_backend::create(&handle, this, name_, stack_bytes_, priority_);
    if (!status.is_ok())
    {
        running_.store(false);
        joined_.store(prev_joined);
        return status;
    }
    handle_ = handle;
    started_.store(true);
    return core::Ok;
}

inline void Task::request_stop() noexcept
{
    stop_requested_.store(true);
    stop_signal_.notify();
}

inline bool Task::stop_requested() const noexcept
{
    return stop_requested_.load();
}

inline bool Task::wait_stop(core::Duration timeout) noexcept
{
    if (stop_requested_.load())
    {
        return true;
    }
    (void)stop_signal_.wait(timeout);
    return stop_requested_.load();
}

inline core::Status Task::join(core::Duration timeout) noexcept
{
    if (!started_.load())
    {
        return {core::StatusCode::InvalidArgument, core::Source::System};
    }
    if (joined_.load())
    {
        return core::Ok;
    }
    // 必须真的等到完成通知:trampoline() 里 running_ 先清零再 notify(),
    // 只看 running_ 会在后端线程还没跑完 notify() 时就放行析构。
    // 主机后端靠 g_mutex 保证被唤醒时 notify() 已经收尾;
    // FreeRTOS 侧依赖 xQueueGenericSend 在让出 CPU 之前完成队列更新,
    // 队列实现不在本仓库里,这一条只能板上确认。
    if (!done_signal_.wait(timeout))
    {
        return {core::StatusCode::Timeout, core::Source::System};
    }
    joined_.store(true);
    return core::Ok;
}

inline bool Task::is_running() const noexcept
{
    return running_.load();
}

inline void Task::trampoline() noexcept
{
    function_();
    running_.store(false);
    done_signal_.notify();
}
}    // namespace unimux::system
