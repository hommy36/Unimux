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
 * @file os.hpp
 * @brief 操作系统适配层的公共接口:时间、临界区、信号、互斥量、任务与周期等待。
 * @date 2026-12-06
 * @details 这里不出现任何 RTOS 类型,每类对象的内部存储由构建宏给出,
 *          后端实现只在自己的 .cpp 里接触 OS。
 * @note 所有后端必须一致遵守下列语义约定:
 *       超时与周期用 core::Duration 表示微秒,换算成 tick 一律向上取整;
 *       now() 返回 core::TimePoint,os_delay() 接受 core::Duration,与 Pal 和 System 共用同一时间基;
 *       now() 必须单调不回绕,后端只有 32 位计数时自行扩展成 64 位,1 kHz 下原始计数
 *       49.7 天回绕,扩展要求调用间隔小于一个回绕周期;
 *       tick 换算是后端私事;任务栈以字节计;优先级数值越大越紧急;
 *       全部静态分配,调用方保证对象活过使用期。
 */

/**
 * @namespace unimux::system
 * @brief 运行时服务:数据通道、故障汇总、参数仓库、OS 适配与采样调度。
 * @details 建立在 Core 与 Pal 之上,为 Module 和上层应用提供跨模块的基础设施。
 *          不直接接触芯片寄存器,也不承担控制律。
 */
#pragma once
#include "unimux/core/callback.hpp"
#include "unimux/core/event_hook.hpp"
#include "unimux/core/lockable.hpp"
#include "unimux/core/status.hpp"
#include "unimux/core/time.hpp"
#include <cstddef>
#include <cstdint>

#if !defined(UNIMUX_OS_SEM_STORAGE) || !defined(UNIMUX_OS_MUTEX_STORAGE) || \
    !defined(UNIMUX_OS_TASK_STORAGE)
#error "未配置 OS 后端存储尺寸:定义 UNIMUX_OS_SEM_STORAGE / MUTEX / TASK"
#endif

namespace unimux::system
{
using TaskFunction = core::Callback<>;    ///< 任务入口:无参数,以 void 形式返回

/**
 * @brief 当前时间
 * @return 单调递增的时间点,与 Pal 共用同一时间基
 */
[[nodiscard]] core::TimePoint now() noexcept;

/**
 * @brief 阻塞等待一段时间
 * @param duration 等待时长,为 0 时只让出 CPU
 */
void os_delay(core::Duration duration) noexcept;

/**
 * @brief 后端允许的最大任务优先级
 * @return 优先级上限,数值越大越紧急
 * @note 超出的优先级会被后端钳位,所以需要保证优先级关系的调用方必须先按这个上限校验。
 */
[[nodiscard]] std::uint32_t max_task_priority() noexcept;

/**
 * @brief 任务级临界区
 * @details 后端自行决定屏蔽范围,但必须能同时覆盖任务和普通中断对同一份数据的访问。
 *          构造进入,析构退出,用于串行化极短的临界段。
 */
class CriticalSection
{
public:
    /// 进入临界区
    CriticalSection() noexcept;
    /// 退出临界区
    ~CriticalSection() noexcept;

    /// 不可拷贝:临界区与作用域绑定
    CriticalSection(const CriticalSection &) = delete;
    CriticalSection &operator=(const CriticalSection &) = delete;
};

/**
 * @brief 二值信号,用于异步完成回调唤醒任务
 */
class Signal
{
public:
    /// 构造信号,初始为未通知状态
    Signal() noexcept;
    /// 析构信号
    ~Signal() noexcept;

    /// 不可拷贝:信号内部持有同步状态
    Signal(const Signal &) = delete;
    Signal &operator=(const Signal &) = delete;

    /// 从任务上下文发出通知
    void notify() noexcept;
    /// 从中断上下文发出通知
    void notify_from_isr() noexcept;

    /**
     * @brief 等待通知
     * @param timeout 等待时长,为 0 表示不等待
     * @return true 表示收到通知;false 表示超时
     */
    bool wait(core::Duration timeout) noexcept;

    /// 丢弃尚未消费的通知
    void clear() noexcept;

    /**
     * @brief 绑成 Core 的 EventHook,供 Ports 与板级装配接线
     * @return 指向本对象的钩子
     * @note 仅适用于带 RTOS 的后端,裸机请用 core::EventFlag。
     */
    [[nodiscard]] core::EventHook hook() noexcept
    {
        return core::EventHook{&Signal::on_event, this};
    }

private:
    /// 事件回调:按上下文分派到中断或任务版本
    /// @param context 指向本对象的指针
    /// @param in_isr 是否来自中断上下文
    static void on_event(void *context, bool in_isr) noexcept
    {
        auto *self = static_cast<Signal *>(context);
        if (in_isr)
        {
            self->notify_from_isr();
        }
        else
        {
            self->notify();
        }
    }

    alignas(std::max_align_t) std::byte storage_[UNIMUX_OS_SEM_STORAGE]{};    ///< 后端信号量存储
    void *handle_{nullptr};                                                  ///< 后端句柄
};

/**
 * @brief 非递归互斥量
 * @details 实现 core::Lockable,任务侧与板级装配都能用同一套 LockGuard 串行化。
 */
class Mutex : public core::Lockable
{
public:
    /// 构造未加锁的互斥量
    Mutex() noexcept;
    /// 析构互斥量
    ~Mutex() noexcept;

    /// 不可拷贝:互斥量内部持有同步状态
    Mutex(const Mutex &) = delete;
    Mutex &operator=(const Mutex &) = delete;

    /**
     * @brief 加锁
     * @param timeout 等待时长
     * @return true 表示加锁成功;false 表示超时
     */
    bool lock(core::Duration timeout) noexcept override;
    /// 解锁
    void unlock() noexcept override;

private:
    alignas(std::max_align_t) std::byte storage_[UNIMUX_OS_MUTEX_STORAGE]{};    ///< 后端互斥量存储
    void *handle_{nullptr};                                                    ///< 后端句柄
};

/**
 * @brief RAII 加锁
 * @note 构造失败时 is_locked() 为 false,析构只在持有锁时解锁。
 */
class Lock
{
public:
    /**
     * @brief 构造并尝试加锁
     * @param mutex 目标互斥量
     * @param timeout 等待时长
     */
    Lock(Mutex &mutex, core::Duration timeout) noexcept;
    /// 持有锁时解锁
    ~Lock() noexcept;

    /// 不可拷贝:一个 Lock 对应一次加锁
    Lock(const Lock &) = delete;
    Lock &operator=(const Lock &) = delete;

    /**
     * @brief 是否持有锁
     * @return true 表示加锁成功
     */
    [[nodiscard]] bool is_locked() const noexcept;

private:
    Mutex &mutex_;              ///< 目标互斥量
    bool is_locked_{false};     ///< 是否已持有锁
};

/**
 * @brief 静态分配任务
 * @note 栈和控制块的生命周期必须覆盖任务本身。
 */
class StaticTask
{
public:
    /**
     * @brief 构造任务,此时尚未启动
     * @param name 任务名,生命周期需覆盖任务
     * @param function 任务入口
     * @param stack 栈区起始地址
     * @param stack_bytes 栈字节数
     * @param priority 优先级,数值越大越紧急
     * @note 优先级上限由 max_task_priority() 给出。超出时后端钳位兜底,
     *       调用方应先按上限校验,不要依赖钳位。
     */
    StaticTask(const char *name, TaskFunction function,
         void *stack, std::uint32_t stack_bytes, std::uint32_t priority) noexcept;

    /// 不可拷贝:任务身份与后端句柄绑定
    StaticTask(const StaticTask &) = delete;
    StaticTask &operator=(const StaticTask &) = delete;

    /**
     * @brief 创建并暂停任务
     * @return 已创建返回 Busy;入口、栈或栈长非法返回 InvalidArgument;
     *         后端建任务失败返回 PlatformError
     * @note 成功后任务尚未执行,必须调用 resume() 放行或 cancel() 取消。
     */
    [[nodiscard]] core::Status prepare() noexcept;

    /**
     * @brief 放行已准备的任务
     * @note prepare() 成功后调用;后端不会在此步骤分配资源或失败。
     */
    void resume() noexcept;

    /**
     * @brief 取消尚未放行的任务
     * @note 仅用于回滚 prepare() 成功、resume() 尚未调用的任务。
     */
    void cancel() noexcept;

    /**
     * @brief 创建并启动任务
     * @return 已启动返回 Busy;入口、栈或栈长非法返回 InvalidArgument;
     *         后端建任务失败返回 PlatformError
     */
    [[nodiscard]] core::Status start() noexcept;

    /**
     * @brief 任务是否已启动
     * @return true 表示任务已创建,可能仍处于 prepare() 后的暂停状态
     */
    [[nodiscard]] bool is_started() const noexcept;

private:
    /// 后端任务入口:适配到 TaskFunction
    /// @param context 指向本对象的指针
    static void trampoline(void *context) noexcept;

    const char *name_;                          ///< 任务名
    TaskFunction function_;                     ///< 任务入口
    void *stack_;                               ///< 栈区起始地址
    std::uint32_t stack_bytes_;                 ///< 栈字节数
    std::uint32_t priority_;                    ///< 优先级
    alignas(std::max_align_t) std::byte storage_[UNIMUX_OS_TASK_STORAGE]{};    ///< 后端任务存储
    void *handle_{nullptr};                                                  ///< 后端句柄
    bool prepared_{false};                                                  ///< 任务是否已创建但尚未放行
};

/**
 * @brief 固定周期等待
 * @details 首次 wait 建立基准,之后按绝对节拍推进,不累积漂移。
 */
class PeriodicTimer
{
public:
    /**
     * @brief 用周期构造
     * @param period 周期时长
     */
    explicit PeriodicTimer(core::Duration period) noexcept;

    /**
     * @brief 改周期
     * @param period 新周期,下一拍生效
     */
    void set_period(core::Duration period) noexcept;

    /**
     * @brief 读取当前周期
     * @return 周期时长
     */
    [[nodiscard]] core::Duration period() const noexcept;

    /**
     * @brief 阻塞到下一个节拍
     * @note 周期为 0 时只让出 CPU。
     */
    void wait() noexcept;

private:
    std::int64_t period_ticks_;       ///< 周期对应的 tick 数或主机微秒数
    std::int64_t last_wake_{0};       ///< 上一次唤醒的节拍或主机绝对微秒数
    bool is_started_{false};          ///< 是否已建立基准
};
}    // namespace unimux::system
