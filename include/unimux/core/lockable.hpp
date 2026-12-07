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
 * @file lockable.hpp
 * @brief 平台无关的「可加锁对象」抽象与 RAII 加锁。
 * @date 2026-12-06
 * @note Core 不认识 RTOS,也不认识中断屏蔽:具体实现由 System::Mutex 或板级的临界区原语提供。
 * @note 框架不在驱动内部隐式加锁——隐式加锁会让中断里的调用卡死,而异步完成回调就运行在
 *       中断里。要串行化共享总线的调用方自己持一个 Lockable,用 LockGuard 包住事务。
 */
#pragma once
#include "unimux/core/time.hpp"

namespace unimux::core
{
/**
 * @brief 可加锁对象
 * @note 实现必须允许在任务上下文阻塞;中断上下文里的实现应当只做「已经空闲就拿到、
 *       否则立刻返回 false」,不要自旋。
 */
class Lockable
{
public:
    virtual ~Lockable() = default;

    /**
     * @brief 尝试加锁
     * @param timeout 最长等待时间,0 表示不等待、只尝试一次
     * @return true 已持有锁
     * @return false 超时或不可加锁
     */
    [[nodiscard]] virtual bool lock(Duration timeout) noexcept = 0;

    /**
     * @brief 解锁
     */
    virtual void unlock() noexcept = 0;
};

/**
 * @brief RAII 加锁:构造时尝试,析构时在持有成功的前提下解锁
 * @note 构造失败不抛也不断言,用 is_locked() 判断;失败时调用方自己决定重试还是放弃。
 */
class LockGuard
{
public:
    /**
     * @brief 尝试加锁，析构时在持有成功的前提下解锁
     * @note 构造失败不抛也不断言，用 is_locked() 判断
     * @param lockable 可加锁对象
     * @param timeout 最长等待时间，0 表示不等待、只尝试一次
     */
    LockGuard(Lockable &lockable, Duration timeout) noexcept
        : lockable_{&lockable},
          is_locked_{lockable.lock(timeout)}
    {
    }

    ~LockGuard() noexcept
    {
        if (is_locked_)
        {
            lockable_->unlock();
        }
    }

    LockGuard(const LockGuard &) = delete;
    LockGuard &operator=(const LockGuard &) = delete;

    /**
     * @brief 是否已持有锁
     * @return true 已持有锁 false 未持有
     */
    [[nodiscard]] bool is_locked() const noexcept
    {
        return is_locked_;
    }

private:
    Lockable *lockable_;
    bool is_locked_{false};
};
}    // namespace unimux::core
