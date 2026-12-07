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
 * @file event_hook.hpp
 * @brief 平台无关的事件唤醒原语:EventHook 与裸机用的 EventFlag。
 * @date 2026-12-06
 * @note 纯函数指针 + 上下文指针,零分配、无虚表,可以在中断里 fire。
 * @note Core 不关心谁来唤醒、怎么唤醒;唤醒能力由 System(Signal)或板级装配提供。
 */
#pragma once
#include <atomic>
#include <type_traits>

namespace unimux::core
{
/**
 * @brief 事件唤醒钩子：保存“事件已发生”时要调用的回调。
 * @details 后端在收到数据、发送完成或出错时调用 fire()。绑定的目标通常是 EventFlag、
 *          RTOS 信号量或队列的唤醒函数；EventHook 只负责把 context 和 in_isr 原样传过去。
 *          只有函数指针和上下文指针，零分配、无虚表，可以在中断里调用。
 * @note in_isr 必须由后端现场判定(平台的中断上下文判定函数),不许硬编码 true / false。
 *       硬编码会在将来把 fire 点挪到任务上下文时静默传错。
 */
class EventHook
{
public:
    using Function = void (*)(void *context, bool in_isr) noexcept;   ///< 钩子目标函数类型，首参固定 void *context

    constexpr EventHook() noexcept = default;

    /**
     * @brief 绑一根钩子
     * @note 目标必须自身声明 noexcept:非 noexcept 的函数指针能隐式转成 noexcept 函数指针,
     *       类型拦不住,所以这里用 static_assert 显式拒绝。
     * @param function 目标函数指针,必须自身声明 noexcept
     * @param context 上下文指针
     */
    template <class F>
    constexpr EventHook(F function, void *context) noexcept
        : function_{function}, context_{context}
    {
        static_assert(std::is_same_v<F, std::nullptr_t> || std::is_nothrow_invocable_v<F &, void *, bool>,
                      "事件钩子的目标必须声明 noexcept");
    }

    /**
     * @brief 是否已绑定钩子
     * @return true 已绑定 false 未绑定
     */
    [[nodiscard]] constexpr bool is_bound() const noexcept
    {
        return function_ != nullptr;
    }
    /**
     * @brief 允许钩子以 bool 类型操作，判断是否已绑定
     * @return true 已绑定 false 未绑定
     */
    constexpr explicit operator bool() const noexcept
    {
        return is_bound();
    }

    /**
     * @brief 触发事件
     * @details 实际调用是 function_(context_, in_isr)。空钩子直接返回，不产生任何动作。
     *          这是同步调用，会在当前上下文立即执行目标；目标应短小，不能阻塞。
     * @param in_isr 当前是否处于中断上下文,由后端现场判定
     */
    void fire(bool in_isr) const noexcept
    {
        if (function_ != nullptr)
        {
            function_(context_, in_isr);
        }
    }

private:
    Function function_{nullptr};
    void *context_{nullptr};
};

/**
 * @brief 裸机适配器:一个原子标志 + 主循环检查。
 * @note 不上 RTOS 时唯一可用的唤醒形态。只保证「不漏」,不保证「及时」——
 *       主循环一步阻塞多久,接收延迟就是多久。
 * @note 静态分配,不做动态分配。
 */
class EventFlag
{
public:
    constexpr EventFlag() noexcept = default;

    EventFlag(const EventFlag &) = delete;
    EventFlag &operator=(const EventFlag &) = delete;

    /**
     * @brief 绑成 EventHook,供 Ports / 板级装配接线
     * @return EventHook 指向本对象的钩子
     */
    [[nodiscard]] EventHook hook() noexcept
    {
        return EventHook{&EventFlag::on_event, this};
    }

    /**
     * @brief 主循环取走并清标志
     * @return true 自上次调用以来有事件;false 没有
     */
    [[nodiscard]] bool take() noexcept
    {
        return pending_.exchange(false, std::memory_order_acq_rel);
    }

    /**
     * @brief 只读查询,不消费
     * @return true 有未处理的事件
     */
    [[nodiscard]] bool is_pending() const noexcept
    {
        return pending_.load(std::memory_order_acquire);
    }

    /**
     * @brief 清标志
     * @note 与 take() 的区别：clear() 不返回是否有事件，只把标志清掉
     */
    void clear() noexcept
    {
        pending_.store(false, std::memory_order_release);
    }

private:
    static void on_event(void *context, bool) noexcept
    {
        static_cast<EventFlag *>(context)->pending_.store(true, std::memory_order_release);
    }

    std::atomic<bool> pending_{false};
};
}    // namespace unimux::core
