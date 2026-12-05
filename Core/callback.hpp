/**
================================================================================

          ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
          ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
          ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
          ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
          ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
           ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
last update: 2026-12-05
================================================================================
 * @brief 提供统一的回调类型 Callback。
 * @note 类型为非拥有回调，仅有函数指针 + 上下文指针。不分配内存，不管理生命周期。
 * @note 是否能在中断里安全调用取决于目标函数本身，与本类型无关。
================================================================================
 */
#pragma once
#include <type_traits>

namespace unimux::core
{
namespace detail
{
/**
 * @brief 两种 Callback 共用的实现
 * @note 两个公开特化只差两点：函数指针类型带不带 noexcept、operator() 带不带 noexcept。
 *       其余（存储、判空、调用）完全一样，所以实现只写一份，公开特化只做转发。
 * @tparam R 回调函数返回值类型
 * @tparam Args 回调函数参数类型
 * @tparam Noexcept true 表示目标必须 noexcept，且 operator() 也 noexcept
 */
template <bool Noexcept, class R, class... Args>
class CallbackImpl
{
public:
    // 回调函数类型，第一个参数固定是 void *context
    using Function = std::conditional_t<Noexcept,
                                        R (*)(void *context, Args...) noexcept,
                                        R (*)(void *context, Args...)>;

    constexpr CallbackImpl() noexcept = default;
    /**
     * @brief 回调构造函数
     * @param function 目标函数指针
     * @param context 上下文指针
     */
    constexpr CallbackImpl(Function function, void *context) noexcept
        : function_{function},
          context_{context}
    {
    }
    /**
     * @brief 回调是否有效
     * @return true 有效
     * @return false 无效
     */
    [[nodiscard]] constexpr bool is_valid() const noexcept
    {
        return function_ != nullptr;
    }
    /**
     * @brief 允许回调以 bool 类型操作，判断回调是否有效
     * @return true 有效
     * @return false 无效
     */
    constexpr explicit operator bool() const noexcept
    {
        return is_valid();
    }

    /**
     * @brief 供调用时使用的回调函数封装，自动装填上下文指针与处理空回调的情况
     * @param args 回调函数参数
     * @return R 回调函数返回值，若回调无效则返回 R{}
     */
    R operator()(Args... args) const noexcept(Noexcept)
    {
        if (function_ != nullptr)
        {
            return function_(context_, args...);
        }
        if constexpr (!std::is_void_v<R>)
        {
            return R{};
        }
    }

private:
    Function function_{nullptr};    // 目标函数指针
    void *context_{nullptr};        // 上下文指针
};
}    // namespace detail

/**
 * @brief 回调类型
 * @tparam Signature 回调函数签名
 */
template <class Signature = void()>
class Callback;

/**
 * @brief 回调类型
 * @note 目标可以不是 noexcept。实现见 detail::CallbackImpl，这里只固定这一种取值。
 * @tparam R 回调函数返回值类型
 * @tparam Args 回调函数参数类型
 */
template <class R, class... Args>
class Callback<R(Args...)> : public detail::CallbackImpl<false, R, Args...>
{
public:
    // 回调函数类型，第一个参数固定是 void *context
    using Function = R (*)(void *context, Args...);

    constexpr Callback() noexcept = default;
    /**
     * @brief 回调构造函数
     * @param function 目标函数指针
     * @param context 上下文指针
     */
    constexpr Callback(Function function, void *context) noexcept
        : detail::CallbackImpl<false, R, Args...>(function, context)
    {
    }
};

/**
 * @brief 可能从中断触发的回调:目标函数必须 noexcept
 * @note 异常穿过中断边界在裸机是 HardFault,没有兜底;RTOS 下也会绕过错误钩子。
 * @note 函数指针带 noexcept 只保证「调用点视为不抛」——非 noexcept 的函数指针能隐式转换成
 *       noexcept 函数指针,类型本身拦不住。所以构造函数写成模板,靠 static_assert 显式拒绝:
 *       目标必须自身声明 noexcept(noexcept 函数指针与 noexcept 无捕获 lambda 都接受)。
 * @note 与普通特化共用 detail::CallbackImpl,这里只多两件事:Function 带 noexcept、
 *       构造函数带 static_assert。
 * @tparam R 回调函数返回值类型
 * @tparam Args 回调函数参数类型
 */
template <class R, class... Args>
class Callback<R(Args...) noexcept> : public detail::CallbackImpl<true, R, Args...>
{
public:
    using Function = R (*)(void *context, Args...) noexcept;

    constexpr Callback() noexcept = default;
    /**
     * @brief 回调构造函数
     * @param function 目标函数指针,必须自身声明 noexcept
     * @param context 上下文指针
     */
    template <class F>
    constexpr Callback(F function, void *context) noexcept
        : detail::CallbackImpl<true, R, Args...>(function, context)
    {
        static_assert(std::is_same_v<F, std::nullptr_t> || std::is_nothrow_invocable_v<F &, void *, Args...>,
                      "可能从中断触发的回调目标必须声明 noexcept");
    }
};
}    // namespace unimux::core
