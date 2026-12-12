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
 * @file callback.hpp
 * @brief 提供统一的回调类型 Callback。
 * @date 2026-12-06
 * @note 两种入口共用一个类型:
 *       - 函数指针入口 (函数指针, context):原样塞进内联负载,适合回调体本身是实质逻辑、
 *         需要跨 C 边界,或捕获状态超过内联负载的场景;
 *       - 可调用对象入口 (lambda / 函数对象 / 普通函数指针):在负载里就地构造一份副本,
 *         捕获上限在编译期检查,超出即编译失败,不做运行期降级。
 * @note 只接受平凡可复制、平凡可析构的目标:拷贝就是整块字节复制,reset 也不需要
 *       析构钩子,才能守住「零堆分配、无常驻钩子」的约束。
 * @note 是否能在中断里安全调用取决于目标函数本身,与本类型无关;ISR 用的 noexcept
 *       特化会在编译期拒绝可能抛出的目标。
 */
#pragma once
#include <cstddef>
#include <cstring>
#include <new>
#include <type_traits>
#include <utility>

namespace unimux::core
{
namespace detail
{
/**
 * @brief 两种 Callback 共用的实现
 * @note 两个公开特化只差两点:目标要不要 noexcept、operator() 要不要 noexcept。
 *       存储与分发完全一样,所以实现只写一份,公开特化只做转发。
 * @note 分发靠 invoke_ 一个函数指针:函数指针入口指向 invoke_plain,可调用对象入口指向
 *       invoke_stored<F>;空回调就是 invoke_ == nullptr。
 * @tparam Noexcept true 表示目标必须 noexcept,且 operator() 也 noexcept
 * @tparam InlineBytes 内联负载字节数
 * @tparam Signature 回调函数签名
 */
template <bool Noexcept, std::size_t InlineBytes, class Signature>
class CallbackImpl;

/**
 * @brief 两种 Callback 共用的实现，按函数签名特化
 * @tparam Noexcept true 表示目标必须 noexcept，且 operator() 也 noexcept
 * @tparam InlineBytes 内联负载字节数
 * @tparam R 回调函数返回值类型
 * @tparam Args 回调函数参数类型
 */
template <bool Noexcept, std::size_t InlineBytes, class R, class... Args>
class CallbackImpl<Noexcept, InlineBytes, R(Args...)>
{
public:
    /// 函数指针入口的函数类型，第一个参数固定是 void *context
    using Function = std::conditional_t<Noexcept,
                                        R (*)(void *context, Args...) noexcept,
                                        R (*)(void *context, Args...)>;

    static_assert(InlineBytes >= 2U * sizeof(void *), "内联负载至少要容纳函数指针与上下文指针");

    constexpr CallbackImpl() noexcept = default;

    /**
     * @brief 构造空回调
     * @note 形参未命名；用于让空回调可以直接用 nullptr 构造
     */
    constexpr CallbackImpl(std::nullptr_t) noexcept
    {
    }

    /**
     * @brief 函数指针入口:函数指针 + 上下文指针
     * @note function 为空时保持无效状态,与「没有回调」语义一致。
     * @param function 目标函数,首参固定 void *context
     * @param context 上下文指针
     */
    CallbackImpl(Function function, void *context) noexcept
    {
        if (function != nullptr)
        {
            const Plain plain{function, context};
            std::memcpy(payload_, &plain, sizeof(plain));
            invoke_ = &invoke_plain;
        }
    }

    /**
     * @brief 可调用对象入口:lambda、函数对象或普通函数指针
     * @note 目标按值存一份副本,捕获内容必须不超过内联负载、平凡可复制、平凡可析构,
     *       且能以 const 调用。noexcept 特化额外要求目标自身声明 noexcept。
     * @param callable 目标可调用对象
     */
    template <class F>
        requires (!std::is_base_of_v<CallbackImpl, std::decay_t<F>>
                  && !std::is_same_v<std::decay_t<F>, std::nullptr_t>)
    CallbackImpl(F &&callable) noexcept
    {
        using Decayed = std::decay_t<F>;

        static_assert(sizeof(Decayed) <= PAYLOAD_BYTES,
                      "捕获内容超过内联负载,请改用 (函数指针, context) 形式或加大 InlineBytes");
        static_assert(alignof(Decayed) <= PAYLOAD_ALIGN, "可调用对象的对齐超过内联负载");
        static_assert(std::is_trivially_copyable_v<Decayed>, "回调对象必须可平凡复制");
        static_assert(std::is_trivially_destructible_v<Decayed>, "回调对象必须可平凡析构");
        static_assert(std::is_invocable_r_v<R, const Decayed &, Args...>, "回调签名不匹配");
        static_assert(!Noexcept || std::is_nothrow_invocable_v<const Decayed &, Args...>,
                      "可能从中断触发的回调目标必须声明 noexcept");

        if constexpr (std::is_pointer_v<Decayed>)
        {
            if (callable == nullptr)
            {
                invoke_ = nullptr;
                return;
            }
        }

        ::new (static_cast<void *>(payload_)) Decayed(std::forward<F>(callable));
        invoke_ = &invoke_stored<Decayed>;
    }

    /**
     * @brief 回调是否有效
     * @return true 有效
     * @return false 无效
     */
    [[nodiscard]] constexpr bool is_valid() const noexcept
    {
        return invoke_ != nullptr;
    }

    /**
     * @brief 允许回调以 bool 类型操作,判断回调是否有效
     * @return true 有效
     * @return false 无效
     */
    constexpr explicit operator bool() const noexcept
    {
        return is_valid();
    }

    /**
     * @brief 解绑:之后调用退化为空回调
     * @note 不清零负载;目标要求平凡可析构,重新绑定时会覆盖。
     */
    constexpr void reset() noexcept
    {
        invoke_ = nullptr;
    }

    /**
     * @brief 供调用时使用的回调函数封装,自动处理空回调的情况
     * @param args 回调函数参数
     * @return R 回调函数返回值,若回调无效则返回 R{}
     */
    R operator()(Args... args) const noexcept(Noexcept)
    {
        if (invoke_ != nullptr)
        {
            return invoke_(payload_, std::forward<Args>(args)...);
        }
        if constexpr (!std::is_void_v<R>)
        {
            return R{};
        }
    }

private:
    // 函数指针入口的负载布局
    struct Plain
    {
        Function function{nullptr};
        void *context{nullptr};
    };

    static constexpr std::size_t PAYLOAD_BYTES =
        InlineBytes > sizeof(Plain) ? InlineBytes : sizeof(Plain);
    static constexpr std::size_t BASE_ALIGN = alignof(Plain) > 8U ? alignof(Plain) : 8U;
    static constexpr std::size_t PAYLOAD_ALIGN =
        BASE_ALIGN > alignof(void *) ? BASE_ALIGN : alignof(void *);

    using Invoke = std::conditional_t<Noexcept,
                                      R (*)(const std::byte *payload, Args... args) noexcept,
                                      R (*)(const std::byte *payload, Args... args)>;

    template <class F>
    static R invoke_stored(const std::byte *payload, Args... args) noexcept(Noexcept)
    {
        return (*std::launder(reinterpret_cast<const F *>(payload)))(std::forward<Args>(args)...);
    }

    static R invoke_plain(const std::byte *payload, Args... args) noexcept(Noexcept)
    {
        Plain plain;
        std::memcpy(&plain, payload, sizeof(plain));
        return plain.function(plain.context, std::forward<Args>(args)...);
    }

    Invoke invoke_{nullptr};                       // 分发入口,空回调为 nullptr
    alignas(PAYLOAD_ALIGN) std::byte payload_[PAYLOAD_BYTES]{};    // 两路共用的内联负载
};
}    // namespace detail

/**
 * @brief 回调类型
 * @tparam Signature 回调函数签名
 * @tparam InlineBytes 可调用对象的内联负载字节数,默认固定 16 字节(主机 64 位与 MCU 32 位一致)
 */
template <class Signature = void(), std::size_t InlineBytes = 16U>
class Callback;

/**
 * @brief 回调类型
 * @note 目标可以不是 noexcept。实现见 detail::CallbackImpl,这里只固定这一种取值。
 * @tparam R 回调函数返回值类型
 * @tparam Args 回调函数参数类型
 * @tparam InlineBytes 内联负载字节数
 */
template <class R, class... Args, std::size_t InlineBytes>
class Callback<R(Args...), InlineBytes> : public detail::CallbackImpl<false, InlineBytes, R(Args...)>
{
public:
    using Function = R (*)(void *context, Args...);   ///< 函数指针入口的函数类型，第一个参数固定是 void *context
    using Base = detail::CallbackImpl<false, InlineBytes, R(Args...)>;   ///< 实现基类

    using Base::Base;

    constexpr Callback() noexcept = default;

    /**
     * @brief 解绑，等价于 reset()
     * @note 让「清空回调」可以直接写成 = nullptr
     * @return Callback& 本对象
     */
    constexpr Callback &operator=(std::nullptr_t) noexcept
    {
        Base::reset();
        return *this;
    }
};

/**
 * @brief 可能从中断触发的回调:目标函数必须 noexcept
 * @note 异常穿过中断边界在裸机是 HardFault,没有兜底;RTOS 下也会绕过错误钩子。
 * @note 函数指针带 noexcept 只保证「调用点视为不抛」——非 noexcept 的函数指针能隐式转换成
 *       noexcept 函数指针,类型本身拦不住。所以函数指针入口写成模板 + static_assert 显式拒绝;
 *       可调用对象入口在 detail::CallbackImpl 里用同一条 static_assert 拒绝。
 * @tparam R 回调函数返回值类型
 * @tparam Args 回调函数参数类型
 * @tparam InlineBytes 内联负载字节数
 */
template <class R, class... Args, std::size_t InlineBytes>
class Callback<R(Args...) noexcept, InlineBytes> : public detail::CallbackImpl<true, InlineBytes, R(Args...)>
{
public:
    using Function = R (*)(void *context, Args...) noexcept;   ///< 函数指针入口的函数类型，第一个参数固定是 void *context
    using Base = detail::CallbackImpl<true, InlineBytes, R(Args...)>;   ///< 实现基类

    using Base::Base;

    constexpr Callback() noexcept = default;

    /**
     * @brief 函数指针入口:函数指针 + 上下文指针,目标必须自身声明 noexcept
     * @param function 目标函数,首参固定 void *context
     * @param context 上下文指针
     */
    template <class F>
    Callback(F function, void *context) noexcept
        : Base(static_cast<Function>(function), context)
    {
        static_assert(std::is_same_v<F, std::nullptr_t> || std::is_nothrow_invocable_v<F &, void *, Args...>,
                      "可能从中断触发的回调目标必须声明 noexcept");
    }

    /**
     * @brief 解绑，等价于 reset()
     * @note 让「清空回调」可以直接写成 = nullptr
     * @return Callback& 本对象
     */
    constexpr Callback &operator=(std::nullptr_t) noexcept
    {
        Base::reset();
        return *this;
    }
};
}    // namespace unimux::core
