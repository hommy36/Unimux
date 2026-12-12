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
 * @file result.hpp
 * @brief 带值返回的错误容器 Result<T> 与错误传播宏。
 * @date 2026-12-06
 * @note Result 不是 Status 的替代品：只关心成败的接口继续返回 Status。
 *       需要同时返回「值」和「失败原因」时用 Result<T>。
 */
#pragma once
#include "unimux/core/assert.hpp"
#include "unimux/core/status.hpp"
#include <type_traits>

namespace unimux::core
{
/**
 * @brief 值与状态的组合容器
 * @note 成功时 value() 有意义；失败时 value() 触发断言，value_or() 返回兜底值。
 * @note 不使用 union / variant：平铺存储换来 trivially copyable 与零分支，
 *       代价是 sizeof(T) + sizeof(Status)。大结构体请按需改用 Status + 调用方缓冲。
 * @note 轮询类接口约定：暂时没有数据用 StatusCode::NotReady，与真正的错误区分开。
 * @tparam T 值的类型，必须可默认构造
 */
template <class T>
class [[nodiscard]] Result
{
    static_assert(std::is_default_constructible_v<T>, "Result 的值类型必须可默认构造");

public:
    constexpr Result() noexcept = default;

    /**
     * @brief 失败路径:直接给状态三元组
     * @note 花括号初始化时元素是各自独立的构造函数实参,只带一个 Status 形参的
     *       构造函数接不住 {code, source} 两项,所以单独提供这个重载。
     *       这样 return {StatusCode::X, Source::Y} 与 return {code, source, detail} 都能用。
     * @param code 状态码
     * @param source 状态来源
     * @param detail 状态详情
     */
    constexpr Result(StatusCode code, Source source = Source::None,
                     std::uint16_t detail = 0) noexcept
        requires(!std::is_same_v<T, Status> && !std::is_same_v<T, StatusCode> &&
                 !std::is_same_v<T, Source>)
        : status_{code, source, detail}
    {
    }

    /**
     * @brief 失败路径:传播一个已有的 Status
     * @param status 失败状态
     */
    constexpr Result(Status status) noexcept
        requires(!std::is_same_v<T, Status>)
        : status_{status}
    {
    }

    /**
     * @brief 成功路径
     * @param value 返回值
     */
    constexpr Result(T value) noexcept : status_{Ok}, value_{value}
    {
    }

    /**
     * @brief 是否成功
     * @return true 成功
     */
    [[nodiscard]] constexpr bool is_ok() const noexcept
    {
        return status_.is_ok();
    }

    /**
     * @brief 转换为 bool，成功为 true
     * @return true 成功
     */
    constexpr explicit operator bool() const noexcept
    {
        return is_ok();
    }

    /**
     * @brief 取状态
     * @return Status 状态
     */
    [[nodiscard]] constexpr Status status() const noexcept
    {
        return status_;
    }

    /**
     * @brief 取值，失败时返回兜底值
     * @param fallback 失败时的兜底值
     * @return T 成功时为实际值，否则为 fallback
     */
    [[nodiscard]] constexpr T value_or(T fallback) const noexcept
    {
        return is_ok() ? value_ : fallback;
    }

    /**
     * @brief 取值，失败时触发断言
     * @return const T& 实际值
     */
    [[nodiscard]] constexpr const T &value() const noexcept
    {
        UNIMUX_ASSERT(is_ok());
        return value_;
    }

    /**
     * @brief 取值，失败时触发断言
     * @return T& 实际值
     */
    [[nodiscard]] constexpr T &value() noexcept
    {
        UNIMUX_ASSERT(is_ok());
        return value_;
    }

private:
    Status status_{};
    T value_{};
};

/**
 * @brief 传播 Status：失败时从当前函数返回同一个 Status
 */
#define UNIMUX_TRY(expr)                                         \
    do                                                           \
    {                                                            \
        const ::unimux::core::Status unimux_try_status = (expr); \
        if (!unimux_try_status.is_ok())                          \
        {                                                        \
            return unimux_try_status;                            \
        }                                                        \
    } while (0)

/**
 * @brief 取值并传播失败：失败时从当前函数返回 Status，成功时把值赋给 var
 * @note 用在代码块内（宏展开是语句序列，不是表达式）
 */
#define UNIMUX_TRY_ASSIGN(var, expr)                  \
    do                                                \
    {                                                 \
        const auto unimux_try_result_ = (expr);       \
        if (!unimux_try_result_.is_ok())              \
        {                                             \
            return unimux_try_result_.status();       \
        }                                             \
        (var) = unimux_try_result_.value();           \
    } while (0)
}    // namespace unimux::core
