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
 * @brief 可选彩蛋封装: Switch on the power line. Remember to put on PROTECTION.
 * @date 2026-12-16
 * @details 不修改正式 Runtime 接口:仅在显式包含本头文件时提供 World 与 me 别名。
 *          支持把 protect() 与 execute(task) 的错误自动锁存到 world.execute(me),
 *          并可在构造时(或 via on_error)绑定失败处理器,让调用点干净写成:
 * @code
 *   using unimux::system::me;
 *   world.protect(&safe_state);
 *   world.execute(control);
 *   world.execute(service);
 *   world.execute(telemetry);
 *   world.execute(me);
 * @endcode
 */
#pragma once
#include "unimux/core/assert.hpp"
#include "unimux/system/runtime.hpp"

#include <concepts>
#include <type_traits>

namespace unimux::system
{
/**
 * @brief 启动/停止运行时世界自身的标记类型
 */
struct Me
{
};

/// 供 world.execute(me) / world.terminate(me) 使用的标签常量
inline constexpr Me me{};

/**
 * @brief Runtime 的错误自动收敛彩蛋包装(world.protect + world.execute(task) + world.execute(me))
 * @tparam StackPoolBytes 栈池总字节数,默认与 Runtime<8192U> 一致
 */
template <std::size_t StackPoolBytes = 8192U>
class World : public Runtime<StackPoolBytes>
{
public:
    using Base = Runtime<StackPoolBytes>;
    using typename Base::SafeStateHandler;
    using ErrorHandler = core::Callback<void(core::Status) noexcept>;

    /**
     * @brief 构造 World(未绑定错误回调时,execute(me) 失败会触发 UNIMUX_ASSERT)
     * @param config 内置监督与安全任务配置
     */
    explicit World(const RuntimeConfig &config = RuntimeConfig{}) noexcept
        : Base{config}
    {
    }

    /**
     * @brief 构造 World 并绑定带状态码的启动失败回调
     * @param config 内置监督与安全任务配置
     * @param on_error 启动失败回调 void(core::Status) noexcept
     */
    World(const RuntimeConfig &config, ErrorHandler on_error) noexcept
        : Base{config},
          on_error_{on_error}
    {
    }

    /**
     * @brief 构造 World 并绑定无参启动失败回调(如 &fail_stop)
     * @param config 内置监督与安全任务配置
     * @param on_error 无参失败回调 void() noexcept
     */
    template <class F>
        requires(!std::same_as<std::remove_cvref_t<F>, std::nullptr_t> &&
                 !std::is_invocable_v<F, core::Status> &&
                 std::is_nothrow_invocable_r_v<void, F>)
    World(const RuntimeConfig &config, F on_error) noexcept
        : Base{config},
          on_error_{wrap_zero_arg_handler(on_error)}
    {
    }

    World(const World &) = delete;
    World &operator=(const World &) = delete;

    /**
     * @brief 绑定/替换带状态码的失败回调
     * @param handler 失败回调
     * @return *this
     */
    World &on_error(ErrorHandler handler) noexcept
    {
        on_error_ = handler;
        return *this;
    }

    /**
     * @brief 绑定/替换无参失败回调(如 &fail_stop)
     * @param handler 无参失败回调 void() noexcept
     * @return *this
     */
    template <class F>
        requires(!std::same_as<std::remove_cvref_t<F>, std::nullptr_t> &&
                 !std::is_invocable_v<F, core::Status> &&
                 std::is_nothrow_invocable_r_v<void, F>)
    World &on_error(F handler) noexcept
    {
        on_error_ = wrap_zero_arg_handler(handler);
        return *this;
    }

    /**
     * @brief 绑定安全保护动作(Remember to put on PROTECTION, 失败将锁存至 execute(me))
     * @param handler 安全回调
     * @return *this,支持独立语句或链式调用
     */
    World &protect(SafeStateHandler handler) noexcept
    {
        if (last_status_.is_ok())
        {
            const core::Status st = this->set_safe_state_handler(handler);
            if (!st.is_ok())
            {
                last_status_ = st;
            }
        }
        return *this;
    }

    /**
     * @brief 登记一个业务任务(转发到 Runtime::add_task, 失败将锁存至 execute(me))
     * @param task 任务配置
     * @return *this,支持独立语句或链式调用
     */
    World &execute(const RuntimeTaskConfig &task) noexcept
    {
        if (last_status_.is_ok())
        {
            const core::Result<std::size_t> added = this->add_task(task);
            if (!added.is_ok())
            {
                last_status_ = added.status();
            }
        }
        return *this;
    }

    /**
     * @brief 拉起全部已登记任务(不启用硬件看门狗)
     * @note 若前期 protect()/execute(task) 或 start() 失败,更新 status() 后自动触发
     *       on_error 回调;若未绑定 on_error 则触发 UNIMUX_ASSERT。
     */
    void execute(Me) noexcept
    {
        if (last_status_.is_ok())
        {
            last_status_ = this->start();
        }
        handle_start_result();
    }

    /**
     * @brief 拉起全部已登记任务并启用硬件看门狗
     * @param watchdog 看门狗端口
     * @param watchdog_timeout 看门狗超时时长
     * @note 若前期 protect()/execute(task) 或 start() 失败,更新 status() 后自动触发
     *       on_error 回调;若未绑定 on_error 则触发 UNIMUX_ASSERT。
     */
    void execute(Me, pal::WatchdogPort &watchdog, core::Duration watchdog_timeout) noexcept
    {
        if (last_status_.is_ok())
        {
            last_status_ = this->start(watchdog, watchdog_timeout);
        }
        handle_start_result();
    }

    /**
     * @brief 请求停止运行时(转发到 Runtime::request_stop)
     */
    void terminate(Me) noexcept
    {
        this->request_stop();
    }

    /**
     * @brief 查询装配或启动后的最近状态
     * @return 最近状态码(正常为 Ok)
     */
    [[nodiscard]] core::Status status() const noexcept
    {
        return last_status_;
    }

private:
    template <class F>
        requires(!std::same_as<std::remove_cvref_t<F>, std::nullptr_t> &&
                 !std::is_invocable_v<F, core::Status> &&
                 std::is_nothrow_invocable_r_v<void, F>)
    [[nodiscard]] static ErrorHandler wrap_zero_arg_handler(F fn) noexcept
    {
        if constexpr (std::is_pointer_v<F>)
        {
            if (fn == nullptr)
            {
                return {};
            }
        }
        return ErrorHandler{[fn](core::Status) noexcept
                            {
                                fn();
                            }};
    }

    void handle_start_result() noexcept
    {
        if (!last_status_.is_ok())
        {
            if (on_error_.is_valid())
            {
                on_error_(last_status_);
            }
            else
            {
                UNIMUX_ASSERT(last_status_.is_ok());
            }
        }
    }

    ErrorHandler on_error_{};              ///< 启动失败兜底回调
    core::Status last_status_{core::Ok};   ///< 最近一次装配或启动结果
};
}    // namespace unimux::system
