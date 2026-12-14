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
 * @file runtime.hpp
 * @brief 运行时装配:把业务任务、采样、故障汇总与看门狗监督接成一条闭环。
 * @date 2026-12-07
 * @details 业务任务只提供每拍做什么;周期等待、报到、耗时统计与停止都由 Runtime 负责。
 *          内置监督任务按 supervisor_period 推进采样、故障汇总与任务期限检查,
 *          并可选在首拍武装硬件看门狗。内置安全任务以最高优先级等故障与超期位图,
 *          真正执行安全动作。
 * @note 故障与超期只置位并唤醒安全任务,不在监督任务里直接做安全动作:
 *       监督任务被业务代码拖住时,安全动作仍然能抢占执行。
 * @note 停止是协作式的:request_stop() 置位并唤醒安全任务,各任务在下一个节拍退出。
 * @note 全部静态分配,任务栈从同一个栈池顺序切分,不经过堆。
 */
#pragma once
#include "unimux/core/callback.hpp"
#include "unimux/core/result.hpp"
#include "unimux/core/status.hpp"
#include "unimux/core/time.hpp"
#include "unimux/pal/ports/watchdog.hpp"
#include "unimux/system/diagnostics/task_monitor.hpp"
#include "unimux/system/health/health_service.hpp"
#include "unimux/system/os/os.hpp"
#include "unimux/system/sampling/sample_service.hpp"
#include "unimux/system/watchdog_supervisor.hpp"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <new>

namespace unimux::system
{
/**
 * @brief 任务的定时来源
 */
enum class TimerSource : std::uint8_t
{
    Periodic,    ///< 由 Runtime 用 PeriodicTimer 按周期唤醒
    Hardware,    ///< 由外部硬件定时器唤醒;当前没有接入端口,登记即返回 Unsupported
};

/**
 * @brief 单个业务任务的配置
 */
struct RuntimeTaskConfig
{
    const char *name{nullptr};                        ///< 任务名,生命周期需覆盖运行期
    core::Duration period{};                          ///< 执行周期,必须大于 0
    core::Duration deadline{};                        ///< 多久没有报到判为超期,必须大于 0
    std::uint32_t stack_bytes{0U};                    ///< 栈字节数,从 Runtime 的栈池切分
    std::uint32_t priority{0U};                       ///< 优先级,数值越大越紧急
    TimerSource timer{TimerSource::Periodic};         ///< 定时来源
    core::Callback<void(core::TimePoint)> entry{};    ///< 每拍执行一次,时间戳由 Runtime 给出
};

/**
 * @brief 内置任务的配置
 * @note 优先级与栈长为 0 表示未配置,start() 会拒绝:安全相关的参数不设默认值,
 *       必须由装配方显式给出。
 */
struct RuntimeConfig
{
    core::Duration supervisor_period{core::ms{1}};    ///< 监督节拍,必须不大于最小采样周期
    std::uint32_t supervisor_priority{0U};            ///< 监督任务优先级
    std::uint32_t safe_priority{0U};                  ///< 安全任务优先级,必须高于所有其他任务
    std::uint32_t supervisor_stack_bytes{0U};         ///< 监督任务栈字节数
    std::uint32_t safe_stack_bytes{0U};               ///< 安全任务栈字节数
    core::Duration safe_wait{core::ms{10}};           ///< 安全任务的等待超时,必须大于 0
};

/**
 * @brief 运行时装配
 * @tparam StackPoolBytes 栈池总字节数,业务任务与内置任务都从这里切分
 * @details 一张业务任务表配两张内置任务(监督与安全),按下标一一对应。
 *          看门狗由监督任务首拍武装,不在 start() 里武装。
 */
template <std::size_t StackPoolBytes = 8192U>
class Runtime
{
public:
    static_assert(StackPoolBytes > 0U, "栈池必须大于 0");

    /// 业务任务上限,与 TaskMonitor 和 WatchdogSupervisor 的表容量一致
    static constexpr std::size_t MAX_TASKS = TaskMonitor::MAX_TASKS;

    /// Runtime 自用的故障位,占用故障字最高位;HealthService 只用低 MAX_SOURCES 位
    /// @note 置位表示看门狗链路异常:没武装成功,或喂狗失败。安全任务必须立刻接管。
    static constexpr std::uint32_t WATCHDOG_FAULT = std::uint32_t{1U} << 31U;

    /// 安全回调;故障字与超期位图分开传,两张表的位序各自独立
    using SafeStateHandler = core::Callback<void(std::uint32_t faults, std::uint32_t missed) noexcept>;
    /// 用户故障通知;Runtime 内部安全通知始终保留
    using HealthFaultHandler = HealthService::FaultHandler;

    /**
     * @brief 构造运行时
     * @param config 内置任务配置
     * @note 只保存配置并绑好内部回调,此时还没有创建任何任务。
     */
    explicit Runtime(const RuntimeConfig &config = RuntimeConfig{}) noexcept
        : config_{config},
          on_miss_{[this](std::uint32_t missed) noexcept
                   {
                       raise_miss(missed);
                   }}
    {
        health_.set_on_fault([this](std::uint32_t faults) noexcept
                             {
                                 raise_fault(faults);
                                 if (health_fault_handler_.is_valid())
                                 {
                                     health_fault_handler_(faults);
                                 } });
    }

    /// 不可拷贝:运行时持有任务与栈池
    Runtime(const Runtime &) = delete;
    Runtime &operator=(const Runtime &) = delete;

    /**
     * @brief 登记一个业务任务
     * @param config 任务配置
     * @return 任务下标,同时是 watchdog() 里对应条目的下标
     * @note 失败原因:已启动或重名返回 Busy;硬件定时源返回 Unsupported;
     *       名字为空、回调为空、周期与期限非正、栈长为零返回 InvalidArgument;
     *       优先级超出后端上限返回 OutOfRange;任务表或栈池耗尽返回 Overflow。
     */
    [[nodiscard]] core::Result<std::size_t> add_task(const RuntimeTaskConfig &config) noexcept
    {
        using core::Source;
        using core::StatusCode;

        if (is_started_)
        {
            return {StatusCode::Busy, Source::System};
        }
        if (config.timer != TimerSource::Periodic)
        {
            return {StatusCode::Unsupported, Source::System};
        }
        if (config.name == nullptr || !config.entry.is_valid() ||
            config.period <= core::Duration::zero() ||
            config.deadline <= core::Duration::zero() ||
            config.stack_bytes == 0U)
        {
            return {StatusCode::InvalidArgument, Source::System};
        }
        // 后端会把超范围优先级静默钳位,先按上限拒绝,否则相对优先级关系会被架空。
        if (config.priority > system::max_task_priority())
        {
            return {StatusCode::OutOfRange, Source::System};
        }
        if (count_ >= MAX_TASKS)
        {
            return {StatusCode::Overflow, Source::System};
        }

        void *stack = carve(config.stack_bytes);
        if (stack == nullptr)
        {
            return {StatusCode::Overflow, Source::System};
        }

        // 两张表按同一个顺序追加,下标一一对应;上面的 count_ 检查已经挡住表满。
        const core::Result<std::size_t> registered =
            watchdog_.add(config.name, config.period, config.deadline);
        if (!registered.is_ok())
        {
            return registered;
        }

        Slot &slot = slots_[count_];
        slot.config = config;
        slot.stack = stack;
        return count_++;
    }

    /**
     * @brief 登记一个采样通道
     * @param config 通道配置
     * @param function 采样回调
     * @return 通道下标;Runtime 启动后返回 Busy
     */
    [[nodiscard]] core::Result<std::size_t>
    add_sample_channel(const SampleChannelConfig &config,
                       SampleService::SampleFunction function) noexcept
    {
        if (is_started_)
        {
            return {core::StatusCode::Busy, core::Source::System};
        }
        return samples_.add(config, function);
    }

    /**
     * @brief 登记一个故障源
     * @param config 故障源配置
     * @param check 故障检查回调
     * @return 故障源下标;Runtime 启动后返回 Busy
     */
    [[nodiscard]] core::Result<std::size_t>
    add_health_source(const HealthSourceConfig &config,
                      HealthService::CheckFunction check) noexcept
    {
        if (is_started_)
        {
            return {core::StatusCode::Busy, core::Source::System};
        }
        return health_.add(config, check);
    }

    /**
     * @brief 拉起全部任务,不启用硬件看门狗
     * @return 成功返回 Ok,失败原因见下
     * @note 任务心跳监督与安全回调仍正常运行;仅跳过硬件看门狗初始化和喂狗。
     */
    [[nodiscard]] core::Status start() noexcept
    {
        return start_impl(nullptr, core::Duration::zero());
    }

    /**
     * @brief 拉起全部任务并启用硬件看门狗
     * @param watchdog 看门狗端口
     * @param watchdog_timeout 看门狗超时,必须不少于两个监督周期
     * @return 成功返回 Ok,失败原因见下
     * @note 看门狗由监督任务首拍武装,不在这里武装,原因见 run_supervisor()。
     */
    [[nodiscard]] core::Status start(
        pal::WatchdogPort &watchdog,
        core::Duration watchdog_timeout) noexcept
    {
        return start_impl(&watchdog, watchdog_timeout);
    }

private:
    [[nodiscard]] core::Status start_impl(
        pal::WatchdogPort *watchdog,
        core::Duration watchdog_timeout) noexcept
    {
        using core::Source;
        using core::StatusCode;

        if (is_started_)
        {
            return {StatusCode::Busy, Source::System};
        }
        if (count_ == 0U)
        {
            return {StatusCode::InvalidArgument, Source::System};
        }
        if (config_.supervisor_period <= core::Duration::zero() ||
            config_.safe_wait <= core::Duration::zero() ||
            config_.supervisor_stack_bytes == 0U ||
            config_.safe_stack_bytes == 0U ||
            (watchdog != nullptr && watchdog_timeout <= core::Duration::zero()))
        {
            return {StatusCode::InvalidArgument, Source::System};
        }
        // 安全任务必须比所有任务都紧急,否则进入安全态本身会被饿死。
        if (config_.safe_priority <= config_.supervisor_priority)
        {
            return {StatusCode::InvalidArgument, Source::System};
        }
        for (std::size_t index = 0U; index < count_; ++index)
        {
            if (config_.safe_priority <= slots_[index].config.priority)
            {
                return {StatusCode::InvalidArgument, Source::System};
            }
        }
        // 内置任务同样受后端上限约束:越界会被静默钳位,「安全任务最高」随即失效。
        const std::uint32_t max_priority = system::max_task_priority();
        if (config_.supervisor_priority > max_priority || config_.safe_priority > max_priority)
        {
            return {StatusCode::OutOfRange, Source::System};
        }
        // 看门狗由监督任务首拍武装,之后每 supervisor_period 喂一次:
        // 超时必须留出一个完整节拍的余量,否则第一次喂狗之前就复位。
        if (watchdog != nullptr &&
            watchdog_timeout < config_.supervisor_period * 2)
        {
            return {StatusCode::InvalidArgument, Source::System};
        }

        const std::size_t pool_used_before_start = pool_used_;
        void *supervisor_stack = carve(config_.supervisor_stack_bytes);
        if (supervisor_stack == nullptr)
        {
            pool_used_ = pool_used_before_start;
            return {StatusCode::Overflow, Source::System};
        }
        void *safe_stack = carve(config_.safe_stack_bytes);
        if (safe_stack == nullptr)
        {
            pool_used_ = pool_used_before_start;
            return {StatusCode::Overflow, Source::System};
        }

        for (std::size_t index = 0U; index < count_; ++index)
        {
            contexts_[index] = TaskContext{this, index};
            ::new (static_cast<void *>(task_storage_[index]))
                StaticTask{slots_[index].config.name,
                           {&Runtime::task_trampoline, &contexts_[index]},
                           slots_[index].stack,
                           slots_[index].config.stack_bytes,
                           slots_[index].config.priority};
        }
        ::new (static_cast<void *>(task_storage_[SUPERVISOR_INDEX]))
            StaticTask{"supervisor", {&Runtime::supervisor_trampoline, this}, supervisor_stack, config_.supervisor_stack_bytes, config_.supervisor_priority};
        ::new (static_cast<void *>(task_storage_[SAFE_INDEX]))
            StaticTask{"safe_state", {&Runtime::safe_trampoline, this}, safe_stack, config_.safe_stack_bytes, config_.safe_priority};

        // 上一次失败留下的停止标志必须清掉,否则重试启动的任务会立刻退出;
        // 同步在此处完成 safe_signal_ 延迟初始化,确保安全任务和中断通知就绪。
        stop_requested_.store(false);
        safe_signal_.clear();

        // 先创建全部暂停任务。只有所有后端资源都准备成功后才放行任何任务,
        // 避免中途失败时已有任务继续引用 Runtime。
        std::size_t prepared_indices[TASK_SLOTS]{};
        std::size_t prepared_count = 0U;
        core::Status status = core::Ok;
        const auto prepare_task = [&](std::size_t index)
        {
            status = task_at(index)->prepare();
            if (status.is_ok())
            {
                prepared_indices[prepared_count++] = index;
            }
        };

        // 准备顺序保留原有的安全任务、监督任务、业务任务顺序。
        prepare_task(SAFE_INDEX);
        if (status.is_ok())
        {
            prepare_task(SUPERVISOR_INDEX);
        }
        for (std::size_t index = 0U; status.is_ok() && index < count_; ++index)
        {
            prepare_task(index);
        }
        if (!status.is_ok())
        {
            while (prepared_count > 0U)
            {
                task_at(prepared_indices[--prepared_count])->cancel();
            }
            pool_used_ = pool_used_before_start;
            return status;
        }

        watchdog_port_ = watchdog;
        watchdog_timeout_ = watchdog_timeout;
        is_started_ = true;
        for (std::size_t index = 0U; index < prepared_count; ++index)
        {
            task_at(prepared_indices[index])->resume();
        }
        return core::Ok;
    }

public:
    /**
     * @brief 请求停止
     * @note 置位并唤醒安全任务,各任务在下一个节拍退出。
     */
    void request_stop() noexcept
    {
        stop_requested_.store(true);
        safe_signal_.notify();
    }

    /**
     * @brief 是否已经启动
     * @return true 表示 start() 成功过
     */
    [[nodiscard]] bool is_started() const noexcept
    {
        return is_started_;
    }

    /**
     * @brief 已登记的业务任务数
     * @return 任务数,不含两个内置任务
     */
    [[nodiscard]] std::size_t task_count() const noexcept
    {
        return count_;
    }

    /**
     * @brief 读取采样服务的按值快照
     * @return 通道健康状态副本,可从其他任务读取
     */
    [[nodiscard]] core::Result<SampleService::Snapshot> samples() const noexcept
    {
        return samples_.snapshot();
    }

    /**
     * @brief 读取故障汇总的按值快照
     * @return 故障字与各故障源状态副本,可从其他任务读取
     */
    [[nodiscard]] core::Result<HealthService::Snapshot> health() const noexcept
    {
        return health_.snapshot();
    }

    /**
     * @brief 请求清除全部锁存故障(由监督任务在下一拍单写者上下文内执行)
     */
    void clear_latched_faults() noexcept
    {
        clear_latched_requested_.store(true, std::memory_order_release);
    }

    /**
     * @brief 读取看门狗监督
     * @return 只读引用,任何时刻都可用
     */
    [[nodiscard]] const WatchdogSupervisor &watchdog() const noexcept
    {
        return watchdog_;
    }

    /**
     * @brief 绑定用户故障通知
     * @param handler 回调,传空回调即解绑
     * @return 已启动返回 Busy
     * @note 由监督任务调用。Runtime 自身的安全通知不会被此回调替换。
     */
    [[nodiscard]] core::Status set_health_fault_handler(HealthFaultHandler handler) noexcept
    {
        if (is_started_)
        {
            return {core::StatusCode::Busy, core::Source::System};
        }
        health_fault_handler_ = handler;
        return core::Ok;
    }

    /**
     * @brief 绑定安全动作
     * @param handler 回调,传空回调即解绑
     * @return 成功返回 Ok;已启动返回 Busy
     * @note 目标必须 noexcept,由最高优先级的安全任务调用。
     *       已启动时拒绝改绑:安全任务随时可能在读这个回调,改绑必须先停止 Runtime。
     */
    [[nodiscard]] core::Status set_safe_state_handler(SafeStateHandler handler) noexcept
    {
        if (is_started_)
        {
            return {core::StatusCode::Busy, core::Source::System};
        }
        safe_handler_ = handler;
        return core::Ok;
    }

private:
    /**
     * @brief 一个业务任务的登记项
     */
    struct Slot
    {
        RuntimeTaskConfig config{};    ///< 任务配置
        void *stack{nullptr};          ///< 从栈池切出的栈区
    };

    /**
     * @brief 任务入口的上下文
     */
    struct TaskContext
    {
        Runtime *owner{nullptr};    ///< 所属 Runtime
        std::size_t index{0U};      ///< 业务任务下标
    };

    static constexpr std::size_t SUPERVISOR_INDEX = MAX_TASKS;               ///< 监督任务在任务表中的下标
    static constexpr std::size_t SAFE_INDEX = MAX_TASKS + 1U;                ///< 安全任务在任务表中的下标
    static constexpr std::size_t TASK_SLOTS = MAX_TASKS + 2U;                ///< 任务表总槽数
    static constexpr std::size_t STACK_ALIGN = alignof(std::max_align_t);    ///< 栈区对齐要求

    /**
     * @brief 从栈池切出一块栈区
     * @param bytes 需要的字节数
     * @return 切出的地址;池内剩余不足时返回 nullptr
     */
    [[nodiscard]] void *carve(std::uint32_t bytes) noexcept
    {
        const std::size_t aligned =
            (static_cast<std::size_t>(bytes) + STACK_ALIGN - 1U) & ~(STACK_ALIGN - 1U);
        if (aligned == 0U || aligned > sizeof(pool_) - pool_used_)
        {
            return nullptr;
        }
        void *block = pool_ + pool_used_;
        pool_used_ += aligned;
        return block;
    }

    /**
     * @brief 取任务表中的一个 StaticTask 对象
     * @param index 槽位下标
     * @return StaticTask 指针,指向 placement new 构造的位置
     */
    [[nodiscard]] StaticTask *task_at(std::size_t index) noexcept
    {
        return std::launder(reinterpret_cast<StaticTask *>(task_storage_[index]));
    }

    /**
     * @brief 业务任务的后端入口
     * @param context 指向 TaskContext 的指针
     */
    static void task_trampoline(void *context) noexcept
    {
        auto *entry = static_cast<TaskContext *>(context);
        entry->owner->run_task(entry->index);
    }

    /**
     * @brief 监督任务的后端入口
     * @param context 指向 Runtime 的指针
     */
    static void supervisor_trampoline(void *context) noexcept
    {
        static_cast<Runtime *>(context)->run_supervisor();
    }

    /**
     * @brief 安全任务的后端入口
     * @param context 指向 Runtime 的指针
     */
    static void safe_trampoline(void *context) noexcept
    {
        static_cast<Runtime *>(context)->run_safe();
    }

    /**
     * @brief 业务任务的循环体
     * @param index 任务下标
     * @note 每拍按周期等待,然后报到、执行入口、结算耗时。
     */
    void run_task(std::size_t index) noexcept
    {
        Slot &slot = slots_[index];
        PeriodicTimer timer{slot.config.period};
        while (!stop_requested_.load())
        {
            timer.wait();
            if (stop_requested_.load())
            {
                break;
            }
            const core::TimePoint now = system::now();
            watchdog_.heartbeat(index, now);
            slot.config.entry(now);
            watchdog_.finish(index, system::now());
        }
    }

    /**
     * @brief 监督任务的循环体
     * @note 首拍取基线、启动采样、为所有业务任务补一次报到,然后武装看门狗;
     *       之后每拍推进采样、刷新故障、在全部按时时喂狗。
     * @note 基线必须在监督任务真正跑起来之后取:start() 拿到的时刻调度器还没启动,
     *       拿它报到会让第一拍把全员判成超期,进而拒绝喂狗。
     * @note 只有监督任务已经在跑、下一拍就会喂狗时才武装看门狗:武装之后没人喂狗
     *       就等于硬件复位。失败按故障上报,下一拍继续尝试。
     */
    void run_supervisor() noexcept
    {
        PeriodicTimer timer{config_.supervisor_period};
        while (!stop_requested_.load())
        {
            timer.wait();
            if (stop_requested_.load())
            {
                break;
            }
            const core::TimePoint now = system::now();
            if (!baselined_)
            {
                // 基线必须在监督任务真正跑起来之后取:start() 拿到的时刻调度器还没启动,
                // 拿它起算会让第一拍把全员判成超期。只设置 WatchdogSupervisor 基线,
                // 不并发写业务任务的 TaskMonitor 槽位,保持单写者不变量。
                baselined_ = true;
                samples_.start(now);
                watchdog_.set_baseline(now);
            }
            if (clear_latched_requested_.exchange(false, std::memory_order_acq_rel))
            {
                health_.clear_latched(now);
            }
            samples_.step(now);
            health_.update(now);
            if (watchdog_port_ != nullptr && !watchdog_armed_)
            {
                // 只有监督任务已经在跑、下一拍就会喂狗时才武装看门狗:武装之后没人喂狗
                // 就等于硬件复位。失败按故障上报,下一拍继续尝试。
                if (watchdog_port_->init(watchdog_timeout_).is_ok())
                {
                    watchdog_armed_ = true;
                }
                else
                {
                    raise_fault(WATCHDOG_FAULT);
                }
            }
            if (watchdog_armed_)
            {
                core::Status kick_status = core::Ok;
                (void)watchdog_.update(now, *watchdog_port_, on_miss_, &kick_status);
                // 喂狗失败不能继续装作健康:硬件复位将至,立刻交给安全任务接管。
                // 有人超期时 kick_status 保持 Ok,超期本身由 on_miss_ 上报。
                if (!kick_status.is_ok())
                {
                    raise_fault(WATCHDOG_FAULT);
                }
            }
            else
            {
                (void)watchdog_.check(now, on_miss_);
            }
        }
    }

    /**
     * @brief 安全任务的循环体
     * @note 以最高优先级等故障与超期位图,取到就交给绑定的安全动作。
     *       超时醒来也会检查一次停止标志,保证 request_stop() 能及时退出。
     */
    void run_safe() noexcept
    {
        for (;;)
        {
            (void)safe_signal_.wait(config_.safe_wait);
            const std::uint32_t faults = pending_faults_.exchange(0U);
            const std::uint32_t missed = pending_missed_.exchange(0U);
            if ((faults != 0U || missed != 0U) && safe_handler_.is_valid())
            {
                safe_handler_(faults, missed);
            }
            if (stop_requested_.load())
            {
                break;
            }
        }
    }

    /**
     * @brief 上报故障位并唤醒安全任务
     * @param faults 故障位,按或累加
     */
    void raise_fault(std::uint32_t faults) noexcept
    {
        pending_faults_.fetch_or(faults);
        safe_signal_.notify();
    }

    /**
     * @brief 上报超期位图并唤醒安全任务
     * @param missed 超期位图,按或累加
     */
    void raise_miss(std::uint32_t missed) noexcept
    {
        pending_missed_.fetch_or(missed);
        safe_signal_.notify();
    }

    RuntimeConfig config_;                                                          ///< 内置任务配置
    WatchdogSupervisor::FaultHandler on_miss_;                                      ///< 超期回调,内部转发到 raise_miss
    SafeStateHandler safe_handler_;                                                 ///< 安全动作
    HealthFaultHandler health_fault_handler_{};                                     ///< 用户故障通知
    SampleService samples_;                                                         ///< 采样调度
    HealthService health_;                                                          ///< 故障汇总
    WatchdogSupervisor watchdog_;                                                   ///< 看门狗监督
    pal::WatchdogPort *watchdog_port_{nullptr};                                     ///< 看门狗端口
    core::Duration watchdog_timeout_{};                                             ///< 看门狗超时
    bool watchdog_armed_{false};                                                    ///< 看门狗是否已武装
    bool baselined_{false};                                                         ///< 是否已取过首拍基线
    std::atomic<std::uint32_t> pending_faults_{0U};                                 ///< 待处理的故障位
    std::atomic<std::uint32_t> pending_missed_{0U};                                 ///< 待处理的超期位图
    std::atomic<bool> clear_latched_requested_{false};                              ///< 清除锁存故障请求标志
    std::atomic<bool> stop_requested_{false};                                       ///< 停止标志
    Signal safe_signal_;                                                            ///< 唤醒安全任务的信号
    Slot slots_[MAX_TASKS]{};                                                       ///< 业务任务表
    TaskContext contexts_[MAX_TASKS]{};                                             ///< 业务任务上下文
    std::size_t count_{0U};                                                         ///< 已登记业务任务数
    std::size_t pool_used_{0U};                                                     ///< 栈池已用字节数
    bool is_started_{false};                                                        ///< 是否已启动
    alignas(StaticTask) std::byte task_storage_[TASK_SLOTS][sizeof(StaticTask)];    ///< 任务对象存储
    alignas(STACK_ALIGN) std::byte pool_[StackPoolBytes];                           ///< 栈池
};
}    // namespace unimux::system
