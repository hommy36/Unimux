/**
================================================================================

          ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
          ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
          ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
          ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
          ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
           ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
last update: 2026-12-06
================================================================================
 * @brief 把多个 IMU 通道源合并成一条 MotionSample 流。
================================================================================
 */
/**
 * @file motion_collector.hpp
 * @brief 把多个 IMU 通道源合并成一条 MotionSample 流。
 * @note 存在的理由:分体式装配里加速度、角速度、磁力计可能来自三颗不同芯片,
 *       采样率和时刻都不同;一体式驱动的读法(一次事务读全)又和它们不一样。
 *       「谁提供哪个通道」由装配层声明,合并与新鲜度判定收在这里做一次。
 * @note 本类是纯数据逻辑,不碰总线、不建任务、不依赖 Algorithm。
 */
#pragma once
#include "unimux/device/sensor/motion/motion.hpp"
#include "unimux/core/result.hpp"
#include "unimux/core/status.hpp"
#include "unimux/core/time.hpp"
#include <cstddef>
#include <cstdint>

namespace unimux::device
{
/**
 * @brief IMU 多源合并器
 * @note 用法(控制任务里,每拍一次):
 *         collector.poll(now);
 *         attitude.update(collector.sample());
 */
class MotionCollector
{
public:
    static constexpr std::size_t MAX_SOURCES = 4;

    struct Config
    {
        // 通道超过这么久没有新读数就从 fresh 里摘掉。
        // 摘掉不等于清零:值保留,只是不再声称它是新的。
        core::Duration accel_stale{core::ms{50}};
        core::Duration gyro_stale{core::ms{50}};
        core::Duration mag_stale{core::ms{200}};    // 磁力计天然慢,窗口给宽
    };

    // 默认构造用 Config 的默认值;GCC 不允许在同一个类里把嵌套类型的默认实参
    // 用到它自己的默认成员初始化器之前,所以拆成两个构造函数。
    MotionCollector() noexcept = default;
    explicit MotionCollector(const Config &config) noexcept;

    MotionCollector(const MotionCollector &) = delete;
    MotionCollector &operator=(const MotionCollector &) = delete;

    /**
     * @brief 注册一个按通道读的源(分体式)
     * @param source 源,生命周期须覆盖本对象
     * @return core::Result<std::size_t> 成功时带槽位序号;已满返回 Overflow
     */
    [[nodiscard]] core::Result<std::size_t> add(MotionChannelSource &source) noexcept;

    /**
     * @brief 注册一个一体式源
     * @note 每拍只调用一次它的 read(),三个通道从这一次结果里切片——不会因为
     *       收集器问了三次就多发两次总线事务。
     * @param source 源,生命周期须覆盖本对象
     * @return core::Result<std::size_t> 成功时带槽位序号;已满返回 Overflow
     */
    [[nodiscard]] core::Result<std::size_t> add(MotionSource &source) noexcept;

    /**
     * @brief 采集一次并合并
     * @param now 当前时刻,用于新鲜度判定
     * @return core::Status Ok 表示至少有一个通道拿到了新读数;
     *         NotReady 表示这一拍什么都没拿到(上电初期或全部掉线)
     */
    [[nodiscard]] core::Status poll(core::TimePoint now) noexcept;

    /**
     * @brief 最近一次合并结果
     * @return const MotionSample& fresh 字段表示「上一次 poll 新到的通道」
     */
    [[nodiscard]] const MotionSample &sample() const noexcept
    {
        return sample_;
    }

private:
    /**
     * @brief 把一体式 MotionSource 包成通道源
     * @note 私有实现细节,不是公开契约。收集器持有具体类型,所以 begin() 走
     *       非虚调用,不必为了一个适配器往 MotionChannelSource 上加钩子。
     */
    class SourceAdapter final : public MotionChannelSource
    {
    public:
        SourceAdapter() noexcept = default;
        explicit SourceAdapter(MotionSource &source) noexcept : source_{&source} {}

        // 每拍开头调一次:整拍只发起一次总线事务
        void begin(core::TimePoint now) noexcept;

        [[nodiscard]] core::Result<TimedAxis<core::Mps2>> read_accel(core::TimePoint now) noexcept override;
        [[nodiscard]] core::Result<TimedAxis<core::Radps>> read_gyro(core::TimePoint now) noexcept override;
        [[nodiscard]] core::Result<TimedAxis<core::uT>> read_mag(core::TimePoint now) noexcept override;

    private:
        [[nodiscard]] bool usable(MotionChannels channel) const noexcept;

        MotionSource *source_{nullptr};
        MotionSample cached_{};
        bool ready_{false};
    };

    /// 判断某通道最近一次读数是否还在 stale 窗口内
    [[nodiscard]] bool within(core::TimePoint stamp, core::Duration stale,
                              core::TimePoint now) const noexcept;

    Config config_{};

    MotionChannelSource *sources_[MAX_SOURCES]{};
    std::size_t source_count_{0U};

    SourceAdapter adapters_[MAX_SOURCES]{};
    std::size_t adapter_count_{0U};

    // 每通道:值 + 采样时刻 + 是否拿到过
    TimedAxis<core::Mps2> accel_{};
    TimedAxis<core::Radps> gyro_{};
    TimedAxis<core::uT> mag_{};
    bool has_accel_{false};
    bool has_gyro_{false};
    bool has_mag_{false};

    MotionSample sample_{};
};
}    // namespace unimux::device
