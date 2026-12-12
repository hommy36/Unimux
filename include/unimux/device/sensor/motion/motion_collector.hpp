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
 * @file motion_collector.hpp
 * @brief 把多个 IMU 通道源合并成一条 MotionSample 流。
 * @date 2026-12-06
 * @note 存在的理由:分体式装配里加速度、角速度、磁力计可能来自三颗不同芯片,
 *       采样率和时刻都不同;一体式驱动的读法(一次事务读全)又和它们不一样。
 *       「谁提供哪个通道」由装配层声明,合并与新鲜度判定收在这里做一次。
 * @note 本类是纯数据逻辑,不碰总线、不建任务、不依赖 Algorithm。
 */
#pragma once
#include "unimux/core/result.hpp"
#include "unimux/core/status.hpp"
#include "unimux/core/time.hpp"
#include "unimux/device/sensor/motion/motion.hpp"
#include <concepts>
#include <cstddef>
#include <cstdint>

namespace unimux::device
{
/**
 * @brief IMU 多源合并器
 * @note 用法(控制任务里,每拍一次):
 *       collector.poll(now);
 *       attitude.update(collector.sample());
 */
class MotionCollector
{
public:
    static constexpr std::size_t MAX_SOURCES = 4;    ///< 可注册的源数上限

    /**
     * @brief 新鲜度窗口配置
     */
    struct Config
    {
        /// 加速度通道超过这么久没有新读数就从 fresh 里摘掉;摘掉不等于清零,值保留
        core::Duration accel_stale{core::ms{50}};
        /// 角速度通道超过这么久没有新读数就从 fresh 里摘掉
        core::Duration gyro_stale{core::ms{50}};
        /// 磁力计通道的新鲜度窗口;磁力计天然慢,窗口给宽
        core::Duration mag_stale{core::ms{200}};
    };

    /// 用 Config 的默认值构造
    /// @note 不合并成一个带默认实参的构造函数:GCC 不允许在同一类里把嵌套类型
    ///       的默认实参用到它自己的默认成员初始化器之前。
    MotionCollector() noexcept = default;

    /**
     * @brief 用给定窗口构造
     * @param config 新鲜度窗口配置
     */
    explicit MotionCollector(const Config &config) noexcept;

    /// 不可拷贝:内部持有源指针与合并状态
    MotionCollector(const MotionCollector &) = delete;
    MotionCollector &operator=(const MotionCollector &) = delete;

    /**
     * @brief 注册一个按通道读的源(分体式)
     * @param source 源,生命周期须覆盖本对象
     * @return 成功时带槽位序号;已满返回 Overflow
     */
    [[nodiscard]] core::Result<std::size_t> add(MotionChannelSource &source) noexcept;

    /**
     * @brief 注册一个一体式源
     * @note 每拍只调用一次它的 read(),三个通道从这一次结果里切片,
     *       不会因为收集器问了三次就多发两次总线事务。
     * @param source 源,生命周期须覆盖本对象
     * @return 成功时带槽位序号;已满返回 Overflow
     */
    [[nodiscard]] core::Result<std::size_t> add(MotionSource &source) noexcept;

    /**
     * @brief 同时实现两种接口的传感器(如 BMI088):默认按分通道接口注册以保留独立时间戳,消除重载二义性
     */
    template <typename T>
        requires std::derived_from<T, MotionChannelSource> && std::derived_from<T, MotionSource>
    [[nodiscard]] core::Result<std::size_t> add(T &source) noexcept
    {
        return add(static_cast<MotionChannelSource &>(source));
    }

    /**
     * @brief 采集一次并合并
     * @param now 当前时刻,用于新鲜度判定
     * @return Ok 表示至少有一个通道拿到了新读数;
     *         NotReady 表示这一拍什么都没拿到,可能是上电初期或全部掉线
     */
    [[nodiscard]] core::Status poll(core::TimePoint now) noexcept;

    /**
     * @brief 读取最近一次合并结果
     * @return 样本,fresh 字段表示上一次 poll 新到的通道
     */
    [[nodiscard]] const MotionSample &sample() const noexcept
    {
        return sample_;
    }

private:
    /**
     * @brief 把一体式 MotionSource 包成通道源
     * @note 私有实现细节,不是公开契约。收集器持有具体类型,所以 begin() 走非虚调用,
     *       不必为了一个适配器往 MotionChannelSource 上加钩子。
     */
    class SourceAdapter final : public MotionChannelSource
    {
    public:
        /// 构造空适配器
        SourceAdapter() noexcept = default;

        /**
         * @brief 绑定被包装的源
         * @param source 一体式源
         */
        explicit SourceAdapter(MotionSource &source) noexcept : source_{&source} {}

        /**
         * @brief 每拍开头调一次
         * @param now 当前时刻
         * @note 整拍只在这里发起一次总线事务,后续三次读都从缓存里切片。
         */
        void begin(core::TimePoint now) noexcept;

        /**
         * @brief 从缓存里取加速度
         * @param now 当前时刻
         * @return 成功时带三轴与采样时刻
         */
        [[nodiscard]] core::Result<TimedAxis<core::Mps2>> read_accel(core::TimePoint now) noexcept override;

        /**
         * @brief 从缓存里取角速度
         * @param now 当前时刻
         * @return 成功时带三轴与采样时刻
         */
        [[nodiscard]] core::Result<TimedAxis<core::Radps>> read_gyro(core::TimePoint now) noexcept override;

        /**
         * @brief 从缓存里取磁力计
         * @param now 当前时刻
         * @return 成功时带三轴与采样时刻
         */
        [[nodiscard]] core::Result<TimedAxis<core::uT>> read_mag(core::TimePoint now) noexcept override;

        /// 若本拍读到了有效一体式样本,输出温度与采样时刻
        [[nodiscard]] bool read_temperature(core::Cel &out_temp,
                                            core::TimePoint &out_stamp) const noexcept;

    private:
        /**
         * @brief 判断缓存里的某个通道是否可用
         * @param channel 通道
         * @return true 表示这一帧里有该通道的数据
         */
        [[nodiscard]] bool usable(MotionChannels channel) const noexcept;

        MotionSource *source_{nullptr};    ///< 被包装的一体式源
        MotionSample cached_{};            ///< 本拍缓存的一帧
        bool ready_{false};                ///< 本拍缓存是否有效
    };

    /**
     * @brief 判断某通道最近一次读数是否还在窗口内
     * @param stamp 该通道最后一次读数时刻
     * @param stale 允许的最大间隔
     * @param now 当前时刻
     * @return true 表示仍然新鲜
     */
    [[nodiscard]] bool within(core::TimePoint stamp, core::Duration stale,
                              core::TimePoint now) const noexcept;

    Config config_{};    ///< 新鲜度窗口配置

    MotionChannelSource *sources_[MAX_SOURCES]{};    ///< 已注册的源
    std::size_t source_count_{0U};                   ///< 已注册源数

    SourceAdapter adapters_[MAX_SOURCES]{};    ///< 一体式源的适配器
    std::size_t adapter_count_{0U};            ///< 已注册适配器数

    TimedAxis<core::Mps2> accel_{};     ///< 最近一次加速度读数
    TimedAxis<core::Radps> gyro_{};     ///< 最近一次角速度读数
    TimedAxis<core::uT> mag_{};         ///< 最近一次磁力计读数
    bool has_accel_{false};             ///< 是否拿到过加速度
    bool has_gyro_{false};              ///< 是否拿到过角速度
    bool has_mag_{false};               ///< 是否拿到过磁力计

    MotionSample sample_{};    ///< 合并后的样本
};
}    // namespace unimux::device
