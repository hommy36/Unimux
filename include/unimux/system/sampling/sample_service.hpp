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
 * @file sample_service.hpp
 * @brief 采样调度:按各自周期触发不同设备的采样,并记录在线情况。
 * @date 2026-12-06
 * @details 不认识任何设备类型:每个通道只登记什么时候读和怎么读,
 *          读到的数据放队列还是快照由回调决定。可复用的数据通道在 Communication。
 * @note 下列约定对所有通道一致:
 *       step 只在同一个任务里调用,调用间隔不大于最小采样周期;
 *       周期按绝对节拍推进,错过就跳过,不补发也不累积漂移;
 *       回调返回 false 表示这一拍没有有效样本,例如设备没出新帧,不单独计错误;
 *       跨任务读取健康状态时使用 snapshot(),避免返回可能被改写的内部对象;
 *       全部静态分配,不建任务。
 */
#pragma once

#include "unimux/core/callback.hpp"
#include "unimux/core/latest_value.hpp"
#include "unimux/core/result.hpp"
#include "unimux/core/status.hpp"
#include "unimux/core/time.hpp"

#include <cstddef>
#include <cstdint>

namespace unimux::system
{
/**
 * @brief 单个采样通道的配置
 */
struct SampleChannelConfig
{
    const char *name{nullptr};    ///< 通道名,生命周期需覆盖登记期
    core::Duration period{};      ///< 采样周期,必须大于 0
    core::Duration timeout{};     ///< 多久没有有效样本判为离线,必须大于 0
};

/**
 * @brief 单个采样通道的健康状态
 */
struct SampleHealth
{
    const char *name{nullptr};         ///< 通道名
    core::TimePoint last_sample{};     ///< 最后一次拿到有效样本的时刻
    std::uint32_t samples{0U};         ///< 累计有效样本数
    bool has_data{false};              ///< 是否拿到过有效样本
};

/**
 * @brief 采样调度服务
 * @details 每个通道按自己的周期到期,到期就调用登记的回调。
 *          节拍对齐到绝对时间轴,长时间运行时不会因为 step 的抖动而漂移。
 */
class SampleService
{
public:
    /// 采样回调,返回 true 表示这一拍拿到了有效样本并已发布
    using SampleFunction = core::Callback<bool(core::TimePoint)>;

    static constexpr std::size_t MAX_CHANNELS = 8U;    ///< 可登记的通道数上限

    /**
     * @brief 跨任务读取用的按值快照
     */
    struct Snapshot
    {
        struct Channel
        {
            SampleHealth health{};
            core::Duration timeout{};
        };

        Channel channels[MAX_CHANNELS]{};
        std::size_t channel_count{0U};

        [[nodiscard]] std::size_t count() const noexcept
        {
            return channel_count;
        }

        [[nodiscard]] bool is_online(std::size_t index, core::TimePoint now) const noexcept
        {
            if (index >= channel_count)
            {
                return false;
            }
            const Channel &channel = channels[index];
            return channel.health.has_data &&
                   (now < channel.health.last_sample ||
                    !core::is_stale(channel.health.last_sample, now, channel.timeout));
        }

        [[nodiscard]] bool all_online(core::TimePoint now) const noexcept
        {
            if (channel_count == 0U)
            {
                return false;
            }
            for (std::size_t index = 0U; index < channel_count; ++index)
            {
                if (!is_online(index, now))
                {
                    return false;
                }
            }
            return true;
        }

        [[nodiscard]] core::Result<SampleHealth> health(std::size_t index) const noexcept
        {
            if (index >= channel_count)
            {
                return {core::StatusCode::OutOfRange, core::Source::System};
            }
            return channels[index].health;
        }
    };

    /**
     * @brief 登记一个采样通道
     * @param config 通道配置
     * @param function 采样回调
     * @return 通道下标;空回调、空名字或周期与超时非正返回 InvalidArgument,
     *         表已满返回 Overflow
     */
    [[nodiscard]] core::Result<std::size_t> add(const SampleChannelConfig &config,
                                                SampleFunction function) noexcept
    {
        using core::Source;
        using core::StatusCode;

        if (!function.is_valid() || config.name == nullptr ||
            config.period.count() <= 0 || config.timeout.count() <= 0)
        {
            return {StatusCode::InvalidArgument, Source::System};
        }
        if (count_ >= MAX_CHANNELS)
        {
            return {StatusCode::Overflow, Source::System};
        }

        Slot &slot = slots_[count_];
        slot = Slot{};
        slot.config = config;
        slot.function = function;
        slot.health.name = config.name;
        published_health_[count_].publish(slot.health);
        return count_++;
    }

    /**
     * @brief 启动调度
     * @param now 当前时刻
     * @note 登记完成后调用,之后的第一拍就会采样。
     */
    void start(core::TimePoint now) noexcept
    {
        for (std::size_t index = 0U; index < count_; ++index)
        {
            // 回退一个周期,使第一拍立即到期
            slots_[index].last_call = now - slots_[index].config.period;
        }
        is_started_ = true;
    }

    /**
     * @brief 推进一拍,触发所有到期的通道
     * @param now 当前时刻
     * @note 采集任务每拍调用,start 之前不动作。错过多次也只补最近的一次,
     *       不补发历史节拍。
     */
    void step(core::TimePoint now) noexcept
    {
        if (!is_started_)
        {
            return;
        }

        for (std::size_t index = 0U; index < count_; ++index)
        {
            Slot &slot = slots_[index];
            const core::Duration elapsed = now - slot.last_call;
            if (elapsed < slot.config.period)
            {
                continue;
            }

            // 跳到最近的节拍边界:错过多次也不补发
            slot.last_call += (elapsed / slot.config.period) * slot.config.period;
            if (slot.function(now))
            {
                slot.health.last_sample = now;
                slot.health.has_data = true;
                ++slot.health.samples;
                published_health_[index].publish(slot.health);
            }
        }
    }

    /**
     * @brief 判断某个通道是否在线
     * @param index 通道下标
     * @param now 当前时刻
     * @return true 表示拿到过样本且未超过 timeout
     */
    [[nodiscard]] bool is_online(std::size_t index, core::TimePoint now) const noexcept
    {
        if (index >= count_)
        {
            return false;
        }
        const SampleHealth health = published_health_[index].read();
        // 单调时钟下 now < last_sample 说明调用方取完 now 后采样任务刚刚发布新帧,属于在线而非过期
        return health.has_data &&
               (now < health.last_sample ||
                !core::is_stale(health.last_sample, now, slots_[index].config.timeout));
    }

    /**
     * @brief 判断是否所有通道都在线
     * @param now 当前时刻
     * @return true 表示至少登记了一个通道且全部在线
     */
    [[nodiscard]] bool all_online(core::TimePoint now) const noexcept
    {
        if (count_ == 0U)
        {
            return false;
        }
        for (std::size_t index = 0U; index < count_; ++index)
        {
            if (!is_online(index, now))
            {
                return false;
            }
        }
        return true;
    }

    /**
     * @brief 读取某个通道的健康状态
     * @param index 通道下标
     * @return 状态的只读指针;下标越界返回 nullptr
     */
    [[nodiscard]] const SampleHealth *health(std::size_t index) const noexcept
    {
        return index < count_ ? &slots_[index].health : nullptr;
    }

    /**
     * @brief 已登记的通道数
     * @return 通道数
     */
    [[nodiscard]] std::size_t count() const noexcept
    {
        return count_;
    }

    /**
     * @brief 读取跨任务安全的采样状态快照
     * @return 每个通道的健康值与离线期限副本
     */
    [[nodiscard]] core::Result<Snapshot> snapshot() const noexcept
    {
        Snapshot snapshot{};
        snapshot.channel_count = count_;
        for (std::size_t index = 0U; index < count_; ++index)
        {
            core::LatestValue<SampleHealth>::Reading reading{};
            if (!published_health_[index].try_read_with_version(reading, 3U))
            {
                return {core::StatusCode::Busy, core::Source::System};
            }
            snapshot.channels[index].health = reading.value;
            snapshot.channels[index].timeout = slots_[index].config.timeout;
        }
        return snapshot;
    }

    /**
     * @brief 清空全部登记与运行状态
     */
    void reset() noexcept
    {
        for (std::size_t index = 0U; index < MAX_CHANNELS; ++index)
        {
            slots_[index] = Slot{};
            published_health_[index].publish(SampleHealth{});
        }
        count_ = 0U;
        is_started_ = false;
    }

private:
    /**
     * @brief 一个通道的运行时状态
     */
    struct Slot
    {
        SampleChannelConfig config{};    ///< 通道配置
        SampleFunction function{};       ///< 采样回调
        SampleHealth health{};           ///< 健康状态
        core::TimePoint last_call{};     ///< 上一拍触发的时刻
    };

    Slot slots_[MAX_CHANNELS]{};    ///< 通道表
    core::LatestValue<SampleHealth> published_health_[MAX_CHANNELS]{};    ///< 跨任务健康快照
    std::size_t count_{0U};         ///< 已登记通道数
    bool is_started_{false};        ///< 是否已启动
};
}    // namespace unimux::system
