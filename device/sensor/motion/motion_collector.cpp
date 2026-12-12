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
 * @brief unimux 库文件:device/sensor/motion/motion_collector.cpp
================================================================================
 */
#include "unimux/device/sensor/motion/motion_collector.hpp"

namespace unimux::device
{
namespace
{
/**
 * @brief 挑出两个读数里更新的那个
 * @return true 表示 candidate 比 current 新
 */
template <class T>
[[nodiscard]] bool is_newer(const TimedAxis<T> &candidate, const TimedAxis<T> &current) noexcept
{
    return candidate.timestamp > current.timestamp;
}

/**
 * @brief 把一次读数写进槽位
 * @return true 表示这个读数更新,已写入
 */
template <class T>
[[nodiscard]] bool take(TimedAxis<T> &slot, bool &has_value, const TimedAxis<T> &reading) noexcept
{
    if (has_value && !is_newer(reading, slot))
    {
        return false;
    }
    slot = reading;
    has_value = true;
    return true;
}
}    // namespace

// ---------- SourceAdapter ----------

void MotionCollector::SourceAdapter::begin(core::TimePoint now) noexcept
{
    ready_ = false;
    if (source_ == nullptr)
    {
        return;
    }
    const core::Result<MotionSample> result = source_->read(now);
    if (!result.is_ok())
    {
        return;
    }
    cached_ = result.value();
    ready_ = true;
}

bool MotionCollector::SourceAdapter::usable(MotionChannels channel) const noexcept
{
    return ready_ && has(cached_.fresh, channel);
}

core::Result<TimedAxis<core::Mps2>> MotionCollector::SourceAdapter::read_accel(
    core::TimePoint now) noexcept
{
    (void)now;
    if (!usable(MotionChannels::Accel))
    {
        return {core::StatusCode::NotReady, core::Source::Device};
    }
    return TimedAxis<core::Mps2>{cached_.accel, cached_.timestamp};
}

core::Result<TimedAxis<core::Radps>> MotionCollector::SourceAdapter::read_gyro(
    core::TimePoint now) noexcept
{
    (void)now;
    if (!usable(MotionChannels::Gyro))
    {
        return {core::StatusCode::NotReady, core::Source::Device};
    }
    return TimedAxis<core::Radps>{cached_.gyro, cached_.timestamp};
}

core::Result<TimedAxis<core::uT>> MotionCollector::SourceAdapter::read_mag(
    core::TimePoint now) noexcept
{
    (void)now;
    if (!usable(MotionChannels::Mag))
    {
        return {core::StatusCode::NotReady, core::Source::Device};
    }
    return TimedAxis<core::uT>{cached_.mag, cached_.timestamp};
}

bool MotionCollector::SourceAdapter::read_temperature(core::Cel &out_temp,
                                                      core::TimePoint &out_stamp) const noexcept
{
    if (!ready_ || !cached_.is_valid)
    {
        return false;
    }
    out_temp = cached_.temperature;
    out_stamp = cached_.timestamp;
    return true;
}

// ---------- MotionCollector ----------

MotionCollector::MotionCollector(const Config &config) noexcept : config_{config} {}

core::Result<std::size_t> MotionCollector::add(MotionChannelSource &source) noexcept
{
    if (source_count_ >= MAX_SOURCES)
    {
        return {core::StatusCode::Overflow, core::Source::Device};
    }
    sources_[source_count_] = &source;
    return source_count_++;
}

core::Result<std::size_t> MotionCollector::add(MotionSource &source) noexcept
{
    if (adapter_count_ >= MAX_SOURCES)
    {
        return {core::StatusCode::Overflow, core::Source::Device};
    }
    adapters_[adapter_count_] = SourceAdapter{source};
    return adapter_count_++;
}

bool MotionCollector::within(core::TimePoint stamp, core::Duration stale,
                             core::TimePoint now) const noexcept
{
    if (now <= stamp)
    {
        return true;    // 时钟没前进或时间戳来自未来,不当成过期
    }
    return (now - stamp) <= stale;
}

core::Status MotionCollector::poll(core::TimePoint now) noexcept
{
    // 一体式源每拍只读一次,后面三个通道都从这次结果里切片
    for (std::size_t index = 0U; index < adapter_count_; ++index)
    {
        adapters_[index].begin(now);
    }

    MotionChannels fresh = MotionChannels::None;
    core::TimePoint newest{};

    // ---- 加速度 ----
    for (std::size_t index = 0U; index < source_count_; ++index)
    {
        const core::Result<TimedAxis<core::Mps2>> reading = sources_[index]->read_accel(now);
        if (reading.is_ok() && take(accel_, has_accel_, reading.value()))
        {
            fresh = fresh | MotionChannels::Accel;
        }
    }
    for (std::size_t index = 0U; index < adapter_count_; ++index)
    {
        const core::Result<TimedAxis<core::Mps2>> reading = adapters_[index].read_accel(now);
        if (reading.is_ok() && take(accel_, has_accel_, reading.value()))
        {
            fresh = fresh | MotionChannels::Accel;
        }
    }

    // ---- 角速度 ----
    for (std::size_t index = 0U; index < source_count_; ++index)
    {
        const core::Result<TimedAxis<core::Radps>> reading = sources_[index]->read_gyro(now);
        if (reading.is_ok() && take(gyro_, has_gyro_, reading.value()))
        {
            fresh = fresh | MotionChannels::Gyro;
        }
    }
    for (std::size_t index = 0U; index < adapter_count_; ++index)
    {
        const core::Result<TimedAxis<core::Radps>> reading = adapters_[index].read_gyro(now);
        if (reading.is_ok() && take(gyro_, has_gyro_, reading.value()))
        {
            fresh = fresh | MotionChannels::Gyro;
        }
    }

    // ---- 磁力计 ----
    for (std::size_t index = 0U; index < source_count_; ++index)
    {
        const core::Result<TimedAxis<core::uT>> reading = sources_[index]->read_mag(now);
        if (reading.is_ok() && take(mag_, has_mag_, reading.value()))
        {
            fresh = fresh | MotionChannels::Mag;
        }
    }
    for (std::size_t index = 0U; index < adapter_count_; ++index)
    {
        const core::Result<TimedAxis<core::uT>> reading = adapters_[index].read_mag(now);
        if (reading.is_ok() && take(mag_, has_mag_, reading.value()))
        {
            fresh = fresh | MotionChannels::Mag;
        }
    }

    // ---- 温度(从一体式源透传最新温度) ----
    bool has_temp = false;
    core::TimePoint temp_stamp{};
    for (std::size_t index = 0U; index < adapter_count_; ++index)
    {
        core::Cel candidate_temp{};
        core::TimePoint candidate_stamp{};
        if (adapters_[index].read_temperature(candidate_temp, candidate_stamp) &&
            (!has_temp || candidate_stamp > temp_stamp))
        {
            sample_.temperature = candidate_temp;
            temp_stamp = candidate_stamp;
            has_temp = true;
        }
    }

    // 过期的通道不算「新到」:值保留,但不再声称它新鲜
    if (has_accel_ && !within(accel_.timestamp, config_.accel_stale, now))
    {
        fresh = fresh & ~MotionChannels::Accel;
    }
    if (has_gyro_ && !within(gyro_.timestamp, config_.gyro_stale, now))
    {
        fresh = fresh & ~MotionChannels::Gyro;
    }
    if (has_mag_ && !within(mag_.timestamp, config_.mag_stale, now))
    {
        fresh = fresh & ~MotionChannels::Mag;
    }

    // 合并结果:只把「本次新到」的通道写进样本,其余保持上一次的值
    if (has_accel_)
    {
        sample_.accel = accel_.value;
        newest = accel_.timestamp > newest ? accel_.timestamp : newest;
    }
    if (has_gyro_)
    {
        sample_.gyro = gyro_.value;
        newest = gyro_.timestamp > newest ? gyro_.timestamp : newest;
    }
    if (has_mag_)
    {
        sample_.mag = mag_.value;
        newest = mag_.timestamp > newest ? mag_.timestamp : newest;
    }

    sample_.fresh = fresh;
    // 时间戳代表陀螺的年龄:姿态按陀螺积分,取三通道里最新的那个会让状态显得
    // 比它实际积分的数据更新,过期判断随之偏晚。陀螺缺失时退化为 newest。
    sample_.timestamp = has_gyro_ ? gyro_.timestamp : newest;
    // is_valid 只说「结构可用」:至少有一个通道读到过值。新鲜度由 fresh 表达,
    // 两者混在一起会让上层把「这一拍没有新陀螺」当成来源出错。
    sample_.is_valid = has_accel_ || has_gyro_ || has_mag_;

    return fresh == MotionChannels::None ? core::Status{core::StatusCode::NotReady,
                                                         core::Source::Device}
                                          : core::Ok;
}
}    // namespace unimux::device
