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
 * @brief unimux 库文件:include/unimux/algorithm/planner/motion.hpp
================================================================================
 */
#pragma once
#include "unimux/algorithm/math/math.hpp"
#include "unimux/core/assert.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

// 一维运动规划的基础定义:状态、约束、求解状态、分段恒 jerk 内核、限变化率。
// 本文件不生成任何轨迹形状,只提供轨迹对象共用的词汇和最小运动学工具。
namespace unimux::algorithm
{
// 某一时刻的完整运动状态。位置单位随机构而定,平移为 m,旋转为 rad。
struct MotionState
{
    float position{0.0f};
    float velocity{0.0f};
    float acceleration{0.0f};
};

// 采样输出。jerk 是段的属性,不参与状态的连续性判断。
struct MotionSample
{
    MotionState state{};
    float jerk{0.0f};
};

// 速度与加速度约束。Jerk 约束单独定义,避免梯形算法收到用不上的字段。
struct KinematicLimits
{
    float max_velocity{0.0f};
    float max_acceleration{0.0f};
};

struct JerkLimits
{
    float max_velocity{0.0f};
    float max_acceleration{0.0f};
    float max_jerk{0.0f};
};

// 允许的位置区间,只在刹停和在线重规划时检查。
struct MotionRange
{
    float min_position{0.0f};
    float max_position{0.0f};
};

// 轨迹求解结果。属于数学求解状态,不是设备故障码。
enum class PlanStatus : std::uint8_t
{
    Ok,                     // 求解成功
    InvalidArgument,        // 参数非有限、上限非正、时长非正
    UnsupportedBoundary,    // 该轨迹明确不支持这组边界
    Infeasible,             // 数学上做不到,例如初速度过大刹不住
    NumericalFailure        // 有限输入但中间计算溢出或失去精度
};

// 恒 jerk 段。只存起点和 jerk,终点由公式推出,不重复保存。
struct ConstantJerkSegment
{
    float duration{0.0f};
    float start_displacement{0.0f};
    float start_velocity{0.0f};
    float start_acceleration{0.0f};
    float jerk{0.0f};
};

// 固定容量的分段恒 jerk 轨迹内核。梯形用 3 段,S 曲线用 7 段。
// 保证段内公式正确、段间位置与速度连续;不保证加速度连续,也不保证 jerk 有界。
template <std::size_t Capacity>
class PiecewiseTrajectory
{
    static_assert(Capacity > 0U, "至少要有一段");

public:
    static constexpr std::size_t capacity = Capacity;

    // 设置起点并清空所有段。起点非有限时轨迹保持无效。
    void reset(const MotionState &initial) noexcept
    {
        initial_ = initial;
        count_ = 0U;
        duration_ = 0.0f;
        is_valid_ = std::isfinite(initial.position) && std::isfinite(initial.velocity) &&
                    std::isfinite(initial.acceleration);
    }

    // 追加一段。start_acceleration 由轨迹构造者给出:梯形允许跳变,S 曲线必须连续。
    // 零时长段直接跳过。容量不足、参数非有限或累加溢出返回 false 且不修改。
    bool append(float duration, float start_acceleration, float jerk) noexcept
    {
        if (!is_valid_ || count_ >= Capacity || !std::isfinite(duration) || duration < 0.0f ||
            !std::isfinite(start_acceleration) || !std::isfinite(jerk))
        {
            return false;
        }
        if (duration == 0.0f)
        {
            return true;
        }

        const float total = duration_ + duration;
        if (!std::isfinite(total))
        {
            return false;
        }

        ConstantJerkSegment segment{};
        segment.duration = duration;
        segment.start_acceleration = start_acceleration;
        segment.jerk = jerk;

        if (count_ == 0U)
        {
            segment.start_displacement = initial_.position;
            segment.start_velocity = initial_.velocity;
        }
        else
        {
            const ConstantJerkSegment &previous = segments_[count_ - 1U];
            const float t = previous.duration;
            const float t2 = t * t;
            segment.start_displacement =
                previous.start_displacement + previous.start_velocity * t +
                0.5f * previous.start_acceleration * t2 + previous.jerk * t2 * t / 6.0f;
            segment.start_velocity = previous.start_velocity + previous.start_acceleration * t +
                                     0.5f * previous.jerk * t2;
        }

        if (!std::isfinite(segment.start_displacement) || !std::isfinite(segment.start_velocity))
        {
            return false;
        }

        segments_[count_] = segment;
        ++count_;
        duration_ = total;
        return true;
    }

    // 纯查询。时间被截断到 [0, duration_]:区间外返回边界状态和零 jerk。
    [[nodiscard]] MotionSample sample(float time) const noexcept
    {
        if (!is_valid_ || !std::isfinite(time))
        {
            return invalid_sample();
        }
        if (count_ == 0U)
        {
            return MotionSample{initial_, 0.0f};
        }
        if (time < 0.0f)
        {
            return MotionSample{initial_, 0.0f};
        }
        if (time >= duration_)
        {
            MotionSample out = evaluate(segments_[count_ - 1U], segments_[count_ - 1U].duration);
            out.jerk = 0.0f;
            return out;
        }

        // 阶段边界取右侧段,保证加速度和 jerk 在切换点的定义唯一。
        float local = time;
        for (std::size_t i = 0U; i < count_; ++i)
        {
            const ConstantJerkSegment &segment = segments_[i];
            if (local < segment.duration)
            {
                return evaluate(segment, local);
            }
            local -= segment.duration;
        }

        MotionSample out = evaluate(segments_[count_ - 1U], segments_[count_ - 1U].duration);
        out.jerk = 0.0f;
        return out;
    }

    [[nodiscard]] MotionState end_state() const noexcept
    {
        if (!is_valid_)
        {
            const float nan = std::numeric_limits<float>::quiet_NaN();
            return MotionState{nan, nan, nan};
        }
        if (count_ == 0U)
        {
            return initial_;
        }
        return sample(duration_).state;
    }

    [[nodiscard]] float duration() const noexcept
    {
        return duration_;
    }
    [[nodiscard]] std::size_t segment_count() const noexcept
    {
        return count_;
    }
    [[nodiscard]] bool is_valid() const noexcept
    {
        return is_valid_;
    }

    [[nodiscard]] static MotionSample invalid_sample() noexcept
    {
        const float nan = std::numeric_limits<float>::quiet_NaN();
        return MotionSample{MotionState{nan, nan, nan}, nan};
    }

private:
    [[nodiscard]] static MotionSample evaluate(const ConstantJerkSegment &segment,
                                               float local_time) noexcept
    {
        const float t = local_time;
        const float t2 = t * t;
        const float t3 = t2 * t;

        MotionSample out{};
        out.state.position = segment.start_displacement + segment.start_velocity * t +
                             0.5f * segment.start_acceleration * t2 + segment.jerk * t3 / 6.0f;
        out.state.velocity =
            segment.start_velocity + segment.start_acceleration * t + 0.5f * segment.jerk * t2;
        out.state.acceleration = segment.start_acceleration + segment.jerk * t;
        out.jerk = segment.jerk;
        return out;
    }

    std::array<ConstantJerkSegment, Capacity> segments_{};
    MotionState initial_{};
    std::size_t count_{0U};
    float duration_{0.0f};
    bool is_valid_{false};
};

// 连续标量指令的限变化率。限制每秒变化量,不限制幅值。
// 非有限输入或非正 dt 返回 NaN,内部状态不变。
class RateLimiter
{
public:
    explicit RateLimiter(float max_rate, float initial = 0.0f) noexcept
        : max_rate_{max_rate}, value_{initial}
    {
        UNIMUX_ASSERT(std::isfinite(max_rate) && max_rate > 0.0f);
        UNIMUX_ASSERT(std::isfinite(initial));
    }

    float update(float target, float dt) noexcept
    {
        if (!std::isfinite(target) || !std::isfinite(dt) || dt <= 0.0f)
        {
            return std::numeric_limits<float>::quiet_NaN();
        }

        const float max_step = max_rate_ * dt;
        const float delta = target - value_;
        if (!std::isfinite(max_step) || !std::isfinite(delta))
        {
            return std::numeric_limits<float>::quiet_NaN();
        }

        const float candidate = value_ + clamp(delta, -max_step, max_step);
        if (!std::isfinite(candidate))
        {
            return std::numeric_limits<float>::quiet_NaN();
        }

        value_ = candidate;
        return value_;
    }

    void reset(float value) noexcept
    {
        UNIMUX_ASSERT(std::isfinite(value));
        value_ = value;
    }

    void set_max_rate(float max_rate) noexcept
    {
        UNIMUX_ASSERT(std::isfinite(max_rate) && max_rate > 0.0f);
        max_rate_ = max_rate;
    }

    [[nodiscard]] float value() const noexcept
    {
        return value_;
    }
    [[nodiscard]] float max_rate() const noexcept
    {
        return max_rate_;
    }

private:
    float max_rate_;
    float value_;
};
}    // namespace unimux::algorithm
