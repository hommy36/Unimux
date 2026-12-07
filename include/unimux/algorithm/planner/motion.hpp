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
 * @file motion.hpp
 * @brief 提供一维运动规划的基础定义:状态、约束、求解状态、分段恒 jerk 内核、限变化率。
 * @date 2026-12-06
 * @details 本文件不生成任何轨迹形状,只提供轨迹对象共用的词汇和最小运动学工具。
 *          位置单位随机构而定,平移为米,旋转为弧度。
 */
#pragma once
#include "unimux/algorithm/math/math.hpp"
#include "unimux/core/assert.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace unimux::algorithm
{
/**
 * @brief 某一时刻的完整运动状态
 */
struct MotionState
{
    float position{0.0f};        ///< 位置
    float velocity{0.0f};        ///< 速度
    float acceleration{0.0f};    ///< 加速度
};

/**
 * @brief 一次采样输出
 * @note jerk 是段的属性,不参与状态的连续性判断。
 */
struct MotionSample
{
    MotionState state{};    ///< 该时刻的运动状态
    float jerk{0.0f};       ///< 该时刻所在段的 jerk
};

/**
 * @brief 速度与加速度约束
 */
struct KinematicLimits
{
    float max_velocity{0.0f};        ///< 速度上限的绝对值
    float max_acceleration{0.0f};    ///< 加速度上限的绝对值
};

/**
 * @brief 在速度与加速度之上再加 jerk 约束
 * @note 与 KinematicLimits 分开定义,避免梯形算法收到用不上的字段。
 */
struct JerkLimits
{
    float max_velocity{0.0f};        ///< 速度上限的绝对值
    float max_acceleration{0.0f};    ///< 加速度上限的绝对值
    float max_jerk{0.0f};            ///< jerk 上限的绝对值
};

/**
 * @brief 允许的位置区间
 * @note 只在刹停和在线重规划时检查。
 */
struct MotionRange
{
    float min_position{0.0f};    ///< 位置下界
    float max_position{0.0f};    ///< 位置上界
};

/**
 * @brief 轨迹求解结果
 * @note 属于数学求解状态,不是设备故障码。
 */
enum class PlanStatus : std::uint8_t
{
    Ok,                     ///< 求解成功
    InvalidArgument,        ///< 参数非有限、上限非正或时长非正
    UnsupportedBoundary,    ///< 该轨迹明确不支持这组边界
    Infeasible,             ///< 数学上做不到,例如初速度过大刹不住
    NumericalFailure        ///< 有限输入但中间计算溢出或失去精度
};

/**
 * @brief 一段恒 jerk 的轨迹
 * @note 只存起点和 jerk,终点由公式推出,不重复保存。
 */
struct ConstantJerkSegment
{
    float duration{0.0f};               ///< 本段时长
    float start_displacement{0.0f};     ///< 段起点的位移
    float start_velocity{0.0f};         ///< 段起点的速度
    float start_acceleration{0.0f};     ///< 段起点的加速度
    float jerk{0.0f};                   ///< 本段的 jerk
};

/**
 * @brief 固定容量的分段恒 jerk 轨迹内核
 * @tparam Capacity 段数上限,梯形用 3 段,S 曲线用 7 段
 * @details 保证段内公式正确、段间位置与速度连续;
 *          不保证加速度连续,也不保证 jerk 有界。
 */
template <std::size_t Capacity>
class PiecewiseTrajectory
{
    static_assert(Capacity > 0U, "至少要有一段");

public:
    static constexpr std::size_t capacity = Capacity;    ///< 段数上限

    /**
     * @brief 设置起点并清空所有段
     * @param initial 起始状态
     * @note 起点含非有限分量时轨迹保持无效。
     */
    void reset(const MotionState &initial) noexcept
    {
        initial_ = initial;
        count_ = 0U;
        duration_ = 0.0f;
        is_valid_ = std::isfinite(initial.position) && std::isfinite(initial.velocity) &&
                    std::isfinite(initial.acceleration);
    }

    /**
     * @brief 追加一段
     * @param duration 段时长,为 0 时直接跳过
     * @param start_acceleration 段起点的加速度
     * @param jerk 本段的 jerk
     * @return true 表示已追加;容量不足、参数非有限或累加溢出时返回 false 且不修改
     * @note start_acceleration 由轨迹构造者给出:梯形允许跳变,S 曲线必须连续。
     */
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

    /**
     * @brief 在给定时刻采样
     * @param time 相对轨迹起点的时间,单位秒
     * @return 采样结果;轨迹无效或时间非有限时返回无效样本
     * @note 纯查询。时间被截断到 0 与总时长之间:区间外返回边界状态和零 jerk。
     *       阶段边界取右侧段,保证加速度和 jerk 在切换点的定义唯一。
     */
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

    /**
     * @brief 读取终点状态
     * @return 终点状态;轨迹无效时三个分量都是 NaN,没有段时返回起点
     */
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

    /**
     * @brief 读取总时长
     * @return 各段时长之和
     */
    [[nodiscard]] float duration() const noexcept
    {
        return duration_;
    }

    /**
     * @brief 读取已追加的段数
     * @return 段数
     */
    [[nodiscard]] std::size_t segment_count() const noexcept
    {
        return count_;
    }

    /**
     * @brief 轨迹是否可用
     * @return true 表示起点有限
     */
    [[nodiscard]] bool is_valid() const noexcept
    {
        return is_valid_;
    }

    /**
     * @brief 构造一个各分量都为 NaN 的样本
     * @return 无效样本
     */
    [[nodiscard]] static MotionSample invalid_sample() noexcept
    {
        const float nan = std::numeric_limits<float>::quiet_NaN();
        return MotionSample{MotionState{nan, nan, nan}, nan};
    }

private:
    /**
     * @brief 在单段内按局部时间求值
     * @param segment 目标段
     * @param local_time 段内的局部时间
     * @return 该时刻的状态与 jerk
     */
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

    std::array<ConstantJerkSegment, Capacity> segments_{};    ///< 各段数据
    MotionState initial_{};                                   ///< 轨迹起点
    std::size_t count_{0U};                                   ///< 已追加的段数
    float duration_{0.0f};                                    ///< 总时长
    bool is_valid_{false};                                    ///< 起点是否有效
};

/**
 * @brief 连续标量指令的限变化率
 * @details 限制每秒变化量,不限制幅值。
 */
class RateLimiter
{
public:
    /**
     * @brief 用最大变化率与初值构造
     * @param max_rate 每秒允许的最大变化量,必须为正
     * @param initial 初始输出值
     */
    explicit RateLimiter(float max_rate, float initial = 0.0f) noexcept
        : max_rate_{max_rate}, value_{initial}
    {
        UNIMUX_ASSERT(std::isfinite(max_rate) && max_rate > 0.0f);
        UNIMUX_ASSERT(std::isfinite(initial));
    }

    /**
     * @brief 推进一拍
     * @param target 目标值
     * @param dt 距上一拍的时长,必须为正
     * @return 限制后的输出;任一输入非有限或 dt 非正时返回 NaN,内部状态不变
     */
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

    /**
     * @brief 复位输出值
     * @param value 新的输出值
     */
    void reset(float value) noexcept
    {
        UNIMUX_ASSERT(std::isfinite(value));
        value_ = value;
    }

    /**
     * @brief 修改最大变化率
     * @param max_rate 每秒允许的最大变化量,必须为正
     */
    void set_max_rate(float max_rate) noexcept
    {
        UNIMUX_ASSERT(std::isfinite(max_rate) && max_rate > 0.0f);
        max_rate_ = max_rate;
    }

    /**
     * @brief 读取当前输出
     * @return 输出值
     */
    [[nodiscard]] float value() const noexcept
    {
        return value_;
    }

    /**
     * @brief 读取最大变化率
     * @return 每秒允许的最大变化量
     */
    [[nodiscard]] float max_rate() const noexcept
    {
        return max_rate_;
    }

private:
    float max_rate_;      ///< 每秒允许的最大变化量
    float value_;         ///< 当前输出值
};
}    // namespace unimux::algorithm
