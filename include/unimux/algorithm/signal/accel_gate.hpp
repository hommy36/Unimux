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
 * @file accel_gate.hpp
 * @brief 提供加速度模长门控,决定这一拍的加速度是否可信。
 * @date 2026-12-06
 * @details 判据只有模长相对误差:模长与重力的差除以重力,不超过 1/cosθ 减 1,
 *          θ 是等效倾角刻度。对横向加速度 a⊥,方向误差是 atan(a⊥/g),
 *          模长误差是 1/cosθ 减 1,两者同源,所以用角度给门限更直观。
 * @note 判据与姿态无关,不会出现姿态被运动带偏后永远进不了门的自锁。
 *       代价是两个方向的灵敏度不同:12 度时沿重力只需 0.22 m/s²,
 *       垂直于重力要到 2.08 m/s²。这是模长判据的固有性质。
 * @note 迟滞:判为污染立即关门,连续可信 trust_streak_s 后才重新开门。
 *       门开关抖动会给估计器注入瞬态,实测比多关一会更差。
 * @note 只决定喂不喂,不改量测噪声、不做降权、不碰零偏。
 */
#pragma once
#include "unimux/core/assert.hpp"

#include <cmath>
#include <cstdint>

namespace unimux::algorithm
{
/**
 * @brief 加速度门控的配置
 */
struct AccelGateParams
{
    bool is_enabled{true};                ///< 关闭时 update 恒返回 true
    float gravity{9.80665f};              ///< 当地重力,单位 m/s²,由标定给入
    float limit_angle_rad{0.2094395f};    ///< 等效倾角刻度,默认 12 度
    float trust_streak_s{0.3f};           ///< 连续可信多久才重新开门,单位秒
    float min_norm{1.0f};                 ///< 模长下限,接近 0 时相对误差没有意义
};

/**
 * @brief 加速度模长门控
 */
struct AccelGate
{
    /**
     * @brief 用配置构造
     * @param params 配置
     * @note 构造时按倾角刻度预计算允许的相对误差上限。
     */
    explicit AccelGate(const AccelGateParams &params = {})
        : params_{params}
    {
        UNIMUX_ASSERT(std::isfinite(params_.gravity) && params_.gravity > 0.0f);
        UNIMUX_ASSERT(std::isfinite(params_.limit_angle_rad) &&
                      params_.limit_angle_rad > 0.0f &&
                      params_.limit_angle_rad < 1.5707963f);
        UNIMUX_ASSERT(std::isfinite(params_.trust_streak_s) &&
                      params_.trust_streak_s >= 0.0f);
        UNIMUX_ASSERT(std::isfinite(params_.min_norm) && params_.min_norm > 0.0f);

        max_relative_error_ = 1.0f / std::cos(params_.limit_angle_rad) - 1.0f;
    }

    /**
     * @brief 每拍调用一次,判断这一拍的加速度能否用于修正
     * @param accel_norm 加速度模长,单位 m/s²
     * @param dt 距上一拍的时长
     * @return true 表示可以用于修正
     * @note dt 非有限或非正时直接返回 false,且不计入任何计数。
     */
    bool update(float accel_norm, float dt)
    {
        if (!(std::isfinite(dt) && dt > 0.0f))
        {
            return false;
        }
        ++total_count_;

        if (!params_.is_enabled)
        {
            is_closed_ = false;
            return true;
        }

        if (!accept(accel_norm))
        {
            is_closed_ = true;
            trust_time_s_ = 0.0f;
            ++rejected_count_;
            return false;
        }

        if (is_closed_)
        {
            trust_time_s_ = std::fmin(trust_time_s_ + dt, params_.trust_streak_s);
            if (trust_time_s_ >= params_.trust_streak_s)
            {
                is_closed_ = false;
            }
        }

        if (is_closed_)
        {
            ++rejected_count_;
            return false;
        }
        return true;
    }

    /**
     * @brief 判断门是否开着
     * @return true 表示当前接受加速度
     */
    [[nodiscard]] bool is_open() const
    {
        return !is_closed_;
    }

    /**
     * @brief 读取实际拒收占比
     * @return 拒收帧数除总帧数,无样本时为 0
     * @note 包含扰动后的迟滞等待帧。
     */
    [[nodiscard]] float reject_ratio() const
    {
        return total_count_ == 0U
                   ? 0.0f
                   : static_cast<float>(rejected_count_) /
                         static_cast<float>(total_count_);
    }

    /**
     * @brief 回到开门状态并清空计数
     */
    void reset()
    {
        is_closed_ = false;
        trust_time_s_ = 0.0f;
        total_count_ = 0U;
        rejected_count_ = 0U;
    }

private:
    /**
     * @brief 判断模长是否落在允许的相对误差内
     * @param accel_norm 加速度模长
     * @return true 表示可信
     */
    [[nodiscard]] bool accept(float accel_norm) const
    {
        if (!std::isfinite(accel_norm) || accel_norm < params_.min_norm)
        {
            return false;
        }

        return std::fabs(accel_norm - params_.gravity) / params_.gravity <=
               max_relative_error_;
    }

    AccelGateParams params_;             ///< 配置副本
    float max_relative_error_{0.0f};     ///< 允许的相对误差上限
    bool is_closed_{false};              ///< 门是否关着
    float trust_time_s_{0.0f};           ///< 当前连续可信的累计时长
    uint32_t total_count_{0U};           ///< 累计调用次数
    uint32_t rejected_count_{0U};        ///< 累计拒收次数
};
}    // namespace unimux::algorithm
