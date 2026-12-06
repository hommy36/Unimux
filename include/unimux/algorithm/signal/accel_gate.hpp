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
 * @brief unimux 库文件:include/unimux/algorithm/signal/accel_gate.hpp
================================================================================
 */
#pragma once
#include "unimux/core/assert.hpp"

#include <cmath>
#include <cstdint>

// 加速度门控:判断这一拍的加速度模长是否可信,决定要不要喂给姿态估计器。
//
// 判据只有模长相对误差:
//     | ‖a‖ - g | / g <= 1/cosθ - 1
// θ 是"等效倾角"刻度。对横向加速度 a⊥,方向误差是 atan(a⊥/g),
// 模长误差是 1/cosθ - 1,两者同源,所以用角度给门限更直观。
//
// 判据与姿态无关,不会出现"姿态被运动带偏后永远进不了门"的自锁。
// 代价是两个方向的灵敏度不同:12° 时沿重力只需 0.22 m/s²,
// 垂直重力要到 2.08 m/s²。这是模长判据的固有性质。
//
// 迟滞:判为污染立即关门,连续可信 trust_streak_s 后才重新开门。
// 门开关抖动会给估计器注入瞬态,实测比多关一会更差。
//
// 只决定"喂不喂",不改量测噪声、不做降权、不碰零偏。
namespace unimux::algorithm
{
struct AccelGateParams
{
    bool is_enabled{true};                // 关闭时 update 恒返回 true
    float gravity{9.80665f};              // 当地重力,m/s²,由标定给入
    float limit_angle_rad{0.2094395f};    // 12°:等效倾角刻度
    float trust_streak_s{0.3f};           // 连续可信多久才重开门
    float min_norm{1.0f};                 // 模长下限,接近 0 时相对误差没意义
};

struct AccelGate
{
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

    // 每拍调用一次。返回 true 表示这一拍的加速度可以用于修正。
    // dt 非法(非有限或非正)时直接返回 false,且不计入任何计数。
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

    [[nodiscard]] bool is_open() const
    {
        return !is_closed_;
    }

    // 实际拒收帧占比,包含扰动后的迟滞等待帧
    [[nodiscard]] float reject_ratio() const
    {
        return total_count_ == 0U
                   ? 0.0f
                   : static_cast<float>(rejected_count_) /
                         static_cast<float>(total_count_);
    }

    void reset()
    {
        is_closed_ = false;
        trust_time_s_ = 0.0f;
        total_count_ = 0U;
        rejected_count_ = 0U;
    }

private:
    [[nodiscard]] bool accept(float accel_norm) const
    {
        if (!std::isfinite(accel_norm) || accel_norm < params_.min_norm)
        {
            return false;
        }

        return std::fabs(accel_norm - params_.gravity) / params_.gravity <=
               max_relative_error_;
    }

    AccelGateParams params_;
    float max_relative_error_{0.0f};
    bool is_closed_{false};
    float trust_time_s_{0.0f};
    uint32_t total_count_{0U};
    uint32_t rejected_count_{0U};
};
}    // namespace unimux::algorithm
