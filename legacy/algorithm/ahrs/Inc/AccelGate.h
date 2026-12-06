#ifndef ACCEL_GATE_H
#define ACCEL_GATE_H

#include <cmath>
#include <cstdint>

/*
 * 加速度门控:决定"这一帧的加速度可不可信"。四个后端(VQF / QuaternionEKF / 6D ESKF / Mahony)共用这一份,
 * 只有一份实现才能保证口径一致。
 *
 * 判据只有一条 —— 加速度模长的相对误差:
 *     | ‖a‖ - g | / g  <=  1/cosθ - 1
 * 它与姿态、与方向都无关,所以不存在"姿态被长期运动带偏后永久进不了门"的自锁(方向判据就是这么死的:
 * 拿滤波器自己的姿态当参考,实测循环工况 12.44° vs 模长判据 0.01°)。
 *
 * 门限用"等效倾角 θ"给值只是刻度:横向 a⊥ 造成的方向误差是 atan(a⊥/g),对模长的扰动是 1/cosθ-1,两者同源。
 * 同一条门限对不同方向的灵敏度差近十倍,调参时按这个看:
 *     沿重力(竖直)  a_v = ε·g     —— 12° 只要 0.22 m/s²
 *     垂直重力(平动) a⊥ = g·tanθ  —— 12° 要到 2.08 m/s²
 *
 * 迟滞:判为污染立即关门,要连续可信 trust_streak_s 才重新开门 —— 在信任与拒绝之间来回切会给滤波器
 * 内部的地球系低通注入瞬态,实测更差。
 *
 * 门控只管"喂不喂":不改量测噪声、不做降权、不碰零偏。重力参考是输入不是自学习,
 * 当地重力(含加速度计刻度)由 app 校准后给入。
 */

typedef struct Accel_Gate_Params
{
    bool enabled = true;                    // 关掉时 update() 恒返回 true,不做任何拦截
    float limit_angle_rad = 0.20943951f;    // 12°:等效倾角刻度,判据是模长相对误差
    float gravity_mps2 = 9.80665f;          // 当地重力参考:app 校准后给入
    float trust_streak_s = 0.3f;            // 迟滞:连续可信多久才重新开门 —— 短了会在扰动尾巴上提前开门,实测更差
    float min_accel_norm_mps2 = 1.0f;       // 模长下限:接近 0 时相对误差没意义
} Accel_Gate_Params_S;

class AccelGate
{
public:
    void set_params(const Accel_Gate_Params_S &params)
    {
        params_ = params;

        // 门限非正会让判据失效,重力还要当除数,判错并由上层决定是否继续用
        error_ = ((params_.limit_angle_rad <= 0.0f) || (params_.gravity_mps2 <= 0.0f) ||
                  (params_.trust_streak_s < 0.0f))
                     ? 1U
                     : 0U;
    }

    // 每帧一次,返回"这一帧的加速度可以喂给滤波器吗";内部推进迟滞并统计拒收比例
    bool update(float accel_norm_mps2, float dt_s)
    {
        total_count_++;
        if (!params_.enabled)
        {
            closed_ = false;
            return true;
        }

        if (!check_magnitude(accel_norm_mps2))
        {
            closed_ = true;
            trust_time_s_ = 0.0f;
            rejected_count_++;
            return false;
        }

        trust_time_s_ += dt_s;
        if (trust_time_s_ >= params_.trust_streak_s)
        {
            closed_ = false;
        }
        return !closed_;
    }

    [[nodiscard]] bool is_closed() const { return closed_; }
    [[nodiscard]] uint8_t get_error() const { return error_; }

    // 累计被判污染的帧占比,诊断用;实机调参主要看这个数
    [[nodiscard]] float get_reject_ratio() const
    {
        return (total_count_ == 0U) ? 0.0f : float(rejected_count_) / float(total_count_);
    }

private:
    // 对横向 a⊥:方向误差 = atan(a⊥/g),模长误差 = sqrt(1+(a⊥/g)²)-1 = 1/cosθ-1,两者同源
    [[nodiscard]] static float norm_error_from_angle(float limit_rad)
    {
        return (1.0f / std::cos(limit_rad)) - 1.0f;
    }

    [[nodiscard]] bool check_magnitude(float accel_norm) const
    {
        if (accel_norm < params_.min_accel_norm_mps2)
        {
            return false;
        }
        return std::fabs(accel_norm - params_.gravity_mps2) / params_.gravity_mps2 <=
               norm_error_from_angle(params_.limit_angle_rad);
    }

    Accel_Gate_Params_S params_;
    bool closed_ = false;
    float trust_time_s_ = 0.0f;
    uint32_t rejected_count_ = 0U;
    uint32_t total_count_ = 0U;
    uint8_t error_ = 0U;
};

#endif /* ACCEL_GATE_H */
