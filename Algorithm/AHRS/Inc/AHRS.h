#ifndef AHRS_H
#define AHRS_H

#include <cstdint>
#include <variant>

// AHRS 层的状态码。刻意不用 CMSIS-DSP 的 arm_status:那会把 arm_math.h 拖进纯算法的 VQF 路径,
// 而 arm_math.h 自带的 PI 宏会和 VQF 自己的 PI 撞车。以 QuaternionEKF 为内核的实现内部仍用 arm_status,
// 只在 get_status() 出口映射过来。
// 定义放在包装层:四个实现头只对它做前置声明,不包含本文件(本文件要包含它们,会成环);
// 枚举值只有各自的 .cpp 用得到,那里再包含本文件。
enum class AHRS_Status : int8_t
{
    Ok = 0,             // 正常
    ArgumentError = -1, // 入参非法(空指针、dt 越界等)
    NanInf = -2,        // 输入含 NaN 或 Inf
};

#include "AHRS_6D_ESKF.h"
#include "AHRS_Mahony.h"
#include "AHRS_QuaternionEKF.h"
#include "AHRS_VQF.h"

// 姿态解算包装层:按配置类型静态选算法,构造即定。
// 四个后端:QuaternionEKF / VQF / 6D ESKF / Mahony。
// 只暴露三个实现的交集方法,方法集由 std::visit 在编译期强制对齐;
// 独有接口(门控诊断等)走 as<T>() 取具体指针。
class AHRS
{
public:
    AHRS(const AHRS_QuaternionEKF_Config_S &cfg)
        : impl_(std::in_place_type<AHRS_QuaternionEKF>, cfg) {}
    AHRS(const AHRS_VQF_Config_S &cfg)
        : impl_(std::in_place_type<AHRS_VQF>, cfg) {}
    AHRS(const AHRS_6D_ESKF_Config_S &cfg)
        : impl_(std::in_place_type<AHRS_6D_ESKF>, cfg) {}
    AHRS(const AHRS_Mahony_Config_S &cfg)
        : impl_(std::in_place_type<AHRS_Mahony>, cfg) {}

    bool init()
    {return std::visit([](auto &ahrs){return ahrs.init(); }, impl_); }

    bool update(const float gyro[3], const float accel[3], float dt)
    {return std::visit([gyro, accel, dt](auto &ahrs){return ahrs.update(gyro, accel, dt); }, impl_); }

    void set_yaw(float yaw)                     // 重设偏航 单位 rad
    {std::visit([yaw](auto &ahrs){ahrs.set_yaw(yaw); }, impl_); }

    void get_quaternion(float out[4]) const     // [w, x, y, z]
    {std::visit([out](const auto &ahrs){ahrs.get_quaternion(out); }, impl_); }

    [[nodiscard]] float get_yaw() const
    {return std::visit([](const auto &ahrs){return ahrs.get_yaw(); }, impl_); }

    [[nodiscard]] float get_roll() const
    {return std::visit([](const auto &ahrs){return ahrs.get_roll(); }, impl_); }

    [[nodiscard]] float get_pitch() const
    {return std::visit([](const auto &ahrs){return ahrs.get_pitch(); }, impl_); }

    [[nodiscard]] float get_yaw_deg() const
    {return std::visit([](const auto &ahrs){return ahrs.get_yaw_deg(); }, impl_); }

    [[nodiscard]] float get_roll_deg() const
    {return std::visit([](const auto &ahrs){return ahrs.get_roll_deg(); }, impl_); }

    [[nodiscard]] float get_pitch_deg() const
    {return std::visit([](const auto &ahrs){return ahrs.get_pitch_deg(); }, impl_); }

    [[nodiscard]] bool is_ready() const
    {return std::visit([](const auto &ahrs){return ahrs.is_ready(); }, impl_); }

    [[nodiscard]] AHRS_Status get_status() const
    {return std::visit([](const auto &ahrs){return ahrs.get_status(); }, impl_); }

    template <typename T> T *as() { return std::get_if<T>(&impl_); }

private:
    std::variant<AHRS_QuaternionEKF, AHRS_VQF, AHRS_6D_ESKF, AHRS_Mahony> impl_;
};

#endif
