#pragma once
#include "result.hpp"
#include "time.hpp"
#include "units.hpp"
#include <array>
#include <cstdint>

namespace unimux::device
{
// 一次 IMU 采样。单位由字段类型携带,换算在驱动内完成。
// 三轴用 std::array<强类型,3> 而不是 float[3]:加速度和陀螺仪形状相同,
// 裸数组最容易在调用点传反,强类型能把这类错误挡在编译期。
struct IMUSample
{
    std::array<core::Mps2, 3> accel{};
    std::array<core::Radps, 3> gyro{};
    core::Cel temperature{};
    core::TimePoint timestamp{};
    bool is_valid{false};
};

// 旋转测量能力的最小接口。姿态估计只依赖它,不关心具体芯片。
// init 不在这里:初始化参数是芯片专属的,由装配层直接操作具体驱动。
class IMUSource
{
public:
    virtual ~IMUSource() = default;

    // 阻塞读取一帧。now 由调用方提供,避免驱动依赖具体时钟实现。
    // 成功时带样本;未初始化返回 NotInitialized,总线事务失败返回 PlatformError。
    [[nodiscard]] virtual core::Result<IMUSample> read(core::TimePoint now) noexcept = 0;

    // 最近一帧是否在超时窗口内。
    [[nodiscard]] virtual bool is_online(core::TimePoint now) const noexcept = 0;
};
}    // namespace unimux::device
