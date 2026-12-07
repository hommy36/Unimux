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
 * @brief 定义 IMU 采样的数据形状与两种读取接口。
 * @date 2026-12-06
 * @details 一体式 IMU 用 MotionSource 一次事务读出全部通道;分体式装配用
 *          MotionChannelSource 按通道读,一颗纯磁力计只覆写 read_mag。
 *          两者通过 MotionSample 汇合,上层只面对一种数据形状。
 * @note 通道是否「新到」由 MotionSample::fresh 表达,与 is_valid 正交。
 */
#pragma once
#include "unimux/core/result.hpp"
#include "unimux/core/time.hpp"
#include "unimux/core/units.hpp"
#include <array>
#include <cstdint>

namespace unimux::device
{
/**
 * @brief 一帧采样里包含哪些通道
 * @note 用位掩码而不是三个 bool:合并、判空、传给滤波器都是一次位运算。
 */
enum class MotionChannels : std::uint8_t
{
    None = 0,     ///< 空集
    Accel = 1,    ///< 加速度通道
    Gyro = 2,     ///< 角速度通道
    Mag = 4,      ///< 磁力计通道
};

/**
 * @brief 求两个通道集合的并集
 * @param a 左集合
 * @param b 右集合
 * @return 并集
 */
[[nodiscard]] constexpr MotionChannels operator|(MotionChannels a, MotionChannels b) noexcept
{
    return static_cast<MotionChannels>(static_cast<std::uint8_t>(a) | static_cast<std::uint8_t>(b));
}

/**
 * @brief 求两个通道集合的交集
 * @param a 左集合
 * @param b 右集合
 * @return 交集
 */
[[nodiscard]] constexpr MotionChannels operator&(MotionChannels a, MotionChannels b) noexcept
{
    return static_cast<MotionChannels>(static_cast<std::uint8_t>(a) & static_cast<std::uint8_t>(b));
}

/**
 * @brief 求通道集合的补集
 * @param a 原集合
 * @return 补集
 */
[[nodiscard]] constexpr MotionChannels operator~(MotionChannels a) noexcept
{
    return static_cast<MotionChannels>(~static_cast<std::uint8_t>(a));
}

/**
 * @brief 判断集合里是否含某个通道
 * @param set 集合
 * @param what 要判断的通道
 * @return true 含
 * @return false 不含
 */
[[nodiscard]] constexpr bool has(MotionChannels set, MotionChannels what) noexcept
{
    return static_cast<std::uint8_t>(set & what) != 0U;
}

/**
 * @brief 单个通道的一次读数
 * @note 分体式传感器的各通道采样时刻不同,所以每个通道带自己的时间戳,
 *       不能塞进一个共享的 MotionSample 由驱动自己拼。
 * @tparam T 该通道的物理量类型
 */
template <class T>
struct TimedAxis
{
    std::array<T, 3> value{};       ///< 三轴读数
    core::TimePoint timestamp{};    ///< 这次读数的采样时刻
};

/**
 * @brief 一次 IMU 采样
 * @note 三轴用 std::array 加星型类型而不是 float[3]:加速度和陀螺仪形状相同,
 *       裸数组最容易在调用点传反,强类型能把这类错误挡在编译期。
 */
struct MotionSample
{
    std::array<core::Mps2, 3> accel{};      ///< 三轴加速度
    std::array<core::Radps, 3> gyro{};      ///< 三轴角速度
    std::array<core::uT, 3> mag{};          ///< 三轴磁感应强度
    core::Cel temperature{};                ///< 芯片温度
    core::TimePoint timestamp{};            ///< 这一帧的采样时刻

    /**
     * @brief 本次合并里新到的通道
     * @note 语义是「这一次新读到的」,不是「曾经有过」。
     *       这是让滤波器按各通道真实 ODR 更新的前提:磁力计 100 Hz 而采集 1 kHz 时,
     *       900 次采集里 mag 不在 fresh 里,就不会被以 1 kHz 重复喂给姿态估计。
     * @note 默认值正好覆盖一体式 6 轴驱动的行为,它们一行都不用改。
     */
    MotionChannels fresh{MotionChannels::Accel | MotionChannels::Gyro};

    /**
     * @brief 样本结构可用
     * @note 语义是「至少有一个通道读到过值」,与 fresh 正交:fresh 说这一拍新到,
     *       is_valid 说这份数据存在。驱动读失败或从未读到数据时为 false。
     *       上层据此区分来源出错与这一拍没有新数据。
     */
    bool is_valid{false};
};

/**
 * @brief 一体式 IMU:一次总线事务读出多个通道
 * @note 位置与加速度常在同一颗芯片里,一次事务给出的是时间对齐的一组读数,
 *       拆成三次独立读反而破坏时间一致性并多付总线事务。所以这个接口保留。
 * @note init 与 start 不在这里:初始化参数与数据就绪输出都是芯片专属的,
 *       由装配层直接操作具体驱动。
 */
class MotionSource
{
public:
    virtual ~MotionSource() = default;

    /**
     * @brief 阻塞读取一帧
     * @param now 调用方提供的时间,避免驱动依赖具体时钟实现
     * @return 成功时带样本;未初始化返回 NotInitialized;总线事务失败返回 PlatformError
     */
    [[nodiscard]] virtual core::Result<MotionSample> read(core::TimePoint now) noexcept = 0;

    /**
     * @brief 最近一帧是否在超时窗口内
     * @param now 当前时刻
     * @return true 表示在线
     */
    [[nodiscard]] virtual bool is_online(core::TimePoint now) const noexcept = 0;
};

/**
 * @brief 按通道读的 IMU 源,分体式装配用
 * @note 一颗纯磁力计只覆写 read_mag,一颗纯陀螺只覆写 read_gyro,其余沿用默认实现。
 *       这样加速度、角速度、磁力计分别来自不同芯片的形态才在框架里有位置。
 * @note 默认返回 Unsupported,与 CANPort 的 FD 接口是同一个风格:
 *       没有那个能力的后端不必写空实现。
 * @note 同步驱动与异步驱动都实现这个接口;区别在各自实现里,调用方不需要区分。
 */
class MotionChannelSource
{
public:
    virtual ~MotionChannelSource() = default;

    /**
     * @brief 读加速度
     * @param now 当前时刻,异步驱动可能忽略,用它自己记的采样时刻
     * @return 成功时带三轴与采样时刻
     */
    [[nodiscard]] virtual core::Result<TimedAxis<core::Mps2>> read_accel(core::TimePoint now) noexcept
    {
        (void)now;
        return {core::StatusCode::Unsupported, core::Source::Device};
    }

    /**
     * @brief 读角速度
     * @param now 当前时刻
     * @return 成功时带三轴与采样时刻
     */
    [[nodiscard]] virtual core::Result<TimedAxis<core::Radps>> read_gyro(core::TimePoint now) noexcept
    {
        (void)now;
        return {core::StatusCode::Unsupported, core::Source::Device};
    }

    /**
     * @brief 读磁力计
     * @param now 当前时刻
     * @return 成功时带三轴与采样时刻
     */
    [[nodiscard]] virtual core::Result<TimedAxis<core::uT>> read_mag(core::TimePoint now) noexcept
    {
        (void)now;
        return {core::StatusCode::Unsupported, core::Source::Device};
    }
};
}    // namespace unimux::device
