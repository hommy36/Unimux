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
 * @file dji_motor.hpp
 * @brief 提供大疆电机(C620/GM6020)的反馈解析与命令打包。
 * @date 2026-12-06
 * @details 一个命令帧承载 4 台电机的电流,所以单台电机只负责解析自己的反馈帧并保存
 *          目标电流,打包与发送由 DJIMotorBus 统一完成。
 * @note 大疆没有板载 PD,set_mit 用反馈现算软件 PD;没有使能帧,enable 只改本地标志。
 */
#pragma once
#include "unimux/core/latest_value.hpp"
#include "unimux/core/status.hpp"
#include "unimux/core/time.hpp"
#include "unimux/device/actuator/motor/motor.hpp"
#include "unimux/pal/ports/can.hpp"
#include <cstddef>
#include <cstdint>

namespace unimux::device
{
/**
 * @brief 大疆电机型号参数
 */
struct DJIMotorType
{
    std::uint16_t feedback_base;          ///< 反馈帧 ID 基址
    std::uint16_t command_id_low;         ///< ID 1 到 4 的命令帧 ID
    std::uint16_t command_id_high;        ///< ID 5 到 8 的命令帧 ID
    float reduction_ratio;                ///< 减速比
    float current_max_a;                  ///< 允许的最大电流,单位安
    float current_raw_max;                ///< 电流对应原始值的满量程
    float torque_constant_nm_per_a;       ///< 输出轴力矩常数,按电流折算
    std::uint8_t device_id_max{8U};       ///< 合法器件号上限,超过即视为未配置
    bool has_temperature{true};           ///< 反馈帧 DATA[6] 是否为温度
};

/// M3508 直连,不带减速箱;力矩常数按手册 A p.11 取 0.02 N·m/A
inline constexpr DJIMotorType M3508{0x200U, 0x200U, 0x1FFU, 1.0f, 20.0f, 16384.0f, 0.02f, 8U, true};
/// M3508 配 19.2:1 减速箱,力矩常数是减速后的 0.3 N·m/A
inline constexpr DJIMotorType M3508P19{0x200U, 0x200U, 0x1FFU, 19.2032f, 20.0f, 16384.0f, 0.3f, 8U, true};
/// M2006 配 36:1 减速箱;C610 反馈帧 DATA[6] 是空字节,没有温度
inline constexpr DJIMotorType M2006{0x200U, 0x200U, 0x1FFU, 36.0f, 10.0f, 10000.0f, 0.18f, 8U, false};
/// GM6020 云台电机,自带驱动器;合法器件号只有 1 到 7
inline constexpr DJIMotorType GM6020{0x204U, 0x1FEU, 0x2FEU, 1.0f, 3.0f, 16384.0f, 0.741f, 7U, true};

/**
 * @brief 单台大疆电机的配置
 */
struct DJIMotorConfig
{
    DJIMotorType type{M3508};                                     ///< 型号参数
    std::uint8_t device_id{1U};                                   ///< 器件号,1 到型号上限,决定反馈 ID 与命令槽位
    bool is_inverted{false};                                      ///< 是否反向,影响位置与电流的符号
    core::Duration online_timeout{core::ms{100}};    ///< 超过此时长没有新反馈判为离线
};

/**
 * @brief 单台大疆电机
 * @details 解析反馈帧、保存目标电流;命令帧由 DJIMotorBus 统一打包。
 */
class DJIMotor
{
public:
    /**
     * @brief 用配置构造
     * @param config 配置
     */
    explicit DJIMotor(const DJIMotorConfig &config) noexcept;

    /// 不可拷贝:内部按 ID 与总线登记
    DJIMotor(const DJIMotor &) = delete;
    DJIMotor &operator=(const DJIMotor &) = delete;

    /**
     * @brief 喂入一帧 CAN 数据
     * @param frame 收到的帧
     * @param now 收到帧的时刻
     * @return true 表示反馈帧 ID 匹配并已解析;false 表示不匹配,状态不变
     */
    bool feed(const pal::CANFrame &frame, core::TimePoint now) noexcept;

    /**
     * @brief 使能电机
     * @return 恒为 true
     * @note 大疆没有使能帧,这里只改本地标志;未使能时目标电流恒为 0。
     */
    bool enable() noexcept;

    /**
     * @brief 失能电机
     * @return 恒为 true
     * @note 只改本地标志,目标电流随即归零。
     */
    bool disable() noexcept;

    /**
     * @brief 设置目标电流
     * @param current_a 目标电流,单位安
     * @note 超出型号上限时钳位。
     */
    void set_current_a(float current_a) noexcept;

    /**
     * @brief 按力矩设置目标
     * @param torque 输出轴目标力矩
     * @return true 表示已折算成电流;false 表示型号未配置力矩常数
     */
    bool set_torque(core::Nm torque) noexcept;

    /**
     * @brief 软件 MIT:用反馈现算 PD 再折算成电流
     * @param position 目标位置,输出轴量
     * @param velocity 目标速度,输出轴量
     * @param torque 力矩前馈
     * @param kp 位置增益
     * @param kd 速度增益
     * @note 力矩为 Kp 乘位置误差加 Kd 乘速度误差加前馈。大疆没有板载 PD,
     *       所以必须用反馈现算。
     * @note 参数用强类型:这个接口允许被越过 Actuator 直接调用,位置与速度传反
     *       是这里最容易犯的错,靠类型在编译期挡住。
     */
    void set_mit(core::Rad position, core::Radps velocity, core::Nm torque,
                 float kp, float kd) noexcept;

    /**
     * @brief 读取转子侧多圈位置
     * @return 多圈角,由反馈逐帧累加,上电位置为 0
     */
    [[nodiscard]] core::Rad position_multi_turn() const noexcept;

    /**
     * @brief 读取最近一帧反馈
     * @return 统一格式的反馈结构
     */
    [[nodiscard]] MotorFeedback feedback() const noexcept;

    /**
     * @brief 读取反馈版本号
     * @return 每解析一帧新反馈加一
     */
    [[nodiscard]] std::uint32_t feedback_version() const noexcept;

    /**
     * @brief 判断电机是否在线
     * @param now 当前时刻
     * @return true 表示拿到过反馈且未超过 online_timeout
     */
    [[nodiscard]] bool is_online(core::TimePoint now) const noexcept;

    /**
     * @brief 读取使能标志
     * @return true 表示已使能
     */
    [[nodiscard]] bool is_enabled() const noexcept;

    /**
     * @brief 读取器件号
     * @return 配置里的器件号;超出型号上限时电机视为未配置
     */
    [[nodiscard]] std::uint8_t device_id() const noexcept;

    /**
     * @brief 读取反馈帧 ID
     * @return CAN ID
     */
    [[nodiscard]] std::uint16_t feedback_id() const noexcept;

    /**
     * @brief 读取本机所在的命令帧 ID
     * @return CAN ID
     */
    [[nodiscard]] std::uint16_t command_id() const noexcept;

    /**
     * @brief 读取组内槽位
     * @return 1 到 4
     */
    [[nodiscard]] std::uint8_t slot() const noexcept;

    /**
     * @brief 读取即将打包进命令帧的原始电流值
     * @return 已按型号满量程换算的整数值
     */
    [[nodiscard]] std::int16_t command_raw() const noexcept;

    /**
     * @brief 读取目标电流
     * @return 已钳位的目标电流,单位安
     */
    [[nodiscard]] float target_current_a() const noexcept;

private:
    struct Snapshot
    {
        MotorFeedback feedback{};
        float position_multi_turn_rad{0.0f};
        bool has_position{false};
    };

    DJIMotorConfig config_;           ///< 配置副本
    std::uint16_t feedback_id_{0U};    ///< 反馈帧 ID
    std::uint16_t command_id_{0U};     ///< 命令帧 ID
    std::uint8_t slot_{0U};            ///< 组内槽位,1 到 4

    core::LatestValue<Snapshot> snapshot_{};    ///< ISR 写、任务读的无锁反馈快照
    std::uint32_t feedback_version_{0U};        ///< 反馈版本号(仅在 feed 侧递增)
    float target_current_a_{0.0f};              ///< 目标电流

    float position_multi_turn_rad_{0.0f};    ///< 累计多圈位置(仅在 feed 侧更新)
    float last_position_rad_{0.0f};          ///< 上一帧单圈位置,用于展开
    bool has_position_{false};               ///< 是否收到过反馈

    bool is_enabled_{false};    ///< 使能标志
};

/**
 * @brief 大疆电机总线
 * @details 一个命令帧对应 4 台电机,按命令 ID 自动分组,最多 8 台。
 */
class DJIMotorBus
{
public:
    /**
     * @brief 绑定 CAN 端口
     * @param can CAN 端口,生命周期须覆盖本对象
     */
    explicit DJIMotorBus(pal::CANPort &can) noexcept;

    /// 不可拷贝:内部持有端口引用与电机登记
    DJIMotorBus(const DJIMotorBus &) = delete;
    DJIMotorBus &operator=(const DJIMotorBus &) = delete;

    /**
     * @brief 注册一台电机
     * @param motor 电机对象,生命周期须覆盖本对象
     * @return 成功返回 Ok;ID 越界返回 InvalidArgument;
     *         组内槽位冲突返回 Busy;超过 8 台返回 Overflow
     */
    [[nodiscard]] core::Status add(DJIMotor &motor) noexcept;

    /**
     * @brief 按命令 ID 分组打包并发送
     * @return 任一帧失败时返回第一个失败状态;其余帧仍会尝试发出
     */
    [[nodiscard]] core::Status send() noexcept;

    /**
     * @brief 已注册的电机数
     * @return 电机数
     */
    [[nodiscard]] std::size_t count() const noexcept;

private:
    /**
     * @brief 一台已注册电机的登记项
     */
    struct Entry
    {
        DJIMotor *motor{nullptr};       ///< 电机对象
        std::uint16_t command_id{0U};    ///< 所在命令帧 ID
        std::uint8_t slot{0U};           ///< 帧内槽位
    };

    pal::CANPort &can_;        ///< CAN 端口
    Entry entries_[8]{};       ///< 电机登记表
    std::size_t count_{0U};    ///< 已注册电机数
};
}    // namespace unimux::device
