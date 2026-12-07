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
 * @file robostride_motor.hpp
 * @brief 提供灵足时代关节电机的私有 CAN 协议实现。
 * @date 2026-12-06
 * @details 扩展帧,1 Mbps。运控帧里位置按正负 4π 归一化,速度与力矩按型号量程,
 *          Kp 与 Kd 也按型号量程。力矩前馈放在 29 位 ID 的 bit23 到 bit8,
 *          数据区只放位置、速度、Kp、Kd。
 * @note 灵足 EL05 与 RS 系列的力矩前馈在帧 ID 里而不是数据区,这与其它厂商相反。
 */
#pragma once
#include "unimux/core/status.hpp"
#include "unimux/core/time.hpp"
#include "unimux/core/units.hpp"
#include "unimux/pal/ports/can.hpp"
#include <cstdint>

namespace unimux::device
{
/**
 * @brief 灵足关节电机型号参数
 * @note 四个量程决定编解码比例,必须与型号手册一致。位置量程全系都是 4π,不在本表里。
 * @note 灵足四本手册只覆盖 EL05、RS00、RS00CANFD 三个型号,没有其它型号的参数表。
 */
struct RoboStrideMotorType
{
    float torque_max_nm;         ///< 力矩量程,单位牛米
    float velocity_max_radps;    ///< 速度量程,单位弧度每秒
    float kp_max;                ///< 位置增益量程
    float kd_max;                ///< 速度增益量程
};

/// EL05:手册给 ±6 Nm、±50 rad/s、Kp 0~500、Kd 0~5
inline constexpr RoboStrideMotorType EL05{6.0f, 50.0f, 500.0f, 5.0f};
/// RS00:手册给 ±14 Nm、±33 rad/s、Kp 0~500、Kd 0~5
inline constexpr RoboStrideMotorType RS00{14.0f, 33.0f, 500.0f, 5.0f};
/// RS00CANFD:量程与 RS00 相同,但走 CANFD 5 Mbps;本驱动只发 CAN 2.0 帧,用它之前要先加 CANFD 支持
inline constexpr RoboStrideMotorType RS00CANFD{14.0f, 33.0f, 500.0f, 5.0f};

/**
 * @brief 灵足关节电机的配置
 * @note type 是型号量程,决定编解码比例;手册给的值见 EL05 / RS00 / RS00CANFD。
 */
struct RoboStrideMotorConfig
{
    RoboStrideMotorType type{EL05};                                   ///< 型号参数
    std::uint8_t device_id{0x7FU};                                    ///< 命令帧 ID
    std::uint8_t master_id{0xFDU};                                    ///< 反馈帧 ID
    core::Duration online_timeout{std::chrono::milliseconds{100}};    ///< 超过此时长没有新反馈判为离线
    bool is_inverted{false};                                          ///< 是否反向,影响位置与力矩的符号
};

/**
 * @brief 灵足关节电机的反馈
 */
struct RoboStrideMotorFeedback
{
    float position_rad{};          ///< 位置,单位弧度
    float velocity_radps{};        ///< 速度,单位弧度每秒
    float torque_nm{};             ///< 力矩,单位牛米
    float temperature_c{};         ///< 温度,单位摄氏度
    std::uint8_t mode{0U};         ///< 工作模式,0 复位,1 标定,2 运行
    /// 故障字:bit0 欠压,bit1 驱动,bit2 过温,bit3 编码器,bit4 堵转,bit5 未标定
    std::uint8_t fault{0U};
    core::TimePoint timestamp{};    ///< 这一帧对应的采样时刻
    bool is_valid{};                ///< 本帧是否有效
};

/**
 * @brief 灵足时代关节电机
 */
class RoboStrideMotor
{
public:
    static constexpr float POSITION_MAX_RAD = 12.57f;    ///< 位置编码满量程,即 4π,全系一致

    /**
     * @brief 绑定 CAN 端口并配置
     * @param can CAN 端口,生命周期须覆盖本对象
     * @param config 配置
     */
    explicit RoboStrideMotor(pal::CANPort &can, const RoboStrideMotorConfig &config) noexcept;

    /// 不可拷贝:内部持有端口引用与命令状态
    RoboStrideMotor(const RoboStrideMotor &) = delete;
    RoboStrideMotor &operator=(const RoboStrideMotor &) = delete;

    /**
     * @brief 发送使能命令
     * @return CAN 发送状态
     */
    [[nodiscard]] core::Status enable() noexcept;

    /**
     * @brief 发送失能命令
     * @return CAN 发送状态
     */
    [[nodiscard]] core::Status disable() noexcept;

    /**
     * @brief 发送清故障命令
     * @return CAN 发送状态
     */
    [[nodiscard]] core::Status clear_fault() noexcept;

    /**
     * @brief 发送置零命令,把当前位置记作零点
     * @return CAN 发送状态
     */
    [[nodiscard]] core::Status set_zero() noexcept;

    /**
     * @brief 缓存 MIT 目标
     * @param position 目标位置
     * @param velocity 目标速度
     * @param torque 力矩前馈,编码后放在帧 ID 里
     * @param kp 位置增益
     * @param kd 速度增益
     * @note 位置、速度、Kp、Kd 在数据区,力矩在 ID 的 bit23 到 bit8。
     * @note 参数用强类型:这个接口允许被越过 Actuator 直接调用,位置与速度传反
     *       是这里最容易犯的错,靠类型在编译期挡住。
     */
    void set_mit(core::Rad position, core::Radps velocity, core::Nm torque,
                 float kp, float kd) noexcept;

    /**
     * @brief 只给力矩
     * @param torque 目标力矩
     * @return 恒为 true
     * @note 等价于 Kp 与 Kd 都为 0 的 MIT。
     */
    bool set_torque(core::Nm torque) noexcept;

    /**
     * @brief 打包并发送缓存的 MIT
     * @return 成功返回 Ok;未使能返回 NotReady;型号量程非正返回 InvalidArgument;
     *         其余原样返回 CAN 发送状态
     * @note 未使能时不发控制帧:disable() 之后 send() 不会把电机重新拉起来。
     */
    [[nodiscard]] core::Status send() noexcept;

    /**
     * @brief 喂入一帧 CAN 数据
     * @param frame 收到的帧
     * @param now 收到帧的时刻
     * @return true 表示反馈帧 ID 匹配并已解析
     */
    bool feed(const pal::CANFrame &frame, core::TimePoint now) noexcept;

    /**
     * @brief 读取最近一帧反馈
     * @return 反馈结构
     */
    [[nodiscard]] RoboStrideMotorFeedback feedback() const noexcept;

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
     * @brief 读取命令帧 ID
     * @return CAN ID
     */
    [[nodiscard]] std::uint8_t device_id() const noexcept;

    /**
     * @brief 读取反馈帧 ID
     * @return CAN ID
     */
    [[nodiscard]] std::uint8_t master_id() const noexcept;

private:
    /**
     * @brief 发送一帧特殊命令
     * @param type 命令类型码
     * @param data 数据区,可为空
     * @return CAN 发送状态
     */
    core::Status send_special(std::uint8_t type, const std::uint8_t *data) noexcept;

    pal::CANPort &can_;                   ///< CAN 端口
    RoboStrideMotorConfig config_;        ///< 配置副本

    RoboStrideMotorFeedback state_{};       ///< 最近一帧反馈
    std::uint32_t feedback_version_{0U};    ///< 反馈版本号

    float target_position_rad_{0.0f};      ///< 目标位置
    float target_velocity_radps_{0.0f};    ///< 目标速度
    float target_torque_nm_{0.0f};         ///< 目标力矩前馈
    float target_kp_{0.0f};                ///< 位置增益
    float target_kd_{0.0f};                ///< 速度增益

    bool is_enabled_{false};    ///< 使能标志
};
}    // namespace unimux::device
