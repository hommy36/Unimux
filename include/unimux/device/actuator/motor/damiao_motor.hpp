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
 * @file damiao_motor.hpp
 * @brief 提供达妙 MIT 协议电机的编解码与使能管理。
 * @date 2026-12-06
 * @details 每台电机独占一个命令 ID,不需要总线打包。设备层只做协议编解码和使能管理,
 *          不做 PID:需要闭环时由 module::Actuator 出力矩,这里只负责发出去。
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
 * @brief 达妙电机型号参数
 * @note 三个量程必须与上位机(调试助手)里写的 PMAX / VMAX / TMAX 一致,否则反馈解析和控制都会算错。
 * @warning 达妙 11 份手册都只写「p_des、v_des、t_ff 的范围可由调试助手进行设定」,没有给任何默认值。
 *          下面两个常量的数值没有手册依据,是调试助手设定过的值;换电机或改上位机配置后必须自己改。
 *          手册能确证的只有 Kp [0,500] 与 Kd [0,5],它们全系通用,不在本表里。
 */
struct DaMiaoMotorType
{
    float position_max_rad;       ///< 位置量程,单位弧度
    float velocity_max_radps;     ///< 速度量程,单位弧度每秒
    float torque_max_nm;          ///< 力矩量程,单位牛米
};

/// DM-J4310-2EC;量程是调试助手设定值,手册未给默认值,改上位机配置后必须自己改
inline constexpr DaMiaoMotorType DM4310{12.5f, 30.0f, 10.0f};
/// DM-J4340-2EC;量程是调试助手设定值,手册未给默认值(手册只给额定 12 Nm、峰值 40 Nm),改上位机配置后必须自己改
inline constexpr DaMiaoMotorType DM4340{12.5f, 10.0f, 28.0f};

/**
 * @brief 单台达妙电机的配置
 */
struct DaMiaoMotorConfig
{
    DaMiaoMotorType type{DM4310};                                     ///< 型号参数
    std::uint8_t device_id{1U};                                       ///< 命令帧 ID
    std::uint8_t master_id{0U};                                       ///< 反馈帧 ID
    bool is_inverted{false};                                          ///< 是否反向,影响位置与力矩的符号
    core::Duration online_timeout{std::chrono::milliseconds{100}};    ///< 超过此时长没有新反馈判为离线
};

/**
 * @brief 达妙电机的反馈
 */
struct DaMiaoMotorFeedback
{
    float position_rad{};           ///< 位置,单位弧度
    float velocity_radps{};         ///< 速度,单位弧度每秒
    float torque_nm{};              ///< 力矩,单位牛米
    float mos_temperature_c{};      ///< MOS 温度,单位摄氏度
    float rotor_temperature_c{};    ///< 转子温度,单位摄氏度
    std::uint8_t state{};           ///< 状态字:0 失能,1 使能;带故障码时为 0
    std::uint8_t fault{};           ///< 故障码:0 无故障;3/4/5 是校准与传感器类,8~E 是电压电流温度类
    core::TimePoint timestamp{};    ///< 这一帧对应的采样时刻
    bool is_valid{};                ///< 本帧是否有效
};

/**
 * @brief 达妙 MIT 协议电机
 */
class DaMiaoMotor
{
public:
    static constexpr float MIT_KP_MAX = 500.0f;    ///< MIT 位置增益上限
    static constexpr float MIT_KD_MAX = 5.0f;      ///< MIT 速度增益上限
    /// 离线时补发使能的间隔
    static constexpr core::Duration ENABLE_RETRY_INTERVAL{std::chrono::milliseconds{100}};

    /**
     * @brief 绑定 CAN 端口并配置
     * @param can CAN 端口,生命周期须覆盖本对象
     * @param config 配置
     */
    explicit DaMiaoMotor(pal::CANPort &can, const DaMiaoMotorConfig &config) noexcept;

    /// 不可拷贝:内部持有端口引用与命令状态
    DaMiaoMotor(const DaMiaoMotor &) = delete;
    DaMiaoMotor &operator=(const DaMiaoMotor &) = delete;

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
     * @brief 缓存 MIT 目标,不立即发送
     * @param position 目标位置
     * @param velocity 目标速度
     * @param torque 目标力矩前馈
     * @param kp 位置增益
     * @param kd 速度增益
     * @note 未设置的字段保持 0,即零力矩。
     * @note 参数用强类型:这个接口允许被越过 Actuator 直接调用,位置与速度传反
     *       是这里最容易犯的错,靠类型在编译期挡住。
     */
    void set_mit(core::Rad position, core::Radps velocity, core::Nm torque,
                 float kp, float kd) noexcept;

    /**
     * @brief 只给力矩
     * @param torque 目标力矩
     * @return 恒为 true
     * @note 等价于 kp 与 kd 都为 0 的 MIT。达妙支持力矩直通。
     */
    bool set_torque(core::Nm torque) noexcept;

    /**
     * @brief 打包并发送缓存的 MIT
     * @param now 当前时刻
     * @return 成功返回 Ok;未使能或还没到补发使能的时机返回 NotReady;
     *         型号量程非法返回 InvalidArgument;其余原样返回 CAN 发送状态
     * @note 未使能时不发控制帧也不补发使能:disable() 之后 send() 不会把电机重新拉起来。
     * @note 已使能但离线时不发 MIT,按 ENABLE_RETRY_INTERVAL 间隔补发使能。
     */
    [[nodiscard]] core::Status send(core::TimePoint now) noexcept;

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
    [[nodiscard]] DaMiaoMotorFeedback feedback() const noexcept;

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
     * @param command 命令码
     * @return CAN 发送状态
     */
    core::Status send_special(std::uint8_t command) noexcept;

    /**
     * @brief 把缓存的目标打包成 MIT 帧
     * @param frame 输出参数
     * @return true 表示打包成功
     */
    bool pack_mit(pal::CANFrame &frame) const noexcept;

    pal::CANPort &can_;           ///< CAN 端口
    DaMiaoMotorConfig config_;    ///< 配置副本

    DaMiaoMotorFeedback state_{};           ///< 最近一帧反馈
    std::uint32_t feedback_version_{0U};    ///< 反馈版本号

    float target_position_rad_{0.0f};      ///< 目标位置
    float target_velocity_radps_{0.0f};    ///< 目标速度
    float target_torque_nm_{0.0f};         ///< 目标力矩前馈
    float target_kp_{0.0f};                ///< 位置增益
    float target_kd_{0.0f};                ///< 速度增益

    bool is_enabled_{false};               ///< 使能标志
    core::TimePoint last_enable_{};        ///< 上一次使能的时刻
    bool has_requested_enable_{false};     ///< 是否请求过使能
};
}    // namespace unimux::device
