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
 * @file unitree_servo.hpp
 * @brief 提供宇树 J288/S288 数字舵机的串口协议实现。
 * @date 2026-12-06
 * @details 单总线半双工,6 Mbps 8N1,命令 20 字节,应答 26 字节。
 *          协议中的位置、速度、力矩与刚度都是转子端量,输出端需要除以减速比 288.35。
 * @note 设备侧有 1 秒命令超时保护:超过 1 秒没收到命令会自行锁定并置位保护标志。
 */
#pragma once
#include "unimux/core/status.hpp"
#include "unimux/core/time.hpp"
#include "unimux/core/units.hpp"
#include "unimux/pal/ports/uart.hpp"
#include <cstdint>

namespace unimux::device
{
/**
 * @brief 宇树数字舵机型号参数
 * @note 手册《无刷数字舵机J288/S288使用手册》里 J288 与 S288 的协议与电气参数完全共用,
 *       差异只在机械尺寸,所以两个型号的常量取值相同。
 * @note 手册没有给额定电流、额定力矩与速度量程,本表也不含这些字段;前馈力矩受 16 位量化限制,
 *       绝对值上限是 2^15/256000 约 0.128 N·m(手册 p7)。
 */
struct UnitreeServoType
{
    float reduction_ratio;           ///< 减速比,输出端量等于转子端量除以它
    float torque_raw_per_nm;         ///< 力矩缩放:256000 表示 1 N·m
    float speed_raw_per_radps;       ///< 速度缩放:2.56/2π 表示 1 rad/s
    float position_raw_per_rad;      ///< 位置缩放:32768/2π 表示 1 rad
    float kp_raw_per_unit;           ///< 刚度缩放:1280000 表示 1 N·m/rad
    float kd_raw_per_unit;           ///< 阻尼缩放:128000000 表示 1 N·m/(rad/s)
};

/// J288;手册 p7/p8 的协议参数与 S288 完全相同
inline constexpr UnitreeServoType J288{288.35f, 256000.0f, 2.56f / (2.0f * core::PI),
                                       32768.0f / (2.0f * core::PI), 1280000.0f, 128000000.0f};
/// S288;手册未区分 J288 与 S288,取值与 J288 相同
inline constexpr UnitreeServoType S288{288.35f, 256000.0f, 2.56f / (2.0f * core::PI),
                                       32768.0f / (2.0f * core::PI), 1280000.0f, 128000000.0f};

/**
 * @brief 宇树舵机的配置
 */
struct UnitreeServoConfig
{
    UnitreeServoType type{J288};                                     ///< 型号参数
    std::uint8_t device_id{0U};                                       ///< 器件号 0 到 14,15 为广播
    core::Duration online_timeout{std::chrono::milliseconds{100}};    ///< 超过此时长没有应答判为离线
    bool is_inverted{false};                                          ///< 是否反向,影响位置与力矩的符号
};

/**
 * @brief 宇树舵机的反馈
 * @note 位置、速度、力矩都是转子端量;输出端量需要除以型号的 reduction_ratio。
 */
struct UnitreeServoFeedback
{
    float position_rad{};               ///< 转子角度,上电后累计
    float velocity_radps{};             ///< 转子角速度
    float torque_nm{};                  ///< 转子力矩
    float voltage_v{};                  ///< 母线电压
    std::int8_t case_temperature_c{0};      ///< 外壳温度,单位摄氏度
    std::uint8_t winding_temperature_c{0U};    ///< 绕组温度,单位摄氏度
    std::uint32_t fault{0U};            ///< 故障字
    std::uint8_t warning{0U};           ///< 告警字
    std::uint16_t output_encoder{0U};    ///< 输出端 13 位编码器读数
    std::uint8_t mode{0U};              ///< 工作模式,0 锁定,1 FOC 闭环
    bool is_protect_triggered{false};    ///< 设备侧的 1 秒命令超时保护是否已触发
    core::TimePoint timestamp{};        ///< 这一帧对应的采样时刻
    bool is_valid{};                    ///< 本帧是否有效
};

/**
 * @brief 宇树数字舵机
 */
class UnitreeServo
{
public:
    static constexpr std::size_t COMMAND_SIZE = 20U;     ///< 命令帧字节数,协议级常量,编译期要用
    static constexpr std::size_t FEEDBACK_SIZE = 26U;    ///< 应答帧字节数,协议级常量,编译期要用

    /**
     * @brief 绑定串口端口并配置
     * @param uart 半双工串口端口,生命周期须覆盖本对象
     * @param config 配置
     */
    explicit UnitreeServo(pal::UARTPort &uart, const UnitreeServoConfig &config) noexcept;

    /// 不可拷贝:内部持有端口引用与命令状态
    UnitreeServo(const UnitreeServo &) = delete;
    UnitreeServo &operator=(const UnitreeServo &) = delete;

    /**
     * @brief 缓存转子端的 MIT 目标
     * @param position 目标位置,转子累计角
     * @param velocity 目标速度
     * @param torque 力矩前馈
     * @param kp 刚度
     * @param kd 阻尼
     * @note 参数顺序与 MIT 报文一致。
     * @note 参数用强类型:这个接口允许被越过 Actuator 直接调用,位置与速度传反
     *       是这里最容易犯的错,靠类型在编译期挡住。
     */
    void set_mit(core::Rad position, core::Radps velocity, core::Nm torque,
                 float kp, float kd) noexcept;

    /**
     * @brief 只给力矩
     * @param torque 目标力矩
     * @return 恒为 true
     * @note 等价于 kp 与 kd 都为 0 的 MIT。舵机支持力矩直通。
     */
    bool set_torque(core::Nm torque) noexcept;

    /**
     * @brief 进入 FOC 闭环
     * @return 恒为 true
     */
    bool enable() noexcept;

    /**
     * @brief 锁死输出,但保持通信
     * @return 恒为 true
     */
    bool disable() noexcept;

    /**
     * @brief 发送命令帧
     * @return 两帧都尝试发出,返回第一个失败状态
     */
    [[nodiscard]] core::Status send() noexcept;

    /**
     * @brief 读取并解析一帧应答
     * @param now 当前时刻
     * @return true 表示解析到一帧有效应答
     * @note CRC 校验失败会自动丢弃字节并重新同步。
     */
    bool poll(core::TimePoint now) noexcept;

    /**
     * @brief 读取最近一帧反馈
     * @return 反馈结构,量都是转子端
     */
    [[nodiscard]] UnitreeServoFeedback feedback() const noexcept;

    /**
     * @brief 读取反馈版本号
     * @return 每解析一帧新应答加一
     */
    [[nodiscard]] std::uint32_t feedback_version() const noexcept;

    /**
     * @brief 判断舵机是否在线
     * @param now 当前时刻
     * @return true 表示拿到过应答且未超过 online_timeout
     */
    [[nodiscard]] bool is_online(core::TimePoint now) const noexcept;

    /**
     * @brief 读取使能标志
     * @return true 表示已进入 FOC 闭环
     */
    [[nodiscard]] bool is_enabled() const noexcept;

    /**
     * @brief 读取器件号
     * @return 0 到 14
     */
    [[nodiscard]] std::uint8_t device_id() const noexcept;

private:
    /**
     * @brief 按给定状态码写出一帧命令
     * @param status 状态码,区分锁定、闭环与各类特殊命令
     * @return 串口发送状态
     */
    core::Status write_command(std::uint8_t status) noexcept;

    pal::UARTPort &uart_;               ///< 半双工串口端口
    UnitreeServoConfig config_;         ///< 配置副本

    UnitreeServoFeedback state_{};          ///< 最近一帧反馈
    std::uint32_t feedback_version_{0U};    ///< 反馈版本号

    float target_torque_nm_{0.0f};         ///< 目标力矩前馈
    float target_velocity_radps_{0.0f};    ///< 目标速度
    float target_position_rad_{0.0f};      ///< 目标位置
    float target_kp_{0.0f};                ///< 刚度
    float target_kd_{0.0f};                ///< 阻尼
    std::uint8_t status_{0U};              ///< 当前命令状态码
};
}    // namespace unimux::device
