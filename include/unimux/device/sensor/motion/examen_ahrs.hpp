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
 * @file examen_ahrs.hpp
 * @brief 提供 EXAMEN_6P_AHRS 姿态模块的双接口(UART/USB 字节流与 CAN)驱动。
 * @date 2026-12-22
 * @details 协议版本 V1.0(2026-11-10):
 *          - UART/USB: 921600 8N1,帧格式 [0x36, 0xAF, TYPE, PAYLOAD..., CRC8],
 *            CRC8 初值 0xFF、反射多项式 0x8C,覆盖帧头至载荷末字节。
 *          - CAN: 1 Mbit/s 11 位标准帧,主机→模块默认 ID 0x360,模块→主机默认 ID 0x361,
 *            首字节即 TYPE,无帧头与 CRC8;角速度(0xA2)与四元数(0xA4)为 56 位压缩位域。
 *          - 模块上电各接口订阅列表均为空,必须先下发订阅(0x90)并发送启动流(0x91 0x01)。
 *          - 仲裁优先级:0xA1~0xA4 中首个启用的通道作为主通道保留全速,本驱动固定最先订阅陀螺仪。
 */
#pragma once

#include "unimux/core/latest_value.hpp"
#include "unimux/core/status.hpp"
#include "unimux/core/time.hpp"
#include "unimux/device/sensor/motion/motion.hpp"
#include "unimux/pal/ports/can.hpp"
#include "unimux/pal/ports/uart.hpp"
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <span>

namespace unimux::device
{
/**
 * @brief EXAMEN_6P_AHRS 数据与订阅通道类型
 */
enum class ExamenAHRSDataType : std::uint8_t
{
    All = 0x00U,          ///< 仅用于 0x96 查询全部分配结果
    Accel = 0xA1U,        ///< 三轴加速度(0.01 m/s², 1~3200 Hz)
    Gyro = 0xA2U,         ///< 三轴角速度(1~3200 Hz)
    Euler = 0xA3U,        ///< ZYX 欧拉角 roll/pitch/yaw(0.01°, 1~3200 Hz)
    Quaternion = 0xA4U,   ///< 姿态四元数 [w, x, y, z](1~3200 Hz)
    Temperature = 0xA5U,  ///< ICM 与 XV 温度(0.01 °C, 1~1000 Hz)
    Cpu = 0xA8U,          ///< 模块 CPU 占用率(0.1 %, 1~1000 Hz)
    Diagnostics = 0xA9U,  ///< 运行诊断(固定 1 Hz,仅 UART/USB 支持)
};

/**
 * @brief 数据流模式(命令 0x91)
 */
enum class ExamenAHRSStreamMode : std::uint8_t
{
    StopKeep = 0x00U,   ///< 停止输出并保留当前订阅表
    Start = 0x01U,      ///< 启动当前订阅表的数据输出
    StopClear = 0x02U,  ///< 停止输出并清空当前接口订阅表
};

/**
 * @brief 订阅被拒绝的原因(回复 0x97 的 flags bits[6:5])
 */
enum class ExamenAHRSRejectReason : std::uint8_t
{
    None = 0U,              ///< 无拒绝
    InvalidFrequency = 1U,  ///< 频率超出通道允许范围
    BandwidthExceeded = 2U, ///< 总线带宽不足
    Unsupported = 3U,       ///< 当前接口不支持该通道
};

/**
 * @brief EXAMEN_6P_AHRS 订阅配置
 * @note 实际下发顺序固定为 Gyro -> Accel -> Euler -> Quaternion -> Temperature -> Cpu -> Diagnostics,
 *       保证启用陀螺仪时其成为主通道并维持请求频率。
 */
struct ExamenAHRSSubscription
{
    bool gyro{true};                      ///< 是否订阅角速度(0xA2)
    std::uint16_t gyro_hz{1000U};         ///< 角速度频率(1~3200 Hz)
    bool accel{true};                     ///< 是否订阅加速度(0xA1)
    std::uint16_t accel_hz{500U};         ///< 加速度频率(1~3200 Hz)
    bool euler{false};                    ///< 是否订阅欧拉角(0xA3)
    std::uint16_t euler_hz{200U};         ///< 欧拉角频率(1~3200 Hz)
    bool quaternion{true};                ///< 是否订阅四元数(0xA4)
    std::uint16_t quaternion_hz{500U};    ///< 四元数频率(1~3200 Hz)
    bool temperature{false};              ///< 是否订阅温度(0xA5)
    std::uint16_t temperature_hz{5U};     ///< 温度频率(1~1000 Hz)
    bool cpu{false};                      ///< 是否订阅 CPU 占用(0xA8)
    std::uint16_t cpu_hz{1U};             ///< CPU 占用频率(1~1000 Hz)
    bool diagnostics{false};              ///< 是否订阅诊断(0xA9,固定 1 Hz,仅 UART/USB)
    bool clear_before_subscribe{false};   ///< 下发订阅前是否先发送 StopClear(0x91 0x02)
};

/**
 * @brief EXAMEN_6P_AHRS 驱动配置
 */
struct ExamenAHRSConfig
{
    std::uint32_t can_tx_id{0x360U};                 ///< 主机→模块标准帧 ID
    std::uint32_t can_rx_id{0x361U};                 ///< 模块→主机标准帧 ID
    ExamenAHRSSubscription subscribe{};              ///< 初始化订阅配置
    core::Duration online_timeout{core::ms{100}};    ///< 离线判定超时时间
    core::Duration tx_timeout{core::ms{5}};          ///< CAN 发送超时时间
};

/**
 * @brief EXAMEN_6P_AHRS 传感器最新状态快照
 */
struct ExamenAHRSState
{
    std::array<float, 3> accel_mps2{};                      ///< 三轴加速度,单位 m/s²
    std::array<float, 3> gyro_radps{};                      ///< 三轴角速度,单位 rad/s
    std::array<float, 3> gyro_dps{};                        ///< 三轴角速度,单位 °/s
    float roll_rad{0.0f};                                   ///< 横滚角,单位 rad
    float pitch_rad{0.0f};                                  ///< 俯仰角,单位 rad
    float yaw_rad{0.0f};                                    ///< 偏航角,单位 rad
    float roll_deg{0.0f};                                   ///< 横滚角,单位 °
    float pitch_deg{0.0f};                                  ///< 俯仰角,单位 °
    float yaw_deg{0.0f};                                    ///< 偏航角,单位 °
    std::array<float, 4> quaternion{1.0f, 0.0f, 0.0f, 0.0f};///< 归一化四元数 [w, x, y, z]
    float temperature_icm_c{0.0f};                          ///< ICM 温度,单位 °C
    float temperature_xv_c{0.0f};                           ///< XV 温度,单位 °C
    float cpu_usage_pct{0.0f};                              ///< CPU 占用率,单位 %
    bool xv_temp_valid{false};                              ///< XV 温度有效(原始值非 -32768)
    bool has_accel{false};                                  ///< 是否收到过加速度帧
    bool has_gyro{false};                                   ///< 是否收到过角速度帧
    bool has_euler{false};                                  ///< 是否收到过欧拉角帧
    bool has_quaternion{false};                             ///< 是否收到过四元数帧
    bool has_temperature{false};                            ///< 是否收到过温度帧
    bool has_cpu{false};                                    ///< 是否收到过 CPU 占用帧
    core::TimePoint accel_timestamp{};                      ///< 最近加速度帧时间
    core::TimePoint gyro_timestamp{};                       ///< 最近角速度帧时间
    core::TimePoint euler_timestamp{};                      ///< 最近欧拉角帧时间
    core::TimePoint quaternion_timestamp{};                 ///< 最近四元数帧时间
    core::TimePoint temperature_timestamp{};                ///< 最近温度帧时间
    core::TimePoint cpu_timestamp{};                        ///< 最近 CPU 帧时间
    core::TimePoint last_update{};                          ///< 最近有效帧时间
};

/**
 * @brief 订阅分配查询回复(0x97)
 */
struct ExamenAHRSAllocation
{
    ExamenAHRSDataType type{ExamenAHRSDataType::All};                    ///< 数据通道类型
    std::uint16_t requested_hz{0U};                                      ///< 请求频率,Hz
    std::uint16_t allocated_hz{0U};                                      ///< 实际分配频率,Hz
    bool enabled{false};                                                 ///< 是否已启用
    bool primary{false};                                                 ///< 是否为主通道
    bool downshifted{false};                                             ///< 是否被降频
    bool rejected{false};                                                ///< 是否被拒绝
    bool auto_allocated{false};                                          ///< 是否自动分配
    ExamenAHRSRejectReason reject_reason{ExamenAHRSRejectReason::None};  ///< 拒绝原因
    std::uint8_t order{0U};                                              ///< 订阅顺序
    core::TimePoint timestamp{};                                         ///< 接收时间戳
};

/**
 * @brief 运行诊断信息(0xA9,仅 UART/USB 固定 1 Hz)
 */
struct ExamenAHRSDiagnostics
{
    std::uint8_t version{0U};                   ///< 诊断协议版本
    bool rate_valid{false};                     ///< 速率统计有效标志
    bool xv_disabled{false};                    ///< XV 是否已禁用
    std::uint16_t icm_rate_hz{0U};              ///< ICM 采样率,Hz
    std::uint16_t processed_rate_hz{0U};        ///< 已处理速率,Hz
    std::uint16_t xv_consumed_rate_hz{0U};      ///< XV 消费速率,Hz
    std::uint32_t dropped_frames{0U};           ///< 丢帧计数
    std::uint32_t icm_queue_overflow_count{0U}; ///< ICM 队列溢出计数
    std::uint32_t xv_queue_overflow_count{0U};  ///< XV 队列溢出计数
    std::uint32_t usb_sample_drop_count{0U};    ///< USB 样本丢弃计数
    core::TimePoint timestamp{};                ///< 接收时间戳
};

/**
 * @brief 设置偏航角确认回复(0x95)
 */
struct ExamenAHRSYawAck
{
    float yaw_deg{0.0f};         ///< 模块回读的实际偏航角,(-180, 180] °
    float yaw_rad{0.0f};         ///< 模块回读的实际偏航角,rad
    core::TimePoint timestamp{}; ///< 接收时间戳
};

/**
 * @brief EXAMEN_6P_AHRS 姿态模块驱动
 * @details 两个构造函数分别绑定 UART 与 CAN,只有被绑定的那条路径生效:
 *          UART 模式下使用 poll()/feed_bytes(),CAN 模式下使用 feed()。
 */
class ExamenAHRS
{
public:
    /**
     * @brief 绑定 UART/USB 字节流接口
     * @param uart 串口端口,生命周期须覆盖本对象
     * @param config 驱动配置
     */
    explicit ExamenAHRS(pal::UARTPort &uart, const ExamenAHRSConfig &config = {}) noexcept;

    /**
     * @brief 绑定 CAN 接口
     * @param can CAN 端口,生命周期须覆盖本对象
     * @param config 驱动配置
     */
    explicit ExamenAHRS(pal::CANPort &can, const ExamenAHRSConfig &config = {}) noexcept;

    /// 不可拷贝:内部持有端口指针与解析缓冲
    ExamenAHRS(const ExamenAHRS &) = delete;
    ExamenAHRS &operator=(const ExamenAHRS &) = delete;

    /**
     * @brief 校验配置并下发初始订阅、启动数据流
     * @return 成功返回 Ok;参数非法返回 InvalidArgument/OutOfRange;CAN 订阅诊断返回 Unsupported
     */
    [[nodiscard]] core::Status init() noexcept;

    /**
     * @brief 按 config_.subscribe 下发订阅并发送 Start(0x91 0x01)
     * @return 发送状态;校验失败时不发送任何帧
     */
    [[nodiscard]] core::Status apply_subscriptions() noexcept;

    /**
     * @brief 订阅或取消订阅单个通道(命令 0x90)
     * @param type 目标通道(不可为 All)
     * @param hz 期望频率(enable 为 true 时校验范围)
     * @param enable true 启用,false 关闭
     * @return 发送状态
     */
    [[nodiscard]] core::Status subscribe(ExamenAHRSDataType type, std::uint16_t hz,
                                         bool enable) noexcept;

    /**
     * @brief 设置数据流模式(命令 0x91)
     * @param mode 流模式
     * @return 发送状态
     */
    [[nodiscard]] core::Status set_stream_mode(ExamenAHRSStreamMode mode) noexcept;

    /**
     * @brief 请求模块软件复位(命令 0x92 0x01,成功回复 0x93)
     * @return 发送状态
     */
    [[nodiscard]] core::Status request_reset() noexcept;

    /**
     * @brief 设置当前偏航角(命令 0x94,成功回复 0x95)
     * @param yaw_rad 目标偏航角,rad;内部折算并回绕到 (-180°, 180°]
     * @return 发送状态
     */
    [[nodiscard]] core::Status set_yaw(float yaw_rad) noexcept;

    /**
     * @brief 查询通道订阅分配结果(命令 0x96,回复 0x97)
     * @param type 要查询的通道;All 表示查询全部通道
     * @return 发送状态
     */
    [[nodiscard]] core::Status query_allocation(
        ExamenAHRSDataType type = ExamenAHRSDataType::All) noexcept;

    /**
     * @brief 从绑定的 UART 端口读取并解析全部可用字节
     * @param now 当前时刻
     * @return true 表示本次至少解析到一帧有效消息
     * @note CAN 模式下恒返回 false。
     */
    bool poll(core::TimePoint now) noexcept;

    /**
     * @brief 直接向 UART 协议解析器喂入字节流
     * @param bytes 输入字节切片
     * @param now 当前时刻
     * @return true 表示本次至少解析到一帧有效消息
     * @note CAN 模式下恒返回 false。
     */
    bool feed_bytes(std::span<const std::uint8_t> bytes, core::TimePoint now) noexcept;

    /**
     * @brief 解析由路由表分发的 CAN 帧
     * @param frame 收到的经典 CAN 帧
     * @param now 当前时刻
     * @return true 表示解析到一帧有效消息
     * @note UART 模式下恒返回 false;ID 不匹配直接返回 false。
     */
    bool feed(const pal::CANFrame &frame, core::TimePoint now) noexcept;

    /**
     * @brief 读取最新姿态与传感器状态快照
     * @return 状态副本
     */
    [[nodiscard]] ExamenAHRSState state() const noexcept
    {
        return state_.read();
    }

    /**
     * @brief 转换为框架统一的 MotionSample
     * @return 含加速度、角速度、ICM 温度及新鲜度掩码的样本
     */
    [[nodiscard]] MotionSample to_motion_sample() const noexcept;

    /**
     * @brief 读取最近一次订阅分配查询回复(0x97)
     * @return 分配信息副本
     */
    [[nodiscard]] ExamenAHRSAllocation last_allocation() const noexcept
    {
        return last_allocation_.read();
    }

    /**
     * @brief 读取最近一次运行诊断信息(0xA9)
     * @return 诊断信息副本
     */
    [[nodiscard]] ExamenAHRSDiagnostics diagnostics() const noexcept
    {
        return diagnostics_.read();
    }

    /**
     * @brief 读取最近一次设置偏航角确认回复(0x95)
     * @return 确认信息副本
     */
    [[nodiscard]] ExamenAHRSYawAck last_yaw_ack() const noexcept
    {
        return last_yaw_ack_.read();
    }

    /**
     * @brief 判断模块是否在线
     * @param now 当前时刻
     * @return true 表示在 online_timeout 内收到过有效帧
     */
    [[nodiscard]] bool is_online(core::TimePoint now) const noexcept;

    /**
     * @brief 累计成功解析的帧数
     * @return 帧计数
     */
    [[nodiscard]] std::uint32_t frame_count() const noexcept
    {
        return frame_count_.load(std::memory_order_relaxed);
    }

    /**
     * @brief 累计校验失败、未知类型或长度不足的帧数
     * @return 异常帧计数
     */
    [[nodiscard]] std::uint32_t bad_frame_count() const noexcept
    {
        return bad_frame_count_.load(std::memory_order_relaxed);
    }

    /**
     * @brief 累计收到的复位确认帧(0x93)数量
     * @return 复位确认计数
     */
    [[nodiscard]] std::uint32_t reset_ack_count() const noexcept
    {
        return reset_ack_count_.load(std::memory_order_relaxed);
    }

    /**
     * @brief 获取配置的 CAN 发送帧 ID
     * @return 标准帧 ID
     */
    [[nodiscard]] std::uint32_t tx_id() const noexcept
    {
        return config_.can_tx_id;
    }

    /**
     * @brief 获取配置的 CAN 接收帧 ID
     * @return 标准帧 ID
     */
    [[nodiscard]] std::uint32_t rx_id() const noexcept
    {
        return config_.can_rx_id;
    }

    /**
     * @brief 是否已完成初始化
     * @return true 表示 init() 已成功返回
     */
    [[nodiscard]] bool is_initialized() const noexcept
    {
        return initialized_;
    }

    /**
     * @brief 计算 EXAMEN UART/USB 协议 CRC8(初值 0xFF,反射多项式 0x8C)
     * @param data 覆盖 [0x36, 0xAF, TYPE, PAYLOAD...] 的字节切片
     * @return CRC8 校验字节
     */
    [[nodiscard]] static std::uint8_t compute_crc8(std::span<const std::uint8_t> data) noexcept;

private:
    enum class ParseState : std::uint8_t
    {
        Header0,
        Header1,
        Type,
        Payload,
        Checksum,
    };

    static constexpr std::size_t MAX_UART_FRAME_SIZE = 28U;

    [[nodiscard]] core::Status validate_config() const noexcept;
    [[nodiscard]] core::Status validate_subscription(const ExamenAHRSSubscription &sub) const noexcept;
    [[nodiscard]] core::Status validate_channel(ExamenAHRSDataType type, std::uint16_t hz,
                                                bool enable) const noexcept;
    [[nodiscard]] core::Status send_command(std::span<const std::uint8_t> cmd) noexcept;

    void reset_parser() noexcept;
    bool parse_byte(std::uint8_t byte, core::TimePoint now) noexcept;
    bool handle_payload(std::uint8_t type, const std::uint8_t *payload, std::size_t payload_len,
                        bool is_can, core::TimePoint now) noexcept;

    pal::UARTPort *uart_{nullptr};   ///< 串口端口,未绑定时为空
    pal::CANPort *can_{nullptr};     ///< CAN 端口,未绑定时为空
    ExamenAHRSConfig config_{};      ///< 驱动配置副本
    bool initialized_{false};        ///< 初始化完成标志

    ParseState parse_state_{ParseState::Header0};               ///< UART 解析状态机
    std::array<std::uint8_t, MAX_UART_FRAME_SIZE> rx_buf_{};    ///< UART 单帧接收缓冲
    std::size_t rx_len_{0U};                                    ///< 当前已接收字节数
    std::size_t expected_len_{0U};                              ///< 当前帧期望总长度

    ExamenAHRSState working_state_{};                           ///< 单写者累积状态
    core::LatestValue<ExamenAHRSState> state_{};                ///< 对外发布的姿态快照
    core::LatestValue<ExamenAHRSAllocation> last_allocation_{}; ///< 最近分配查询回复
    core::LatestValue<ExamenAHRSDiagnostics> diagnostics_{};    ///< 最近诊断信息
    core::LatestValue<ExamenAHRSYawAck> last_yaw_ack_{};        ///< 最近偏航设置确认

    std::atomic<std::uint32_t> frame_count_{0U};                ///< 有效帧计数
    std::atomic<std::uint32_t> bad_frame_count_{0U};            ///< 异常帧计数
    std::atomic<std::uint32_t> reset_ack_count_{0U};            ///< 复位确认计数
};
}    // namespace unimux::device
