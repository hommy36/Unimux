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
 * @file hkust_power_board.hpp
 * @brief 提供港科大 RM2025 功率控制板(超级电容 + 无线充)的 CAN 协议编解码。
 * @date 2026-12-14
 * @details 主控通过 0x061 下发裁判系统功率上限、缓冲能量与使能控制位;
 *          功控板通过 0x051(旧帧) 或 0x052(新帧) 上报底盘功率、裁判系统功率、
 *          当前可用功率上限、电容剩余能量比例以及状态位域。
 *          全部报文均按显式移位与字节序编解码,避免 C 位域大小端及未对齐强转风险。
 */
#pragma once
#include "unimux/core/latest_value.hpp"
#include "unimux/core/status.hpp"
#include "unimux/core/time.hpp"
#include "unimux/pal/ports/can.hpp"
#include <atomic>
#include <cstdint>

namespace unimux::device
{
/**
 * @brief 功率控制板无线充电状态
 */
enum class PowerBoardWPTStatus : std::uint8_t
{
    Error = 0U,       ///< 非无线充硬件或发生错误
    Off = 1U,         ///< 无线充电关闭
    Charging = 2U,    ///< 无线充电进行中
    Finished = 3U,    ///< 无线充电完成
};

/**
 * @brief 功率控制板当前功率限制因素
 * @note 协议上位域只有 2 bit,固件内部 IB_POSITIVE(3) 与 IB_NEGATIVE(4)
 *       在 CAN 报文中均合并编码为 3(CapCurrentLimit)。
 */
enum class PowerBoardLimitFactor : std::uint8_t
{
    RefereePower = 0U,        ///< 受裁判系统功率限制(正常工作模式)
    CapVoltageMax = 1U,       ///< 电容电压接近上限保护
    CapVoltageNormal = 2U,    ///< 主动充电限制/小功率充电电压上限
    CapCurrentLimit = 3U,     ///< 电容充/放电电流越限
};

/**
 * @brief 功率控制板错误等级
 * @note 协议上位域只有 2 bit,固件内部 WARNING(4) 在 CAN 报文中会被截断为 0。
 */
enum class PowerBoardErrorLevel : std::uint8_t
{
    None = 0U,             ///< 无错误(或被截断的警告)
    AutoRecover = 1U,      ///< 可自动恢复错误
    ManualRecover = 2U,    ///< 需手动恢复错误
    Unrecoverable = 3U,    ///< 不可恢复错误
};

/**
 * @brief 港科大功率控制板配置
 */
struct HKUSTPowerBoardConfig
{
    std::uint32_t tx_id{0x061U};                     ///< 主控下发控制帧的标准 CAN ID
    std::uint32_t rx_id_legacy{0x051U};              ///< 功控板旧格式反馈帧标准 CAN ID
    std::uint32_t rx_id_new{0x052U};                 ///< 功控板新格式反馈帧标准 CAN ID
    core::Duration online_timeout{core::ms{100}};    ///< 超过此时长未收到反馈判为离线
    core::Duration send_timeout{core::ms{1}};        ///< CAN 发送超时时长
};

/**
 * @brief 主控下发给功率控制板的控制命令(0x061)
 */
struct HKUSTPowerBoardCommand
{
    bool enable_dcdc{true};                      ///< 允许启动 DCDC
    bool system_restart{false};                  ///< 请求功控板复位重启
    bool clear_error{false};                     ///< 手动清除可清除的故障
    bool enable_active_charging_limit{false};    ///< 使能主动充电限制
    bool use_new_feedback{true};                 ///< 请求功控板回传 0x052 新格式反馈
    std::uint16_t referee_power_limit_w{0U};     ///< 裁判系统功率上限,单位瓦
    std::uint16_t referee_energy_buffer_j{0U};   ///< 裁判系统缓冲能量,单位焦
    std::uint8_t active_charging_limit_ratio{255U};    ///< 主动充电能量上限比例(0..255)
};

/**
 * @brief 功率控制板反馈状态(由 0x051 或 0x052 解析)
 */
struct HKUSTPowerBoardState
{
    float chassis_power_w{0.0f};            ///< 底盘实际功率,单位瓦(正为耗电,负为回馈)
    float referee_power_w{0.0f};            ///< 裁判系统端采样功率,单位瓦(仅新帧有效)
    std::uint16_t chassis_power_limit_w{0U};    ///< 底盘当前最大可用功率(含超级电容),单位瓦
    float cap_energy_ratio{0.0f};           ///< 电容剩余能量比例,范围 [0.0, 1.0]
    std::uint8_t cap_energy_raw{0U};        ///< 电容能量原始值(满量程 250)
    std::uint8_t status_raw{0U};            ///< 状态字节原始值
    PowerBoardWPTStatus wpt_status{PowerBoardWPTStatus::Error};         ///< 无线充状态
    PowerBoardLimitFactor limit_factor{PowerBoardLimitFactor::RefereePower};    ///< 功率限制因素
    PowerBoardErrorLevel error_level{PowerBoardErrorLevel::None};       ///< 错误等级
    bool is_output_enabled{false};          ///< DCDC AB 侧输出是否使能
    bool is_new_feedback{false};            ///< 功控板当前是否处于新格式反馈
    bool has_referee_power{false};          ///< referee_power_w 是否来自 0x052 新帧
    core::TimePoint timestamp{};            ///< 最后一次成功解析的时刻
    bool is_valid{false};                   ///< 是否收到过有效反馈帧
};

/**
 * @brief 港科大 RM2025 功率控制板 CAN 驱动
 */
class HKUSTPowerBoard
{
public:
    /**
     * @brief 绑定 CAN 端口并配置
     * @param can CAN 端口,生命周期须覆盖本对象
     * @param config 协议配置
     */
    explicit HKUSTPowerBoard(pal::CANPort &can,
                             const HKUSTPowerBoardConfig &config = {}) noexcept;

    /// 不可拷贝:内部持有 CAN 端口引用与最新状态通道
    HKUSTPowerBoard(const HKUSTPowerBoard &) = delete;
    HKUSTPowerBoard &operator=(const HKUSTPowerBoard &) = delete;

    /**
     * @brief 打包并发送一帧控制命令(0x061)
     * @param command 控制命令
     * @return 发送结果;配置 tx_id 非法返回 InvalidArgument
     */
    [[nodiscard]] core::Status send(const HKUSTPowerBoardCommand &command) noexcept;

    /**
     * @brief 喂入一帧收到的 CAN 报文(兼容 0x051 旧帧与 0x052 新帧)
     * @param frame 收到的帧
     * @param now 收到帧的时刻
     * @return true 表示命中本设备 ID 且解析成功
     * @note ID 不匹配、扩展帧、DLC 不足 8 或旧帧 float 非有限值时返回 false,状态不变。
     */
    bool feed(const pal::CANFrame &frame, core::TimePoint now) noexcept;

    /**
     * @brief 读取最新反馈状态的副本
     * @return 状态副本
     */
    [[nodiscard]] HKUSTPowerBoardState state() const noexcept;

    /**
     * @brief 判断功率控制板是否在线
     * @param now 当前时刻
     * @return true 表示已收到过有效帧且未超过 online_timeout
     */
    [[nodiscard]] bool is_online(core::TimePoint now) const noexcept;

    /**
     * @brief 累计解析成功的反馈帧数
     * @return 帧数
     */
    [[nodiscard]] std::uint32_t frame_count() const noexcept;

    /**
     * @brief 下发控制帧的标准 CAN ID
     * @return CAN ID
     */
    [[nodiscard]] std::uint32_t tx_id() const noexcept;

    /**
     * @brief 旧格式反馈帧的标准 CAN ID
     * @return CAN ID
     */
    [[nodiscard]] std::uint32_t rx_id_legacy() const noexcept;

    /**
     * @brief 新格式反馈帧的标准 CAN ID
     * @return CAN ID
     */
    [[nodiscard]] std::uint32_t rx_id_new() const noexcept;

private:
    pal::CANPort &can_;                                    ///< 通信使用的 CAN 端口
    HKUSTPowerBoardConfig config_;                         ///< 协议配置副本
    core::LatestValue<HKUSTPowerBoardState> state_{};      ///< 最新反馈状态(ISR 写安全)
    std::atomic<std::uint32_t> frame_count_{0U};           ///< 成功解析的反馈帧计数
};
}    // namespace unimux::device
