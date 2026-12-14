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
 * @file ina226.hpp
 * @brief 提供 TI INA226 双向电流/电压/功率监测芯片 I2C 驱动。
 * @date 2026-12-14
 * @details 支持同步阻塞采样 sample() 与异步 DMA 链式采样 sample_async(),
 *          常规采样只读取 Shunt(0x01) 与 Bus(0x02) 两个寄存器并由软件解算电流与功率,
 *          天然支持双向正负电流且无 CAL 截断误差;同时完整支持模式切换、单次触发、
 *          硬件 Alert 告警配置(含按需写 CAL 的 POL 过功率告警)与标志读清。
 */
#pragma once
#include "unimux/core/callback.hpp"
#include "unimux/core/latest_value.hpp"
#include "unimux/core/result.hpp"
#include "unimux/core/status.hpp"
#include "unimux/core/time.hpp"
#include "unimux/pal/ports/i2c.hpp"

#include <atomic>
#include <cstdint>

namespace unimux::device
{
/**
 * @brief INA226 硬件采样平均次数(CONFIG bits[11:9])
 */
enum class INA226Average : std::uint8_t
{
    Samples1 = 0U,       ///< 1 次采样(不平均)
    Samples4 = 1U,       ///< 4 次平均
    Samples16 = 2U,      ///< 16 次平均
    Samples64 = 3U,      ///< 64 次平均
    Samples128 = 4U,     ///< 128 次平均
    Samples256 = 5U,     ///< 256 次平均
    Samples512 = 6U,     ///< 512 次平均
    Samples1024 = 7U,    ///< 1024 次平均
};

/**
 * @brief INA226 单次 ADC 转换时间(CONFIG bits[8:6] / bits[5:3])
 */
enum class INA226ConversionTime : std::uint8_t
{
    Us140 = 0U,     ///< 140 us
    Us204 = 1U,     ///< 204 us
    Us332 = 2U,     ///< 332 us
    Us588 = 3U,     ///< 588 us
    Us1100 = 4U,    ///< 1.1 ms(芯片默认)
    Us2116 = 5U,    ///< 2.116 ms
    Us4156 = 6U,    ///< 4.156 ms
    Us8244 = 7U,    ///< 8.244 ms
};

/**
 * @brief INA226 工作模式(CONFIG bits[2:0])
 */
enum class INA226Mode : std::uint8_t
{
    PowerDown = 0U,                ///< 掉电休眠
    ShuntTriggered = 1U,           ///< 单次触发分流电压测量
    BusTriggered = 2U,             ///< 单次触发母线电压测量
    ShuntAndBusTriggered = 3U,     ///< 单次触发分流+母线电压测量
    ShuntContinuous = 5U,          ///< 连续测量分流电压
    BusContinuous = 6U,            ///< 连续测量母线电压
    ShuntAndBusContinuous = 7U,    ///< 连续测量分流+母线电压(默认)
};

/**
 * @brief INA226 Alert 引脚告警功能类型(Mask/Enable 寄存器 0x06)
 * @note 芯片同一时刻只允许使能一种阈值比较函数(SOL/SUL/BOL/BUL/POL),
 *       ConversionReady 可单独使用或通过 INA226AlertConfig::conversion_ready 叠加。
 */
enum class INA226AlertType : std::uint8_t
{
    Disabled = 0U,             ///< 关闭阈值告警
    ShuntOverCurrent = 1U,     ///< 分流过流(SOL: Shunt >= limit * R_shunt)
    ShuntUnderCurrent = 2U,    ///< 分流欠流(SUL: Shunt <= limit * R_shunt)
    BusOverVoltage = 3U,       ///< 母线过压(BOL: Vbus >= limit)
    BusUnderVoltage = 4U,      ///< 母线欠压(BUL: Vbus <= limit)
    PowerOverLimit = 5U,       ///< 硬件过功率(POL: Power >= limit,必要时自动写入 CAL)
    ConversionReady = 6U,      ///< 仅转换就绪告警(CNVR)
};

/**
 * @brief INA226 设备与采样配置
 */
struct INA226Config
{
    std::uint8_t address{0x40U};                                              ///< 右对齐 7 位 I2C 地址(0x40..0x4F,8 位写地址 0x80 对应 0x40)
    float shunt_ohms{0.01f};                                                  ///< 分流电阻阻值,单位欧姆(> 0)
    float max_expected_current_a{0.0f};                                       ///< 最大预期电流(安);0 表示 init 不写 CAL,> 0 时按手册写入 CAL(0x05)
    INA226Average average{INA226Average::Samples1};                           ///< 平均次数
    INA226ConversionTime bus_conversion_time{INA226ConversionTime::Us1100};   ///< VBUS 转换时间
    INA226ConversionTime shunt_conversion_time{INA226ConversionTime::Us1100}; ///< VSHUNT 转换时间
    INA226Mode mode{INA226Mode::ShuntAndBusContinuous};                       ///< 初始工作模式
    bool verify_chip_id{true};                                                ///< 初始化时是否校验 TI 厂商号与 INA226 芯片号
    core::Duration online_timeout{core::ms{100}};                             ///< 超过此时长无新采样判为离线
    core::Duration io_timeout{core::ms{10}};                                  ///< 同步 I2C 传输超时
};

/**
 * @brief INA226 硬件 Alert 引脚告警配置
 */
struct INA226AlertConfig
{
    INA226AlertType type{INA226AlertType::Disabled};    ///< 告警类型
    float limit{0.0f};                                  ///< 阈值(物理单位: A / V / W,支持正负电流)
    bool active_high{false};                            ///< Alert 引脚极性(false 低有效漏极开路默认,true 高有效)
    bool latch{false};                                  ///< 是否锁存告警直到读取 Mask/Enable 清除
    bool conversion_ready{false};                       ///< 是否额外使能转换就绪触发(CNVR)
};

/**
 * @brief INA226 状态与告警标志(读取 Mask/Enable 0x06)
 */
struct INA226AlertFlags
{
    bool alert_triggered{false};     ///< AFF: 阈值告警曾经触发(读后清零)
    bool conversion_ready{false};    ///< CVRF: 新一轮 ADC 转换已完成(读后清零)
    bool math_overflow{false};       ///< OVF: 内部功率/电流寄存器计算溢出
};

/**
 * @brief INA226 单次采样解算结果
 */
struct INA226State
{
    float bus_voltage_v{0.0f};      ///< 母线电压,单位伏(V)
    float shunt_voltage_v{0.0f};    ///< 分流压降,单位伏(V,有符号)
    float current_a{0.0f};          ///< 电流,单位安(A,支持正负双向)
    float power_w{0.0f};            ///< 功率,单位瓦(W,有符号)
    core::TimePoint timestamp{};    ///< 采样时间戳
    bool is_valid{false};           ///< 是否已有有效采样
};

/// 异步采样完成回调
using INA226SampleCompletion = core::Callback<void(bool in_isr, core::Status status) noexcept>;

/**
 * @brief TI INA226 双向功率监测驱动
 */
class INA226
{
public:
    static constexpr std::uint8_t MIN_ADDRESS = 0x40U;         ///< 最小 7 位 I2C 地址
    static constexpr std::uint8_t MAX_ADDRESS = 0x4FU;         ///< 最大 7 位 I2C 地址
    static constexpr std::uint16_t MANUFACTURER_ID = 0x5449U;  ///< TI 厂商 ID("TI")
    static constexpr std::uint16_t DIE_ID_PREFIX = 0x2260U;    ///< INA226 芯片 ID 高 12 位
    static constexpr std::uint16_t DIE_ID_MASK = 0xFFF0U;      ///< INA226 芯片 ID 掩码(忽略版本位)

    /**
     * @brief 绑定 I2C 端口与配置
     * @param i2c I2C 端口,生命周期须覆盖本对象
     * @param config 芯片与采样配置
     */
    explicit INA226(pal::I2CPort &i2c, const INA226Config &config = {}) noexcept;

    /// 不可拷贝:内部持有 I2C 引用、异步 DMA 缓冲与原子状态
    INA226(const INA226 &) = delete;
    INA226 &operator=(const INA226 &) = delete;

    // ---- 初始化与芯片控制 ----

    /**
     * @brief 校验配置、软复位芯片、校验 ID、写入采样配置及可选 CAL
     * @return 成功返回 Ok;参数非法返回 InvalidArgument;正异步采样返回 Busy;总线/ID 异常返回对应错误
     */
    [[nodiscard]] core::Status init() noexcept;

    /**
     * @brief 切换芯片工作模式(0x00 bits[2:0])
     * @param mode 目标工作模式
     * @return 操作状态
     */
    [[nodiscard]] core::Status set_mode(INA226Mode mode) noexcept;

    /**
     * @brief 进入或退出掉电休眠模式
     * @param power_down true 掉电;false 恢复初始化时配置的工作模式
     * @return 操作状态
     */
    [[nodiscard]] core::Status set_power_down(bool power_down) noexcept;

    /**
     * @brief 触发一次分流+母线单次转换(ShuntAndBusTriggered)
     * @return 操作状态
     */
    [[nodiscard]] core::Status trigger_single() noexcept;

    /**
     * @brief 配置硬件 Alert 引脚告警与阈值(0x06 / 0x07)
     * @param alert 告警配置
     * @return 成功返回 Ok;阈值超出芯片可表达范围或配置非法返回 InvalidArgument
     * @note 若选择 PowerOverLimit 且未配置 max_expected_current_a,将自动写入 CAL=2048 以使能片内功率比较器。
     */
    [[nodiscard]] core::Status configure_alert(const INA226AlertConfig &alert) noexcept;

    /**
     * @brief 读取并清除片内告警与转换就绪标志(读 0x06 Mask/Enable)
     * @return 成功返回当前标志位;未初始化或总线失败返回错误状态
     */
    [[nodiscard]] core::Result<INA226AlertFlags> read_alert_flags() noexcept;

    // ---- 采样与状态读取 ----

    /**
     * @brief 同步阻塞读取 Shunt(0x01) 与 Bus(0x02),解算并更新内部状态快照
     * @param now 调用方传入的当前采样时刻
     * @return 成功返回最新采样状态;未初始化返回 NotInitialized;正异步采样返回 Busy
     */
    [[nodiscard]] core::Result<INA226State> sample(core::TimePoint now) noexcept;

    /**
     * @brief 异步非阻塞读取 Shunt 与 Bus(链式 I2C DMA),完成后发布到 state()
     * @param now 调用方指定的采样时间戳
     * @param on_done 可选完成回调(通常在 DMA 中断中触发)
     * @return 已受理返回 Ok;未初始化返回 NotInitialized;正在采样返回 Busy;总线不支持异步返回 Unsupported
     */
    [[nodiscard]] core::Status sample_async(core::TimePoint now,
                                            INA226SampleCompletion on_done = {}) noexcept;

    /**
     * @brief 无阻塞读取最近一次成功采样的快照(并发读写安全)
     * @return 采样状态副本
     */
    [[nodiscard]] INA226State state() const noexcept;

    /**
     * @brief 判断传感器最近一次采样是否在在线超时窗口内
     * @param now 当前时刻
     * @return true 已收到过有效采样且未超时
     */
    [[nodiscard]] bool is_online(core::TimePoint now) const noexcept;

    /**
     * @brief 查询异步采样是否仍在进行中
     * @return true 正在异步 I2C 传输
     */
    [[nodiscard]] bool is_sampling() const noexcept;

    /**
     * @brief 读取最近一次异步采样的完成状态
     * @return 状态码
     */
    [[nodiscard]] core::Status last_async_status() const noexcept;

    /**
     * @brief 累计成功采样次数(含同步与异步)
     * @return 采样次数
     */
    [[nodiscard]] std::uint32_t sample_count() const noexcept;

    /**
     * @brief 查询是否已完成初始化
     * @return true 已初始化
     */
    [[nodiscard]] bool is_initialized() const noexcept;

    /**
     * @brief 查询当前已写入芯片的 CAL(0x05) 寄存器值(0 表示未写 CAL)
     * @return 校准寄存器值
     */
    [[nodiscard]] std::uint16_t calibration_value() const noexcept;

private:
    enum class AsyncPhase : std::uint8_t
    {
        Idle,
        ReadingShunt,
        ReadingBus,
    };

    [[nodiscard]] bool is_config_valid() const noexcept;
    [[nodiscard]] std::uint16_t build_config_word(INA226Mode mode) const noexcept;
    [[nodiscard]] core::Status write_reg(std::uint8_t reg, std::uint16_t value) noexcept;
    [[nodiscard]] core::Result<std::uint16_t> read_reg(std::uint8_t reg) noexcept;
    [[nodiscard]] core::Status write_calibration(std::uint16_t cal) noexcept;
    [[nodiscard]] INA226State decode_and_publish(std::int16_t shunt_raw, std::uint16_t bus_raw,
                                                   core::TimePoint now) noexcept;
    void on_transport_done(bool in_isr, core::Status status) noexcept;
    void finish_async(bool in_isr, core::Status status) noexcept;

    pal::I2CPort &i2c_;                                ///< 底层 I2C 端口
    INA226Config config_;                              ///< 设备配置
    core::LatestValue<INA226State> state_{};           ///< 最近一次有效采样结果(并发读安全)
    std::atomic<std::uint32_t> sample_count_{0U};      ///< 累计有效采样次数
    std::atomic<bool> sampling_{false};                ///< 异步采样进行中标志
    bool initialized_{false};                          ///< 初始化完成标志
    INA226Mode active_mode_{INA226Mode::ShuntAndBusContinuous};  ///< 当前工作模式
    std::uint16_t cal_value_{0U};                      ///< 已写入的 CAL 寄存器值(0 表示未配置)
    float power_lsb_w_{0.0f};                          ///< 对应 cal_value_ 的片内功率 LSB(W/bit)

    // 异步 DMA 链式采样持久缓冲与状态
    std::uint8_t reg_shunt_addr_{0x01U};
    std::uint8_t reg_bus_addr_{0x02U};
    std::uint8_t async_shunt_rx_[2]{};
    std::uint8_t async_bus_rx_[2]{};
    core::TimePoint async_timestamp_{};
    AsyncPhase async_phase_{AsyncPhase::Idle};
    INA226SampleCompletion sample_completion_{};
    core::Status last_async_status_{core::Ok};
};
}    // namespace unimux::device
