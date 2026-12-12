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
 * @file bmi088.hpp
 * @brief 提供 BMI088 六轴 IMU 的驱动。
 * @date 2026-12-06
 * @details 加速度计与陀螺仪各占一个片选,共用一条 SPI。构造只保存引用与换算系数,
 *          不碰硬件;片选配置与总线事务都在 init 之后发生。
 * @note 两颗芯片各自有数据就绪输出,所以两路可以独立、异步地采集;因为共用一条 SPI,
 *       异步事务必须串行化:一路在途时另一路挂起,完成回调里补发。这也是本驱动同时
 *       实现 MotionChannelSource 的原因:两路的时间戳天然不同,合并成一帧是假装时间对齐。
 */
#pragma once
#include "unimux/core/event_hook.hpp"
#include "unimux/core/latest_value.hpp"
#include "unimux/core/result.hpp"
#include "unimux/core/status.hpp"
#include "unimux/core/time.hpp"
#include "unimux/device/sensor/motion/motion.hpp"
#include "unimux/pal/ports/clock.hpp"
#include "unimux/pal/ports/exti.hpp"
#include "unimux/pal/ports/gpio.hpp"
#include "unimux/pal/ports/spi.hpp"
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

namespace unimux::device
{
/**
 * @brief 加速度计量程
 */
enum class BMI088AccelRange : std::uint8_t
{
    Range3G = 0x00,     ///< 正负 3 g
    Range6G = 0x01,     ///< 正负 6 g
    Range12G = 0x02,    ///< 正负 12 g
    Range24G = 0x03,    ///< 正负 24 g
};

/**
 * @brief 陀螺仪量程
 */
enum class BMI088GyroRange : std::uint8_t
{
    Range2000 = 0x00,    ///< 正负 2000 度每秒
    Range1000 = 0x01,    ///< 正负 1000 度每秒
    Range500 = 0x02,     ///< 正负 500 度每秒
    Range250 = 0x03,     ///< 正负 250 度每秒
    Range125 = 0x04,     ///< 正负 125 度每秒
};

/**
 * @brief 加速度计输出数据率
 */
enum class BMI088AccelODR : std::uint8_t
{
    Hz12_5 = 0x05,    ///< 12.5 Hz
    Hz25 = 0x06,      ///< 25 Hz
    Hz50 = 0x07,      ///< 50 Hz
    Hz100 = 0x08,     ///< 100 Hz
    Hz200 = 0x09,     ///< 200 Hz
    Hz400 = 0x0A,     ///< 400 Hz
    Hz800 = 0x0B,     ///< 800 Hz
    Hz1600 = 0x0C,    ///< 1600 Hz
};

/**
 * @brief 陀螺仪带宽与输出数据率
 * @note 滤波带宽与输出数据率由同一个寄存器字段决定,不能分开设置;常量名里同时写出两者。
 */
enum class BMI088GyroBandwidth : std::uint8_t
{
    BW532_ODR2000Hz = 0x00,    ///< 带宽 532 Hz,采样 2000 Hz
    BW230_ODR2000Hz = 0x01,    ///< 带宽 230 Hz,采样 2000 Hz
    BW116_ODR1000Hz = 0x02,    ///< 带宽 116 Hz,采样 1000 Hz
    BW47_ODR400Hz = 0x03,      ///< 带宽 47 Hz,采样 400 Hz
    BW23_ODR200Hz = 0x04,      ///< 带宽 23 Hz,采样 200 Hz
    BW12_ODR100Hz = 0x05,      ///< 带宽 12 Hz,采样 100 Hz
    BW64_ODR200Hz = 0x06,      ///< 带宽 64 Hz,采样 200 Hz
    BW32_ODR100Hz = 0x07,      ///< 带宽 32 Hz,采样 100 Hz
};

/**
 * @brief BMI088 的配置
 * @note accel_drdy 与 gyro_drdy 为 NO_PIN 表示该路不用中断。哪根 INT 脚、写哪些寄存器
 *       取决于手册与原理图,由板级提供 drdy 使能回调。
 */
struct BMI088Config
{
    pal::Pin accel_cs{pal::NO_PIN};      ///< 加速度计片选
    pal::Pin gyro_cs{pal::NO_PIN};       ///< 陀螺仪片选
    pal::Pin accel_drdy{pal::NO_PIN};    ///< 加速度计数据就绪引脚
    pal::Pin gyro_drdy{pal::NO_PIN};     ///< 陀螺仪数据就绪引脚
    BMI088AccelRange accel_range{BMI088AccelRange::Range12G};                    ///< 加速度计量程
    BMI088GyroRange gyro_range{BMI088GyroRange::Range2000};                      ///< 陀螺仪量程
    BMI088AccelODR accel_odr{BMI088AccelODR::Hz800};                             ///< 加速度计输出数据率
    BMI088GyroBandwidth gyro_bandwidth{BMI088GyroBandwidth::BW532_ODR2000Hz};    ///< 陀螺仪带宽与输出数据率
    core::Duration online_timeout{core::ms{20}};                                 ///< 超过此时长没有新样本判为离线
};

/**
 * @brief 数据就绪输出的使能钩子,每颗芯片各一个
 * @note 由板级实现,驱动不写死寄存器地址。
 */
using BMI088DrdyControl = core::Callback<core::Status(bool enable) noexcept>;

/**
 * @brief BMI088 六轴 IMU
 */
class BMI088 final : public MotionSource, public MotionChannelSource
{
public:
    static constexpr std::uint32_t TRANSFER_TIMEOUT_MS = 5U;    ///< 单次 SPI 事务的超时,单位毫秒
    static constexpr std::uint32_t TEMP_DIV = 100U;             ///< 每多少帧附带一次温度读数

    /**
     * @brief 绑定总线与配置
     * @param spi SPI 端口
     * @param gpio 提供片选电平的端口
     * @param clock 时钟端口
     * @param config 配置
     * @param exti 外部中断端口,异步采集需要;nullptr 表示不用中断
     * @param accel_drdy_control 加速度计数据就绪的使能回调,为空时写内建寄存器
     * @param gyro_drdy_control 陀螺仪数据就绪的使能回调,为空时写内建寄存器
     */
    explicit BMI088(pal::SPIPort &spi, pal::GPIO &gpio, pal::Clock &clock,
                    const BMI088Config &config, pal::EXTIPort *exti = nullptr,
                    BMI088DrdyControl accel_drdy_control = {},
                    BMI088DrdyControl gyro_drdy_control = {}) noexcept;

    /// 不可拷贝:内部持有端口引用与中断链路状态
    BMI088(const BMI088 &) = delete;
    BMI088 &operator=(const BMI088 &) = delete;

    /**
     * @brief 完整初始化:软复位、校验 ID、配置量程与输出速率
     * @return 成功返回 Ok;片选非法返回 InvalidArgument;
     *         片选配置或总线事务失败返回对应状态
     * @note 阻塞约 100 毫秒。
     */
    [[nodiscard]] core::Status init() noexcept;

    /**
     * @brief 阻塞读取一帧加速度与陀螺仪
     * @param now 当前时刻
     * @return 成功时带样本;未初始化返回 NotInitialized;总线事务失败返回 PlatformError
     * @note 每 TEMP_DIV 帧附带一次温度读数。
     */
    [[nodiscard]] core::Result<MotionSample> read(core::TimePoint now) noexcept override;

    /**
     * @brief 判断最近一帧是否在超时窗口内
     * @param now 当前时刻
     * @return true 表示在线
     */
    [[nodiscard]] bool is_online(core::TimePoint now) const noexcept override;

    /**
     * @brief 最近一次读到的芯片温度
     * @return 温度;从未读到过时为 0
     * @note 温度不属于 MotionSample 的通道,采集器不合并它,要直接问驱动。
     *       阻塞读法每 TEMP_DIV 帧更新一次;DRDY 异步模式下由温度事务按同样分频更新。
     */
    [[nodiscard]] core::Cel temperature() const noexcept;

    /**
     * @brief 使能两路数据就绪并挂外部中断
     * @return 成功返回 Ok;配置里没给对应 drdy 或构造时没传 exti 时返回 Unsupported
     * @note 只有配置齐全才可用。
     */
    [[nodiscard]] core::Status start() noexcept;

    /**
     * @brief 关两路数据就绪并摘掉外部中断
     * @return 成功返回 Ok
     */
    [[nodiscard]] core::Status stop() noexcept;

    /**
     * @brief 是否处于中断触发的异步模式
     * @return true 表示已 start 且用中断采集
     */
    [[nodiscard]] bool is_async() const noexcept;

    /**
     * @brief 读加速度,带自己的时间戳
     * @param now 当前时刻
     * @return 成功时带三轴与采样时刻
     * @note 异步模式下取最近一帧。
     */
    [[nodiscard]] core::Result<TimedAxis<core::Mps2>> read_accel(core::TimePoint now) noexcept override;

    /**
     * @brief 读角速度,带自己的时间戳
     * @param now 当前时刻
     * @return 成功时带三轴与采样时刻
     * @note 异步模式下取最近一帧。
     */
    [[nodiscard]] core::Result<TimedAxis<core::Radps>> read_gyro(core::TimePoint now) noexcept override;

    /**
     * @brief 绑定采集链路的事件唤醒钩子
     * @param hook 钩子,空钩子表示不通知
     */
    void set_event_hook(core::EventHook hook) noexcept
    {
        event_hook_ = hook;
    }

    /**
     * @brief 累计被覆盖的边沿次数
     * @return 中断模式下因为总线在途而挂起、后又被新边沿覆盖的次数
     */
    [[nodiscard]] std::uint32_t dropped() const noexcept;

    /**
     * @brief 是否已成功初始化
     * @return true 表示 init() 成功过
     */
    [[nodiscard]] bool is_initialized() const noexcept;

    /**
     * @brief 累计成功读取的帧数
     * @return 帧数,用于判断采样是否在推进
     */
    [[nodiscard]] std::uint32_t frame_count() const noexcept;

    /**
     * @brief 累计 SPI 事务失败次数
     * @return 次数
     */
    [[nodiscard]] std::uint32_t error_count() const noexcept;

private:
    /// 写一个加速度计寄存器
    bool write_accel_reg(std::uint8_t reg, std::uint8_t value) noexcept;
    /// 写一个陀螺仪寄存器
    bool write_gyro_reg(std::uint8_t reg, std::uint8_t value) noexcept;
    /// 读加速度计的连续寄存器
    bool read_accel_regs(std::uint8_t reg, std::uint8_t *data, std::size_t size) noexcept;
    /// 读陀螺仪的连续寄存器
    bool read_gyro_regs(std::uint8_t reg, std::uint8_t *data, std::size_t size) noexcept;

    /// 初始化加速度计
    bool init_accel() noexcept;
    /// 初始化陀螺仪
    bool init_gyro() noexcept;

    /**
     * @brief 当前在途的是哪一路
     */
    enum class InFlight : std::uint8_t
    {
        None,     ///< 总线空闲
        Accel,    ///< 加速度计事务在途
        Gyro,     ///< 陀螺仪事务在途
        Temp,     ///< 加速度计温度事务在途
    };

    /**
     * @brief 一个通道的一帧原始数据
     */
    struct ChannelSlot
    {
        std::array<std::uint8_t, 6> raw{};    ///< 六字节原始数据
        core::TimePoint stamp{};              ///< 采样时刻,取数据就绪边沿而非完成时刻
    };

    /// 推进异步采集状态机
    void service() noexcept;

    /**
     * @brief 使能或关闭加速度计的数据就绪输出
     * @param enable true 为使能
     * @return 成功返回 Ok
     * @note 板级给了对应回调就用它,否则写内建寄存器。
     */
    [[nodiscard]] core::Status enable_accel_drdy(bool enable) noexcept;

    /**
     * @brief 使能或关闭陀螺仪的数据就绪输出
     * @param enable true 为使能
     * @return 成功返回 Ok
     */
    [[nodiscard]] core::Status enable_gyro_drdy(bool enable) noexcept;

    /**
     * @brief 在总线空闲时提交一路事务
     * @param which 要提交的通道
     * @return true 表示已提交
     */
    [[nodiscard]] bool submit_locked(InFlight which) noexcept;

    /**
     * @brief 加速度计数据就绪的回调
     * @param in_isr 是否来自中断上下文
     */
    void on_accel_drdy(bool in_isr) noexcept;

    /**
     * @brief 陀螺仪数据就绪的回调
     * @param in_isr 是否来自中断上下文
     */
    void on_gyro_drdy(bool in_isr) noexcept;

    /**
     * @brief SPI 事务完成的回调
     * @param in_isr 是否来自中断上下文
     * @param status 本次事务的结果
     */
    void on_complete(bool in_isr, core::Status status) noexcept;

    pal::SPIPort &spi_;      ///< SPI 端口
    pal::GPIO &gpio_;        ///< GPIO 端口
    pal::Clock &clock_;      ///< 时钟端口
    BMI088Config config_;    ///< 配置副本

    pal::CSPin accel_cs_;    ///< 加速度计片选对象
    pal::CSPin gyro_cs_;     ///< 陀螺仪片选对象

    float accel_sensitivity_{0.0f};    ///< 加速度换算系数,单位 m/s² 每 LSB
    float gyro_sensitivity_{0.0f};     ///< 角速度换算系数,单位 rad/s 每 LSB

    bool is_initialized_{false};                    ///< 是否已初始化
    std::atomic<std::uint32_t> frame_count_{0U};    ///< 成功读取的帧数
    std::atomic<std::uint32_t> error_count_{0U};    ///< SPI 事务失败次数
    core::LatestValue<core::TimePoint> last_sample_{};  ///< 最近一帧的时刻(ISR 与任务共享)
    std::atomic<bool> has_sample_{false};               ///< 是否拿到过样本
    std::atomic<float> last_temperature_c_{0.0f};   ///< 最近一次温度读数(DMA 回调与任务共享)

    pal::EXTIPort *exti_{nullptr};              ///< 外部中断端口
    BMI088DrdyControl accel_drdy_control_{};    ///< 加速度计数据就绪的使能回调
    BMI088DrdyControl gyro_drdy_control_{};     ///< 陀螺仪数据就绪的使能回调

    std::array<std::uint8_t, 8> accel_tx_{};    ///< 加速度计事务的发送缓冲,命令加 1 字节填充加 6 数据
    std::array<std::uint8_t, 8> accel_rx_{};    ///< 加速度计事务的接收缓冲
    std::array<std::uint8_t, 7> gyro_tx_{};     ///< 陀螺仪事务的发送缓冲,命令加 6 数据
    std::array<std::uint8_t, 7> gyro_rx_{};     ///< 陀螺仪事务的接收缓冲
    std::array<std::uint8_t, 4> temp_tx_{};     ///< 温度事务的发送缓冲,命令加 1 字节填充加 2 数据
    std::array<std::uint8_t, 4> temp_rx_{};     ///< 温度事务的接收缓冲

    core::LatestValue<ChannelSlot> accel_latest_{};    ///< 加速度计最近一帧
    core::LatestValue<ChannelSlot> gyro_latest_{};     ///< 陀螺仪最近一帧
    core::EventHook event_hook_{};                     ///< 采集链路的事件钩子

    core::LatestValue<core::TimePoint> accel_stamp_{};    ///< 加速度计边沿时刻(ISR 写安全)
    core::LatestValue<core::TimePoint> gyro_stamp_{};     ///< 陀螺仪边沿时刻(ISR 写安全)
    core::TimePoint active_stamp_{};                      ///< 当前在途 DMA 对应的采样边沿时刻
    std::uint64_t accel_read_version_{0U};    ///< 加速度计读取版本
    std::uint64_t gyro_read_version_{0U};     ///< 陀螺仪读取版本
    std::atomic<bool> accel_wanted_{false};    ///< 加速度计是否有挂起的请求
    std::atomic<bool> gyro_wanted_{false};     ///< 陀螺仪是否有挂起的请求
    std::atomic<bool> temp_wanted_{false};     ///< 温度是否有挂起的请求
    std::uint32_t temp_divider_{0U};           ///< 距上次读温度已经过了多少个加速度帧
    std::atomic<InFlight> in_flight_{InFlight::None};    ///< 当前在途通道
    std::atomic<bool> started_{false};                   ///< 异步采集是否已启动
    std::atomic<std::uint32_t> dropped_count_{0U};       ///< 被覆盖的边沿计数
};
}    // namespace unimux::device
