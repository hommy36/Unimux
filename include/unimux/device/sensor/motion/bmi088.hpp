/**
================================================================================

          ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
          ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
          ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
          ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
          ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
           ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
last update: 2026-12-06
================================================================================
 * @brief 数据就绪输出的使能钩子(每颗芯片各一个)
================================================================================
 */
#pragma once
#include "unimux/core/event_hook.hpp"
#include "unimux/core/latest_value.hpp"
#include "unimux/core/result.hpp"
#include "unimux/core/status.hpp"
#include "unimux/core/time.hpp"
#include "unimux/pal/ports/clock.hpp"
#include "unimux/pal/ports/exti.hpp"
#include "unimux/pal/ports/gpio.hpp"
#include "unimux/pal/ports/spi.hpp"
#include "unimux/device/sensor/motion/motion.hpp"
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

namespace unimux::device
{
enum class BMI088AccelRange : std::uint8_t
{
    Range3G = 0x00,
    Range6G = 0x01,
    Range12G = 0x02,
    Range24G = 0x03,
};

enum class BMI088GyroRange : std::uint8_t
{
    Range2000 = 0x00,
    Range1000 = 0x01,
    Range500 = 0x02,
    Range250 = 0x03,
    Range125 = 0x04,
};

enum class BMI088AccelODR : std::uint8_t
{
    Hz12_5 = 0x05,
    Hz25 = 0x06,
    Hz50 = 0x07,
    Hz100 = 0x08,
    Hz200 = 0x09,
    Hz400 = 0x0A,
    Hz800 = 0x0B,
    Hz1600 = 0x0C,
};

enum class BMI088GyroBandwidth : std::uint8_t
{
    BW532 = 0x00,
    BW230 = 0x01,
    BW116 = 0x02,
    BW47 = 0x03,
    BW23 = 0x04,
    BW12 = 0x05,
    BW64 = 0x06,
    BW32 = 0x07,
};

// 两颗芯片各自的数据就绪脚。NO_PIN 表示该路不用中断。
// 哪根 INT 脚、写哪些寄存器取决于手册与原理图,由板级提供 drdy 使能回调。
struct BMI088Config
{
    pal::Pin accel_cs{pal::NO_PIN};
    pal::Pin gyro_cs{pal::NO_PIN};
    pal::Pin accel_drdy{pal::NO_PIN};
    pal::Pin gyro_drdy{pal::NO_PIN};
    BMI088AccelRange accel_range{BMI088AccelRange::Range12G};
    BMI088GyroRange gyro_range{BMI088GyroRange::Range2000};
    BMI088AccelODR accel_odr{BMI088AccelODR::Hz800};
    BMI088GyroBandwidth gyro_bandwidth{BMI088GyroBandwidth::BW532};
    core::Duration online_timeout{std::chrono::milliseconds{20}};
};

/**
 * @brief 数据就绪输出的使能钩子(每颗芯片各一个)
 * @note 由板级实现,驱动不写死寄存器地址。
 */
using BMI088DrdyControl = core::Callback<core::Status(bool enable) noexcept>;

// BMI088 驱动:加速度计和陀螺仪各占一个片选,共用一条 SPI。
// 构造只保存引用和换算系数,不碰硬件;片选配置和总线事务都在 init 之后发生。
//
// 两颗芯片各自有数据就绪输出,所以两路可以独立、异步地采集;
// 因为共用一条 SPI,异步事务必须串行化:一路在途时另一路挂起,完成回调里补发。
// 这也是本驱动实现 MotionChannelSource 而不是只做 MotionSource 的原因——
// 两路的时间戳天然不同,合并成一帧是假装时间对齐。
class BMI088 final : public MotionSource, public MotionChannelSource
{
public:
    static constexpr std::uint32_t TRANSFER_TIMEOUT_MS = 5U;
    static constexpr std::uint32_t TEMP_DIV = 100U;

    BMI088(pal::SPIPort &spi, pal::GPIO &gpio, pal::Clock &clock,
           const BMI088Config &config, pal::EXTIPort *exti = nullptr,
           BMI088DrdyControl accel_drdy_control = {},
           BMI088DrdyControl gyro_drdy_control = {}) noexcept;

    BMI088(const BMI088 &) = delete;
    BMI088 &operator=(const BMI088 &) = delete;

    // 完整初始化:软复位、校验 ID、配置量程与输出速率。阻塞约 100 ms。
    // 片选非法返回 InvalidArgument;片选配置或总线事务失败返回对应状态。
    [[nodiscard]] core::Status init() noexcept;

    // 阻塞读取一帧加速度 + 陀螺仪,每 TEMP_DIV 帧附带一次温度。
    // 未初始化返回 NotInitialized,总线事务失败返回 PlatformError。
    [[nodiscard]] core::Result<MotionSample> read(core::TimePoint now) noexcept override;

    [[nodiscard]] bool is_online(core::TimePoint now) const noexcept override;
    // ---- 中断触发 DMA ----
    //
    // 使能两路数据就绪并挂 EXTI。只有配置里给了对应 drdy 且构造时传了 exti 才可用。
    [[nodiscard]] core::Status start() noexcept;
    [[nodiscard]] core::Status stop() noexcept;
    [[nodiscard]] bool is_async() const noexcept;

    // 分体读法:各通道独立时间戳(异步模式下取最近一帧)
    [[nodiscard]] core::Result<TimedAxis<core::Mps2>> read_accel(core::TimePoint now) noexcept override;
    [[nodiscard]] core::Result<TimedAxis<core::Radps>> read_gyro(core::TimePoint now) noexcept override;

    // 采集链路的事件唤醒钩子
    void set_event_hook(core::EventHook hook) noexcept
    {
        event_hook_ = hook;
    }

    // 中断模式下因为总线在途而挂起后又被新边沿覆盖的次数
    [[nodiscard]] std::uint32_t dropped() const noexcept;

    [[nodiscard]] bool is_initialized() const noexcept;

    // 成功读取的帧数,用于判断采样是否在推进。
    [[nodiscard]] std::uint32_t frame_count() const noexcept;

    // SPI 事务失败次数。
    [[nodiscard]] std::uint32_t error_count() const noexcept;

private:
    bool write_accel_reg(std::uint8_t reg, std::uint8_t value) noexcept;
    bool write_gyro_reg(std::uint8_t reg, std::uint8_t value) noexcept;
    bool read_accel_regs(std::uint8_t reg, std::uint8_t *data, std::size_t size) noexcept;
    bool read_gyro_regs(std::uint8_t reg, std::uint8_t *data, std::size_t size) noexcept;

    bool init_accel() noexcept;
    bool init_gyro() noexcept;

    // ---- 中断触发 DMA ----
    enum class InFlight : std::uint8_t
    {
        None,
        Accel,
        Gyro,
    };

    // 一个通道的一帧原始数据 + 它的采样时刻(DRDY 边沿,不是完成时刻)
    struct ChannelSlot
    {
        std::array<std::uint8_t, 6> raw{};
        core::TimePoint stamp{};
    };

    void service() noexcept;
    // 两颗芯片各自的数据就绪输出使能。板级给了对应回调就用它,否则写内建寄存器。
    [[nodiscard]] core::Status enable_accel_drdy(bool enable) noexcept;
    [[nodiscard]] core::Status enable_gyro_drdy(bool enable) noexcept;
    [[nodiscard]] bool submit_locked(InFlight which) noexcept;
    void on_accel_drdy(bool in_isr) noexcept;
    void on_gyro_drdy(bool in_isr) noexcept;
    void on_complete(bool in_isr, core::Status status) noexcept;

    pal::SPIPort &spi_;
    pal::GPIO &gpio_;
    pal::Clock &clock_;
    BMI088Config config_;

    // 片选对象由板级给的 GPIO + 配置里的引脚组装,事务里直接用,不再传裸引脚。
    pal::CSPin accel_cs_;
    pal::CSPin gyro_cs_;

    float accel_sensitivity_{0.0f};    // m/s² 每 LSB
    float gyro_sensitivity_{0.0f};     // rad/s 每 LSB

    bool is_initialized_{false};
    std::atomic<std::uint32_t> frame_count_{0U};
    std::atomic<std::uint32_t> error_count_{0U};
    core::TimePoint last_sample_{};
    bool has_sample_{false};
    float last_temperature_c_{0.0f};

    pal::EXTIPort *exti_{nullptr};
    BMI088DrdyControl accel_drdy_control_{};
    BMI088DrdyControl gyro_drdy_control_{};

    std::array<std::uint8_t, 8> accel_tx_{};    // reg|0x80 + 1 填充 + 6 数据
    std::array<std::uint8_t, 8> accel_rx_{};
    std::array<std::uint8_t, 7> gyro_tx_{};     // reg|0x80 + 6 数据
    std::array<std::uint8_t, 7> gyro_rx_{};

    core::LatestValue<ChannelSlot> accel_latest_{};
    core::LatestValue<ChannelSlot> gyro_latest_{};
    core::EventHook event_hook_{};

    core::TimePoint accel_stamp_{};    // 只在中断链路里读写
    core::TimePoint gyro_stamp_{};
    std::uint32_t accel_read_version_{0U};
    std::uint32_t gyro_read_version_{0U};
    std::atomic<bool> accel_wanted_{false};
    std::atomic<bool> gyro_wanted_{false};
    std::atomic<InFlight> in_flight_{InFlight::None};
    std::atomic<bool> started_{false};
    std::atomic<std::uint32_t> dropped_count_{0U};
};
}    // namespace unimux::device
