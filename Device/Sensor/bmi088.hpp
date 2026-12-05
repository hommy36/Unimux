#pragma once
#include "result.hpp"
#include "status.hpp"
#include "time.hpp"
#include "Ports/clock.hpp"
#include "Ports/gpio.hpp"
#include "Ports/spi.hpp"
#include "Sensor/imu.hpp"
#include <cstddef>
#include <cstdint>

namespace unimux::device
{
enum class Bmi088AccelRange : std::uint8_t
{
    Range3G = 0x00,
    Range6G = 0x01,
    Range12G = 0x02,
    Range24G = 0x03,
};

enum class Bmi088GyroRange : std::uint8_t
{
    Range2000 = 0x00,
    Range1000 = 0x01,
    Range500 = 0x02,
    Range250 = 0x03,
    Range125 = 0x04,
};

enum class Bmi088AccelOdr : std::uint8_t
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

enum class Bmi088GyroBandwidth : std::uint8_t
{
    Bw532 = 0x00,
    Bw230 = 0x01,
    Bw116 = 0x02,
    Bw47 = 0x03,
    Bw23 = 0x04,
    Bw12 = 0x05,
    Bw64 = 0x06,
    Bw32 = 0x07,
};

struct Bmi088Config
{
    pal::Pin accel_cs{pal::NO_CS};
    pal::Pin gyro_cs{pal::NO_CS};
    Bmi088AccelRange accel_range{Bmi088AccelRange::Range12G};
    Bmi088GyroRange gyro_range{Bmi088GyroRange::Range2000};
    Bmi088AccelOdr accel_odr{Bmi088AccelOdr::Hz800};
    Bmi088GyroBandwidth gyro_bandwidth{Bmi088GyroBandwidth::Bw532};
    core::Duration online_timeout{std::chrono::milliseconds{20}};
};

// BMI088 阻塞驱动:加速度计和陀螺仪各占一个片选,共用一条 SPI。
// 构造只保存引用和换算系数,不碰硬件;片选配置和总线事务都在 init 之后发生。
class Bmi088 final : public ImuSource
{
public:
    static constexpr std::uint32_t TRANSFER_TIMEOUT_MS = 5U;
    static constexpr std::uint32_t TEMP_DIV = 100U;

    Bmi088(pal::SpiBus &spi, pal::Gpio &gpio, pal::Clock &clock,
           const Bmi088Config &config) noexcept;

    Bmi088(const Bmi088 &) = delete;
    Bmi088 &operator=(const Bmi088 &) = delete;

    // 完整初始化:软复位、校验 ID、配置量程与输出速率。阻塞约 100 ms。
    // 片选非法返回 InvalidArgument;片选配置或总线事务失败返回对应状态。
    [[nodiscard]] core::Status init() noexcept;

    // 阻塞读取一帧加速度 + 陀螺仪,每 TEMP_DIV 帧附带一次温度。
    // 未初始化返回 NotInitialized,总线事务失败返回 PlatformError。
    [[nodiscard]] core::Result<ImuSample> read(core::TimePoint now) noexcept override;

    [[nodiscard]] bool is_online(core::TimePoint now) const noexcept override;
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

    pal::SpiBus &spi_;
    pal::Gpio &gpio_;
    pal::Clock &clock_;
    Bmi088Config config_;

    float accel_sensitivity_{0.0f};    // m/s² 每 LSB
    float gyro_sensitivity_{0.0f};     // rad/s 每 LSB

    bool is_initialized_{false};
    std::uint32_t frame_count_{0U};
    std::uint32_t error_count_{0U};
    core::TimePoint last_sample_{};
    bool has_sample_{false};
    float last_temperature_c_{0.0f};
};
}    // namespace unimux::device
