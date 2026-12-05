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
enum class ICM45686AccelRange : std::uint8_t
{
    Range32G = 0x00,
    Range16G = 0x10,
    Range8G = 0x20,
    Range4G = 0x30,
    Range2G = 0x40,
};

enum class ICM45686GyroRange : std::uint8_t
{
    Range4000 = 0x00,
    Range2000 = 0x10,
    Range1000 = 0x20,
    Range500 = 0x30,
    Range250 = 0x40,
    Range125 = 0x50,
    Range62_5 = 0x60,
    Range31_25 = 0x70,
    Range15_625 = 0x80,
};

enum class ICM45686ODR : std::uint8_t
{
    Hz6400 = 0x03,
    Hz3200 = 0x04,
    Hz1600 = 0x05,
    Hz800 = 0x06,
    Hz400 = 0x07,
    Hz200 = 0x08,
    Hz100 = 0x09,
    Hz50 = 0x0A,
    Hz25 = 0x0B,
    Hz12_5 = 0x0C,
};

struct ICM45686Config
{
    pal::Pin cs{pal::NO_PIN};
    ICM45686AccelRange accel_range{ICM45686AccelRange::Range16G};
    ICM45686GyroRange gyro_range{ICM45686GyroRange::Range2000};
    ICM45686ODR accel_odr{ICM45686ODR::Hz800};
    ICM45686ODR gyro_odr{ICM45686ODR::Hz800};
    core::Duration online_timeout{std::chrono::milliseconds{20}};
};

// ICM45686 阻塞驱动。加速度计、陀螺仪、温度在同一次 14 字节突发读取中取回。
// 低通与平均固定为 ODR/4、1 次平均,不开放配置。
class ICM45686 final : public IMUSource
{
public:
    static constexpr std::uint32_t TRANSFER_TIMEOUT_MS = 5U;

    ICM45686(pal::SPIPort &spi, pal::GPIO &gpio, pal::Clock &clock,
             const ICM45686Config &config) noexcept;

    ICM45686(const ICM45686 &) = delete;
    ICM45686 &operator=(const ICM45686 &) = delete;

    // 复位、校验 WHO_AM_I、写量程/速率/滤波,最后使能并等待稳定。阻塞约 100 ms。
    // 片选非法返回 InvalidArgument;总线事务失败返回 PlatformError,复位超时返回 Timeout。
    [[nodiscard]] core::Status init() noexcept;

    // 未初始化返回 NotInitialized,总线事务失败返回 PlatformError。
    [[nodiscard]] core::Result<IMUSample> read(core::TimePoint now) noexcept override;
    [[nodiscard]] bool is_online(core::TimePoint now) const noexcept override;

    [[nodiscard]] bool is_initialized() const noexcept;
    [[nodiscard]] std::uint32_t frame_count() const noexcept;
    [[nodiscard]] std::uint32_t error_count() const noexcept;

private:
    bool read_regs(std::uint8_t reg, std::uint8_t *data, std::size_t size) noexcept;
    bool write_regs(std::uint8_t reg, const std::uint8_t *data, std::size_t size) noexcept;
    bool write_reg(std::uint8_t reg, std::uint8_t value) noexcept;
    bool write_indirect(std::uint16_t address, std::uint8_t mask, std::uint8_t value) noexcept;

    pal::SPIPort &spi_;
    pal::GPIO &gpio_;
    pal::Clock &clock_;
    ICM45686Config config_;

    // 片选对象由板级给的 GPIO + 配置里的引脚组装,事务里直接用,不再传裸引脚。
    pal::CSPin cs_;

    float accel_sensitivity_{0.0f};    // m/s² 每 LSB
    float gyro_sensitivity_{0.0f};     // rad/s 每 LSB

    bool is_initialized_{false};
    std::uint32_t frame_count_{0U};
    std::uint32_t error_count_{0U};
    core::TimePoint last_sample_{};
    bool has_sample_{false};
};
}    // namespace unimux::device
