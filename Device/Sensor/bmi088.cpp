/**
================================================================================

          ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
          ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
          ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
          ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
          ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
           ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝

last update: 2026-12-01
================================================================================
 * @brief 提供 BMI088 惯性传感器的具体实现。
================================================================================
 */
#include "Sensor/bmi088.hpp"

namespace unimux::device
{
namespace
{
// 加速度计寄存器
constexpr std::uint8_t ACC_CHIP_ID = 0x00U;
constexpr std::uint8_t ACC_CHIP_ID_VALUE = 0x1EU;
constexpr std::uint8_t ACC_DATA = 0x12U;    // 0x12~0x17: X/Y/Z 各 2 字节
constexpr std::uint8_t ACC_TEMP = 0x22U;
constexpr std::uint8_t ACC_CONF = 0x40U;
constexpr std::uint8_t ACC_RANGE = 0x41U;
constexpr std::uint8_t ACC_PWR_CONF = 0x7CU;
constexpr std::uint8_t ACC_PWR_CTRL = 0x7DU;
constexpr std::uint8_t ACC_SOFTRESET = 0x7EU;

// 陀螺仪寄存器
constexpr std::uint8_t GYRO_CHIP_ID = 0x00U;
constexpr std::uint8_t GYRO_CHIP_ID_VALUE = 0x0FU;
constexpr std::uint8_t GYRO_DATA = 0x02U;    // 0x02~0x07: X/Y/Z 各 2 字节
constexpr std::uint8_t GYRO_RANGE = 0x0FU;
constexpr std::uint8_t GYRO_BANDWIDTH = 0x10U;
constexpr std::uint8_t GYRO_LPM1 = 0x11U;
constexpr std::uint8_t GYRO_SOFTRESET = 0x14U;

constexpr std::uint8_t SOFT_RESET_VALUE = 0xB6U;
constexpr std::uint8_t ACC_PWR_CTRL_ON = 0x04U;
constexpr std::uint8_t ACC_CONF_NORMAL = 0x20U;
constexpr std::uint8_t ACC_CONF_MUST_SET = 0x80U;
constexpr std::uint8_t GYRO_BANDWIDTH_MUST_SET = 0x80U;
constexpr std::uint8_t GYRO_NORMAL_MODE = 0x00U;
constexpr std::uint8_t READ_BIT = 0x80U;
constexpr std::uint8_t WRITE_MASK = 0x7FU;

constexpr std::uint32_t ACCEL_RESET_US = 80'000U;
constexpr std::uint32_t GYRO_RESET_US = 30'000U;
constexpr std::uint32_t POWER_UP_US = 5'000U;

constexpr float TEMP_FACTOR = 0.125f;
constexpr float TEMP_OFFSET = 23.0f;

// PlatformError 的 detail:记录失败发生在哪一步。
constexpr std::uint8_t STEP_INIT_ACCEL = 0x01U;
constexpr std::uint8_t STEP_INIT_GYRO = 0x02U;
constexpr std::uint8_t STEP_READ_ACCEL = 0x03U;
constexpr std::uint8_t STEP_READ_GYRO = 0x04U;

std::int16_t decode_le(const std::uint8_t *data) noexcept
{
    return static_cast<std::int16_t>(static_cast<std::uint16_t>(data[0]) |
                                     (static_cast<std::uint16_t>(data[1]) << 8U));
}

float accel_sensitivity(BMI088AccelRange range) noexcept
{
    // 数据手册灵敏度,m/s² 每 LSB
    switch (range)
    {
        case BMI088AccelRange::Range3G:
            return 0.0008974358974f;
        case BMI088AccelRange::Range6G:
            return 0.00179443359375f;
        case BMI088AccelRange::Range12G:
            return 0.0035888671875f;
        case BMI088AccelRange::Range24G:
            return 0.007177734375f;
    }
    return 0.0035888671875f;
}

float gyro_sensitivity(BMI088GyroRange range) noexcept
{
    // 满量程除以 32768,再换算为 rad/s
    switch (range)
    {
        case BMI088GyroRange::Range2000:
            return 0.001065264436f;
        case BMI088GyroRange::Range1000:
            return 0.000532632218f;
        case BMI088GyroRange::Range500:
            return 0.000266316109f;
        case BMI088GyroRange::Range250:
            return 0.000133158054f;
        case BMI088GyroRange::Range125:
            return 0.000066579027f;
    }
    return 0.001065264436f;
}
}    // namespace

BMI088::BMI088(pal::SPIPort &spi, pal::GPIO &gpio, pal::Clock &clock,
               const BMI088Config &config) noexcept
    : spi_{spi},
      gpio_{gpio},
      clock_{clock},
      config_{config},
      accel_cs_{gpio, config.accel_cs},
      gyro_cs_{gpio, config.gyro_cs},
      accel_sensitivity_{accel_sensitivity(config.accel_range)},
      gyro_sensitivity_{gyro_sensitivity(config.gyro_range)}
{
}

core::Status BMI088::init() noexcept
{
    using core::Source;
    using core::StatusCode;

    if (!config_.accel_cs.is_valid() || !config_.gyro_cs.is_valid() ||
        config_.accel_cs == config_.gyro_cs)
    {
        return {StatusCode::InvalidArgument, Source::Device};
    }

    is_initialized_ = false;

    // 两路片选初始为高,切换到输出模式的瞬间即保持未选中。
    UNIMUX_TRY(gpio_.set_output(config_.accel_cs, pal::PinOutputType::PushPull, true,
                                pal::PinSpeed::VeryHigh));
    UNIMUX_TRY(gpio_.set_output(config_.gyro_cs, pal::PinOutputType::PushPull, true,
                                pal::PinSpeed::VeryHigh));

    if (!init_accel())
    {
        return {StatusCode::PlatformError, Source::Device, STEP_INIT_ACCEL};
    }
    if (!init_gyro())
    {
        return {StatusCode::PlatformError, Source::Device, STEP_INIT_GYRO};
    }

    frame_count_ = 0U;
    error_count_ = 0U;
    has_sample_ = false;
    is_initialized_ = true;
    return core::Ok;
}

core::Result<IMUSample> BMI088::read(core::TimePoint now) noexcept
{
    using core::Source;
    using core::StatusCode;

    if (!is_initialized_)
    {
        return {StatusCode::NotInitialized, Source::Device};
    }

    std::uint8_t accel_raw[6]{};
    if (!read_accel_regs(ACC_DATA, accel_raw, sizeof(accel_raw)))
    {
        ++error_count_;
        return {StatusCode::PlatformError, Source::Device, STEP_READ_ACCEL};
    }

    std::uint8_t gyro_raw[6]{};
    if (!read_gyro_regs(GYRO_DATA, gyro_raw, sizeof(gyro_raw)))
    {
        ++error_count_;
        return {StatusCode::PlatformError, Source::Device, STEP_READ_GYRO};
    }

    // 温度变化慢,按帧数分频读取,失败不影响本帧数据。
    if ((frame_count_ % TEMP_DIV) == 0U)
    {
        std::uint8_t temperature_raw[2]{};
        if (read_accel_regs(ACC_TEMP, temperature_raw, sizeof(temperature_raw)))
        {
            std::int16_t raw = static_cast<std::int16_t>(
                (static_cast<std::uint16_t>(temperature_raw[0]) << 3U) |
                (static_cast<std::uint16_t>(temperature_raw[1]) >> 5U));
            if (raw > 1023)
            {
                raw = static_cast<std::int16_t>(raw - 2048);
            }
            last_temperature_c_ = static_cast<float>(raw) * TEMP_FACTOR + TEMP_OFFSET;
        }
        else
        {
            ++error_count_;
        }
    }

    IMUSample sample{};
    for (std::size_t axis = 0U; axis < 3U; ++axis)
    {
        sample.accel[axis] =
            core::Mps2{static_cast<float>(decode_le(&accel_raw[axis * 2U])) * accel_sensitivity_};
        sample.gyro[axis] =
            core::Radps{static_cast<float>(decode_le(&gyro_raw[axis * 2U])) * gyro_sensitivity_};
    }
    sample.temperature = core::Cel{last_temperature_c_};
    sample.timestamp = now;
    sample.is_valid = true;

    ++frame_count_;
    last_sample_ = now;
    has_sample_ = true;
    return sample;
}

bool BMI088::is_online(core::TimePoint now) const noexcept
{
    if (!is_initialized_ || !has_sample_)
    {
        return false;
    }
    return !core::is_stale(last_sample_, now, config_.online_timeout);
}

bool BMI088::is_initialized() const noexcept
{
    return is_initialized_;
}

std::uint32_t BMI088::frame_count() const noexcept
{
    return frame_count_;
}

std::uint32_t BMI088::error_count() const noexcept
{
    return error_count_;
}

bool BMI088::write_accel_reg(std::uint8_t reg, std::uint8_t value) noexcept
{
    const std::uint8_t tx[2] = {static_cast<std::uint8_t>(reg & WRITE_MASK), value};
    return spi_.write(&accel_cs_, {tx, sizeof(tx)}, core::ms{TRANSFER_TIMEOUT_MS}).is_ok();
}

bool BMI088::write_gyro_reg(std::uint8_t reg, std::uint8_t value) noexcept
{
    const std::uint8_t tx[2] = {static_cast<std::uint8_t>(reg & WRITE_MASK), value};
    return spi_.write(&gyro_cs_, {tx, sizeof(tx)}, core::ms{TRANSFER_TIMEOUT_MS}).is_ok();
}

bool BMI088::read_accel_regs(std::uint8_t reg, std::uint8_t *data, std::size_t size) noexcept
{
    // 加速度计读事务:1 字节命令 + 1 字节等待 + 数据
    constexpr std::size_t MAX_SIZE = 6U;
    if (data == nullptr || size == 0U || size > MAX_SIZE)
    {
        return false;
    }

    std::uint8_t tx[MAX_SIZE + 2U]{};
    std::uint8_t rx[MAX_SIZE + 2U]{};
    tx[0] = static_cast<std::uint8_t>(reg | READ_BIT);

    if (!spi_.write_read(&accel_cs_, {tx, size + 2U}, {rx, size + 2U},
                         core::ms{TRANSFER_TIMEOUT_MS}))
    {
        return false;
    }

    for (std::size_t index = 0U; index < size; ++index)
    {
        data[index] = rx[index + 2U];
    }
    return true;
}

bool BMI088::read_gyro_regs(std::uint8_t reg, std::uint8_t *data, std::size_t size) noexcept
{
    // 陀螺仪读事务:1 字节命令 + 数据,没有等待字节
    constexpr std::size_t MAX_SIZE = 6U;
    if (data == nullptr || size == 0U || size > MAX_SIZE)
    {
        return false;
    }

    std::uint8_t tx[MAX_SIZE + 1U]{};
    std::uint8_t rx[MAX_SIZE + 1U]{};
    tx[0] = static_cast<std::uint8_t>(reg | READ_BIT);

    if (!spi_.write_read(&gyro_cs_, {tx, size + 1U}, {rx, size + 1U},
                         core::ms{TRANSFER_TIMEOUT_MS}))
    {
        return false;
    }

    for (std::size_t index = 0U; index < size; ++index)
    {
        data[index] = rx[index + 1U];
    }
    return true;
}

bool BMI088::init_accel() noexcept
{
    if (!write_accel_reg(ACC_SOFTRESET, SOFT_RESET_VALUE))
    {
        return false;
    }
    clock_.delay_us(ACCEL_RESET_US);

    std::uint8_t chip_id = 0U;
    if (!read_accel_regs(ACC_CHIP_ID, &chip_id, 1U) || chip_id != ACC_CHIP_ID_VALUE)
    {
        return false;
    }

    if (!write_accel_reg(ACC_PWR_CTRL, ACC_PWR_CTRL_ON) ||
        !write_accel_reg(ACC_PWR_CONF, 0x00U))
    {
        return false;
    }
    clock_.delay_us(POWER_UP_US);

    const std::uint8_t config = static_cast<std::uint8_t>(
        ACC_CONF_MUST_SET | ACC_CONF_NORMAL | static_cast<std::uint8_t>(config_.accel_odr));
    return write_accel_reg(ACC_CONF, config) &&
           write_accel_reg(ACC_RANGE, static_cast<std::uint8_t>(config_.accel_range));
}

bool BMI088::init_gyro() noexcept
{
    if (!write_gyro_reg(GYRO_SOFTRESET, SOFT_RESET_VALUE))
    {
        return false;
    }
    clock_.delay_us(GYRO_RESET_US);

    std::uint8_t chip_id = 0U;
    if (!read_gyro_regs(GYRO_CHIP_ID, &chip_id, 1U) || chip_id != GYRO_CHIP_ID_VALUE)
    {
        return false;
    }

    const std::uint8_t bandwidth = static_cast<std::uint8_t>(
        GYRO_BANDWIDTH_MUST_SET | static_cast<std::uint8_t>(config_.gyro_bandwidth));
    return write_gyro_reg(GYRO_RANGE, static_cast<std::uint8_t>(config_.gyro_range)) &&
           write_gyro_reg(GYRO_BANDWIDTH, bandwidth) &&
           write_gyro_reg(GYRO_LPM1, GYRO_NORMAL_MODE);
}
}    // namespace unimux::device
