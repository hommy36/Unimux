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
 * @brief 提供 ICM45686 惯性传感器的具体实现。
================================================================================
 */
#include "Sensor/icm45686.hpp"
#include "units.hpp"

namespace unimux::device
{
namespace
{
constexpr std::uint8_t REG_ACCEL_DATA_X = 0x00U;
constexpr std::uint8_t REG_PWR_MGMT0 = 0x10U;
constexpr std::uint8_t REG_INT1_STATUS0 = 0x19U;
constexpr std::uint8_t REG_ACCEL_CONFIG0 = 0x1BU;
constexpr std::uint8_t REG_GYRO_CONFIG0 = 0x1CU;
constexpr std::uint8_t REG_INTF_CONFIG1_OVRD = 0x2DU;
constexpr std::uint8_t REG_IREG_ADDR = 0x7CU;
constexpr std::uint8_t REG_IREG_DATA = 0x7EU;
constexpr std::uint8_t REG_WHO_AM_I = 0x72U;
constexpr std::uint8_t REG_MISC2 = 0x7FU;

constexpr std::uint8_t WHO_AM_I_VALUE = 0xE9U;
constexpr std::uint8_t SPI_READ = 0x80U;
constexpr std::uint8_t WRITE_MASK = 0x7FU;
constexpr std::uint8_t SOFT_RESET = 0x02U;
constexpr std::uint8_t RESET_DONE = 0x80U;
constexpr std::uint8_t INTF_SPI4_MODE0 = 0x0CU;
constexpr std::uint8_t ACCEL_MODE_LOW_NOISE = 0x03U;
constexpr std::uint8_t GYRO_MODE_LOW_NOISE = 0x03U;
constexpr std::uint8_t LPF_ODR_DIV_4 = 0x01U;
constexpr std::uint8_t LP_AVERAGING_1X = 0x00U;

constexpr std::uint16_t IREG_ACCEL_UI_LPF = 0xA583U;
constexpr std::uint16_t IREG_GYRO_UI_LPF = 0xA4ACU;
constexpr std::uint16_t IREG_ACCEL_LP_AVG = 0xA581U;
constexpr std::uint16_t IREG_GYRO_LP_AVG = 0xA4AAU;

constexpr std::uint32_t STARTUP_US = 3'000U;
constexpr std::uint32_t RESET_US = 2'000U;
constexpr std::uint32_t RESET_POLL_US = 1'000U;
constexpr std::uint32_t RESET_POLL_COUNT = 20U;
constexpr std::uint32_t INDIRECT_US = 1'000U;
constexpr std::uint32_t POWER_UP_US = 70'000U;

constexpr float ACCEL_FULL_SCALE_G = 32.0f;
constexpr float GYRO_FULL_SCALE_DPS = 4000.0f;

// PlatformError 的 detail:记录失败发生在哪一步。
constexpr std::uint8_t STEP_WHO_AM_I = 0x01U;
constexpr std::uint8_t STEP_RESET = 0x02U;
constexpr std::uint8_t STEP_CONFIG = 0x03U;
constexpr std::uint8_t STEP_INDIRECT = 0x04U;
constexpr std::uint8_t STEP_POWER = 0x05U;
constexpr std::uint8_t STEP_READ_DATA = 0x06U;

std::int16_t decode_le(const std::uint8_t *data) noexcept
{
    return static_cast<std::int16_t>(static_cast<std::uint16_t>(data[0]) |
                                     (static_cast<std::uint16_t>(data[1]) << 8U));
}

float accel_sensitivity(ICM45686AccelRange range) noexcept
{
    // 满量程从 32 g 开始,每档减半;寄存器高位就是档位序号
    const auto index = static_cast<std::uint8_t>(range) >> 4U;
    const float full_scale_g = ACCEL_FULL_SCALE_G / static_cast<float>(1UL << index);
    return full_scale_g * 9.80665f / 32768.0f;
}

float gyro_sensitivity(ICM45686GyroRange range) noexcept
{
    const auto index = static_cast<std::uint8_t>(range) >> 4U;
    const float full_scale_dps = GYRO_FULL_SCALE_DPS / static_cast<float>(1UL << index);
    return core::to_rad(core::Deg{full_scale_dps}).rad / 32768.0f;
}
}    // namespace

ICM45686::ICM45686(pal::SPIPort &spi, pal::GPIO &gpio, pal::Clock &clock,
                   const ICM45686Config &config) noexcept
    : spi_{spi},
      gpio_{gpio},
      clock_{clock},
      config_{config},
      cs_{gpio, config.cs},
      accel_sensitivity_{accel_sensitivity(config.accel_range)},
      gyro_sensitivity_{gyro_sensitivity(config.gyro_range)}
{
}

core::Status ICM45686::init() noexcept
{
    using core::Source;
    using core::StatusCode;

    if (!config_.cs.is_valid())
    {
        return {StatusCode::InvalidArgument, Source::Device};
    }

    is_initialized_ = false;

    // 片选初始为高,切换到输出模式的瞬间即保持未选中。
    UNIMUX_TRY(gpio_.set_output(config_.cs, pal::PinOutputType::PushPull, true,
                                pal::PinSpeed::VeryHigh));
    clock_.delay_us(STARTUP_US);

    std::uint8_t who_am_i = 0U;
    if (!read_regs(REG_WHO_AM_I, &who_am_i, 1U) || who_am_i != WHO_AM_I_VALUE)
    {
        return {StatusCode::PlatformError, Source::Device, STEP_WHO_AM_I};
    }

    if (!write_reg(REG_MISC2, SOFT_RESET))
    {
        return {StatusCode::PlatformError, Source::Device, STEP_RESET};
    }
    clock_.delay_us(RESET_US);

    bool is_reset_done = false;
    for (std::uint32_t attempt = 0U; attempt < RESET_POLL_COUNT; ++attempt)
    {
        std::uint8_t status = 0U;
        if (!read_regs(REG_INT1_STATUS0, &status, 1U))
        {
            return {StatusCode::PlatformError, Source::Device, STEP_RESET};
        }
        if ((status & RESET_DONE) != 0U)
        {
            is_reset_done = true;
            break;
        }
        clock_.delay_us(RESET_POLL_US);
    }
    if (!is_reset_done)
    {
        return {StatusCode::Timeout, Source::Device, STEP_RESET};
    }

    if (!write_reg(REG_INTF_CONFIG1_OVRD, INTF_SPI4_MODE0) ||
        !write_reg(REG_ACCEL_CONFIG0,
                   static_cast<std::uint8_t>(config_.accel_range) |
                       static_cast<std::uint8_t>(config_.accel_odr)) ||
        !write_reg(REG_GYRO_CONFIG0,
                   static_cast<std::uint8_t>(config_.gyro_range) |
                       static_cast<std::uint8_t>(config_.gyro_odr)))
    {
        return {StatusCode::PlatformError, Source::Device, STEP_CONFIG};
    }

    if (!write_indirect(IREG_ACCEL_UI_LPF, 0x07U, LPF_ODR_DIV_4) ||
        !write_indirect(IREG_GYRO_UI_LPF, 0x07U, LPF_ODR_DIV_4) ||
        !write_indirect(IREG_ACCEL_LP_AVG, 0x0FU, LP_AVERAGING_1X) ||
        !write_indirect(IREG_GYRO_LP_AVG, 0x1EU, LP_AVERAGING_1X))
    {
        return {StatusCode::PlatformError, Source::Device, STEP_INDIRECT};
    }

    const std::uint8_t power_mode =
        static_cast<std::uint8_t>((GYRO_MODE_LOW_NOISE << 2U) | ACCEL_MODE_LOW_NOISE);
    if (!write_reg(REG_PWR_MGMT0, power_mode))
    {
        return {StatusCode::PlatformError, Source::Device, STEP_POWER};
    }
    clock_.delay_us(POWER_UP_US);

    frame_count_ = 0U;
    error_count_ = 0U;
    has_sample_ = false;
    is_initialized_ = true;
    return core::Ok;
}

core::Result<IMUSample> ICM45686::read(core::TimePoint now) noexcept
{
    using core::Source;
    using core::StatusCode;

    if (!is_initialized_)
    {
        return {StatusCode::NotInitialized, Source::Device};
    }

    std::uint8_t raw[14]{};
    if (!read_regs(REG_ACCEL_DATA_X, raw, sizeof(raw)))
    {
        ++error_count_;
        return {StatusCode::PlatformError, Source::Device, STEP_READ_DATA};
    }

    IMUSample sample{};
    for (std::size_t axis = 0U; axis < 3U; ++axis)
    {
        sample.accel[axis] =
            core::Mps2{static_cast<float>(decode_le(&raw[axis * 2U])) * accel_sensitivity_};
        sample.gyro[axis] =
            core::Radps{static_cast<float>(decode_le(&raw[6U + axis * 2U])) * gyro_sensitivity_};
    }
    sample.temperature = core::Cel{25.0f + static_cast<float>(decode_le(&raw[12U])) / 128.0f};
    sample.timestamp = now;
    sample.is_valid = true;

    ++frame_count_;
    last_sample_ = now;
    has_sample_ = true;
    return sample;
}

bool ICM45686::is_online(core::TimePoint now) const noexcept
{
    if (!is_initialized_ || !has_sample_)
    {
        return false;
    }
    return !core::is_stale(last_sample_, now, config_.online_timeout);
}

bool ICM45686::is_initialized() const noexcept
{
    return is_initialized_;
}

std::uint32_t ICM45686::frame_count() const noexcept
{
    return frame_count_;
}

std::uint32_t ICM45686::error_count() const noexcept
{
    return error_count_;
}

bool ICM45686::read_regs(std::uint8_t reg, std::uint8_t *data, std::size_t size) noexcept
{
    constexpr std::size_t MAX_SIZE = 16U;
    if (data == nullptr || size == 0U || size > MAX_SIZE)
    {
        return false;
    }

    std::uint8_t tx[MAX_SIZE + 1U]{};
    std::uint8_t rx[MAX_SIZE + 1U]{};
    tx[0] = static_cast<std::uint8_t>(reg | SPI_READ);

    if (!spi_.write_read(&cs_, {tx, size + 1U}, {rx, size + 1U},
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

bool ICM45686::write_regs(std::uint8_t reg, const std::uint8_t *data, std::size_t size) noexcept
{
    constexpr std::size_t MAX_SIZE = 3U;
    if (data == nullptr || size == 0U || size > MAX_SIZE)
    {
        return false;
    }

    std::uint8_t tx[MAX_SIZE + 1U]{};
    tx[0] = static_cast<std::uint8_t>(reg & WRITE_MASK);
    for (std::size_t index = 0U; index < size; ++index)
    {
        tx[index + 1U] = data[index];
    }

    return spi_.write(&cs_, {tx, size + 1U}, core::ms{TRANSFER_TIMEOUT_MS}).is_ok();
}

bool ICM45686::write_reg(std::uint8_t reg, std::uint8_t value) noexcept
{
    return write_regs(reg, &value, 1U);
}

bool ICM45686::write_indirect(std::uint16_t address, std::uint8_t mask, std::uint8_t value) noexcept
{
    // 间接寄存器:先写 16 位地址,再读改写数据,最后回读校验。
    const std::uint8_t addr[2] = {static_cast<std::uint8_t>(address >> 8U),
                                  static_cast<std::uint8_t>(address)};

    if (!write_regs(REG_IREG_ADDR, addr, sizeof(addr)))
    {
        return false;
    }
    clock_.delay_us(INDIRECT_US);

    std::uint8_t current = 0U;
    if (!read_regs(REG_IREG_DATA, &current, 1U))
    {
        return false;
    }
    clock_.delay_us(INDIRECT_US);

    const std::uint8_t packet[3] = {addr[0], addr[1],
                                    static_cast<std::uint8_t>((current & static_cast<std::uint8_t>(~mask)) |
                                                              (value & mask))};
    if (!write_regs(REG_IREG_ADDR, packet, sizeof(packet)))
    {
        return false;
    }
    clock_.delay_us(INDIRECT_US);

    if (!write_regs(REG_IREG_ADDR, addr, sizeof(addr)))
    {
        return false;
    }
    clock_.delay_us(INDIRECT_US);

    if (!read_regs(REG_IREG_DATA, &current, 1U))
    {
        return false;
    }
    return (current & mask) == (value & mask);
}
}    // namespace unimux::device
