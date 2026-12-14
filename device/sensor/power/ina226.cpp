/**
================================================================================

          ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
          ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
          ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
          ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
          ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
           ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
last update: 2026-12-14
================================================================================
 * @brief unimux 库文件:device/sensor/power/ina226.cpp
================================================================================
 */
#include "unimux/device/sensor/power/ina226.hpp"
#include "unimux/core/codec.hpp"

#include <algorithm>
#include <cmath>

namespace unimux::device
{
namespace
{
constexpr std::uint8_t REG_CONFIG = 0x00U;
constexpr std::uint8_t REG_SHUNT_VOLTAGE = 0x01U;
constexpr std::uint8_t REG_BUS_VOLTAGE = 0x02U;
constexpr std::uint8_t REG_CALIBRATION = 0x05U;
constexpr std::uint8_t REG_MASK_ENABLE = 0x06U;
constexpr std::uint8_t REG_ALERT_LIMIT = 0x07U;
constexpr std::uint8_t REG_MANUFACTURER_ID = 0xFEU;
constexpr std::uint8_t REG_DIE_ID = 0xFFU;

constexpr std::uint16_t CONFIG_RESET_BIT = 0x8000U;
constexpr std::uint16_t CONFIG_RESERVED_BASE = 0x4000U;

constexpr std::uint16_t MASK_SOL = 0x8000U;
constexpr std::uint16_t MASK_SUL = 0x4000U;
constexpr std::uint16_t MASK_BOL = 0x2000U;
constexpr std::uint16_t MASK_BUL = 0x1000U;
constexpr std::uint16_t MASK_POL = 0x0800U;
constexpr std::uint16_t MASK_CNVR = 0x0400U;
constexpr std::uint16_t FLAG_AFF = 0x0010U;
constexpr std::uint16_t FLAG_CVRF = 0x0008U;
constexpr std::uint16_t FLAG_OVF = 0x0004U;
constexpr std::uint16_t MASK_APOL = 0x0002U;
constexpr std::uint16_t MASK_LEN = 0x0001U;

constexpr float SHUNT_VOLTAGE_LSB_V = 2.5e-6f;     // 2.5 uV / LSB
constexpr float BUS_VOLTAGE_LSB_V = 1.25e-3f;      // 1.25 mV / LSB
constexpr float SHUNT_VOLTAGE_MIN_V = -0.08192f;   // -32768 * 2.5 uV
constexpr float SHUNT_VOLTAGE_MAX_V = 0.0819175f;  // +32767 * 2.5 uV
constexpr float BUS_VOLTAGE_MAX_V = 40.95875f;     // +32767 * 1.25 mV
constexpr float CAL_CONST = 0.00512f;              // TI 手册标定常数
constexpr std::uint16_t MAX_CAL_VALUE = 32767U;
// POL 兜底自动标定值: Current_LSB = 2.5uV / R_shunt, Power_LSB = 62.5uW / R_shunt, 全量程无溢出
constexpr std::uint16_t AUTO_POL_CAL = 2048U;

constexpr bool is_valid_mode(INA226Mode mode) noexcept
{
    const auto raw = static_cast<std::uint8_t>(mode);
    return raw <= 7U && raw != 4U;
}

std::uint16_t compute_cal_from_max_current(float max_expected_current_a,
                                           float shunt_ohms,
                                           bool &in_range) noexcept
{
    const float current_lsb = max_expected_current_a / 32768.0f;
    const float cal_f = CAL_CONST / (current_lsb * shunt_ohms);
    if (!std::isfinite(cal_f) || cal_f < 1.0f || cal_f > static_cast<float>(MAX_CAL_VALUE))
    {
        in_range = false;
        return 0U;
    }
    in_range = true;
    return static_cast<std::uint16_t>(cal_f);
}
}    // namespace

INA226::INA226(pal::I2CPort &i2c, const INA226Config &config) noexcept
    : i2c_{i2c},
      config_{config}
{
}

bool INA226::is_config_valid() const noexcept
{
    if (config_.address < MIN_ADDRESS || config_.address > MAX_ADDRESS)
    {
        return false;
    }
    if (!std::isfinite(config_.shunt_ohms) || config_.shunt_ohms <= 0.0f)
    {
        return false;
    }
    if (!std::isfinite(config_.max_expected_current_a) || config_.max_expected_current_a < 0.0f)
    {
        return false;
    }
    if (config_.max_expected_current_a > 0.0f)
    {
        bool cal_ok = false;
        (void)compute_cal_from_max_current(config_.max_expected_current_a,
                                           config_.shunt_ohms, cal_ok);
        if (!cal_ok)
        {
            return false;
        }
    }
    if (static_cast<std::uint8_t>(config_.average) > 7U ||
        static_cast<std::uint8_t>(config_.bus_conversion_time) > 7U ||
        static_cast<std::uint8_t>(config_.shunt_conversion_time) > 7U ||
        !is_valid_mode(config_.mode))
    {
        return false;
    }
    return true;
}

std::uint16_t INA226::build_config_word(INA226Mode mode) const noexcept
{
    const auto avg = static_cast<std::uint16_t>(config_.average);
    const auto vbusct = static_cast<std::uint16_t>(config_.bus_conversion_time);
    const auto vshct = static_cast<std::uint16_t>(config_.shunt_conversion_time);
    const auto m = static_cast<std::uint16_t>(mode);
    return static_cast<std::uint16_t>(CONFIG_RESERVED_BASE |
                                      (avg << 9U) |
                                      (vbusct << 6U) |
                                      (vshct << 3U) |
                                      m);
}

core::Status INA226::write_reg(std::uint8_t reg, std::uint16_t value) noexcept
{
    std::uint8_t buf[3]{reg, 0U, 0U};
    core::encode_u16_be(&buf[1], value);
    return i2c_.write(config_.address, buf, sizeof(buf), config_.io_timeout);
}

core::Result<std::uint16_t> INA226::read_reg(std::uint8_t reg) noexcept
{
    std::uint8_t rx[2]{};
    const core::Status status =
        i2c_.write_read(config_.address, &reg, 1U, rx, sizeof(rx), config_.io_timeout);
    if (!status.is_ok())
    {
        return status;
    }
    return core::decode_u16_be(rx);
}

core::Status INA226::write_calibration(std::uint16_t cal) noexcept
{
    const core::Status status = write_reg(REG_CALIBRATION, cal);
    if (!status.is_ok())
    {
        return status;
    }
    cal_value_ = cal;
    // TI 手册: Power_LSB = 25 * Current_LSB = 25 * (0.00512 / (CAL * R_SHUNT))
    power_lsb_w_ = 25.0f * (CAL_CONST / (static_cast<float>(cal) * config_.shunt_ohms));
    return core::Ok;
}

core::Status INA226::init() noexcept
{
    if (sampling_.load(std::memory_order_acquire))
    {
        return {core::StatusCode::Busy, core::Source::Device};
    }
    if (!is_config_valid())
    {
        return {core::StatusCode::InvalidArgument, core::Source::Device};
    }

    initialized_ = false;
    cal_value_ = 0U;
    power_lsb_w_ = 0.0f;

    core::Status status = write_reg(REG_CONFIG, CONFIG_RESET_BIT);
    if (!status.is_ok())
    {
        return status;
    }

    if (config_.verify_chip_id)
    {
        const auto mfg = read_reg(REG_MANUFACTURER_ID);
        if (!mfg.is_ok())
        {
            return mfg.status();
        }
        if (mfg.value() != MANUFACTURER_ID)
        {
            return {core::StatusCode::PlatformError, core::Source::Device};
        }

        const auto die = read_reg(REG_DIE_ID);
        if (!die.is_ok())
        {
            return die.status();
        }
        if ((die.value() & DIE_ID_MASK) != DIE_ID_PREFIX)
        {
            return {core::StatusCode::PlatformError, core::Source::Device};
        }
    }

    status = write_reg(REG_CONFIG, build_config_word(config_.mode));
    if (!status.is_ok())
    {
        return status;
    }

    if (config_.max_expected_current_a > 0.0f)
    {
        bool cal_ok = false;
        const std::uint16_t cal = compute_cal_from_max_current(
            config_.max_expected_current_a, config_.shunt_ohms, cal_ok);
        if (!cal_ok)
        {
            return {core::StatusCode::InvalidArgument, core::Source::Device};
        }
        status = write_calibration(cal);
        if (!status.is_ok())
        {
            return status;
        }
    }

    active_mode_ = config_.mode;
    initialized_ = true;
    return core::Ok;
}

core::Status INA226::set_mode(INA226Mode mode) noexcept
{
    if (!initialized_)
    {
        return {core::StatusCode::NotInitialized, core::Source::Device};
    }
    if (sampling_.load(std::memory_order_acquire))
    {
        return {core::StatusCode::Busy, core::Source::Device};
    }
    if (!is_valid_mode(mode))
    {
        return {core::StatusCode::InvalidArgument, core::Source::Device};
    }

    const core::Status status = write_reg(REG_CONFIG, build_config_word(mode));
    if (status.is_ok())
    {
        active_mode_ = mode;
    }
    return status;
}

core::Status INA226::set_power_down(bool power_down) noexcept
{
    const INA226Mode target =
        power_down
            ? INA226Mode::PowerDown
            : (config_.mode == INA226Mode::PowerDown ? INA226Mode::ShuntAndBusContinuous
                                                     : config_.mode);
    return set_mode(target);
}

core::Status INA226::trigger_single() noexcept
{
    return set_mode(INA226Mode::ShuntAndBusTriggered);
}

core::Status INA226::configure_alert(const INA226AlertConfig &alert) noexcept
{
    if (!initialized_)
    {
        return {core::StatusCode::NotInitialized, core::Source::Device};
    }
    if (sampling_.load(std::memory_order_acquire))
    {
        return {core::StatusCode::Busy, core::Source::Device};
    }
    if (!std::isfinite(alert.limit))
    {
        return {core::StatusCode::InvalidArgument, core::Source::Device};
    }

    std::uint16_t mask_bits = 0U;
    std::uint16_t limit_reg = 0U;
    bool write_limit = true;

    switch (alert.type)
    {
    case INA226AlertType::Disabled:
        write_limit = false;
        break;

    case INA226AlertType::ConversionReady:
        mask_bits = MASK_CNVR;
        write_limit = false;
        break;

    case INA226AlertType::ShuntOverCurrent:
    case INA226AlertType::ShuntUnderCurrent:
    {
        const float shunt_v = alert.limit * config_.shunt_ohms;
        if (!std::isfinite(shunt_v) ||
            shunt_v < SHUNT_VOLTAGE_MIN_V || shunt_v > SHUNT_VOLTAGE_MAX_V)
        {
            return {core::StatusCode::InvalidArgument, core::Source::Device};
        }
        const long raw = std::lround(shunt_v / SHUNT_VOLTAGE_LSB_V);
        const long clamped = std::clamp(raw, -32768L, 32767L);
        limit_reg = static_cast<std::uint16_t>(static_cast<std::int16_t>(clamped));
        mask_bits = alert.type == INA226AlertType::ShuntOverCurrent ? MASK_SOL : MASK_SUL;
        break;
    }

    case INA226AlertType::BusOverVoltage:
    case INA226AlertType::BusUnderVoltage:
    {
        if (alert.limit < 0.0f || alert.limit > BUS_VOLTAGE_MAX_V)
        {
            return {core::StatusCode::InvalidArgument, core::Source::Device};
        }
        const long raw = std::lround(alert.limit / BUS_VOLTAGE_LSB_V);
        const long clamped = std::clamp(raw, 0L, 32767L);
        limit_reg = static_cast<std::uint16_t>(clamped);
        mask_bits = alert.type == INA226AlertType::BusOverVoltage ? MASK_BOL : MASK_BUL;
        break;
    }

    case INA226AlertType::PowerOverLimit:
    {
        if (alert.limit < 0.0f)
        {
            return {core::StatusCode::InvalidArgument, core::Source::Device};
        }
        if (cal_value_ == 0U)
        {
            const core::Status cal_status = write_calibration(AUTO_POL_CAL);
            if (!cal_status.is_ok())
            {
                return cal_status;
            }
        }
        const float raw_f = alert.limit / power_lsb_w_;
        if (!std::isfinite(raw_f) || raw_f > 65535.0f)
        {
            return {core::StatusCode::InvalidArgument, core::Source::Device};
        }
        const long raw = std::lround(raw_f);
        limit_reg = static_cast<std::uint16_t>(std::clamp(raw, 0L, 65535L));
        mask_bits = MASK_POL;
        break;
    }

    default:
        return {core::StatusCode::InvalidArgument, core::Source::Device};
    }

    if (alert.conversion_ready)
    {
        mask_bits = static_cast<std::uint16_t>(mask_bits | MASK_CNVR);
    }
    if (alert.active_high)
    {
        mask_bits = static_cast<std::uint16_t>(mask_bits | MASK_APOL);
    }
    if (alert.latch)
    {
        mask_bits = static_cast<std::uint16_t>(mask_bits | MASK_LEN);
    }

    // 先写阈值寄存器再使能掩码位,避免用旧阈值产生误告警脉冲
    if (write_limit)
    {
        const core::Status limit_status = write_reg(REG_ALERT_LIMIT, limit_reg);
        if (!limit_status.is_ok())
        {
            return limit_status;
        }
    }
    return write_reg(REG_MASK_ENABLE, mask_bits);
}

core::Result<INA226AlertFlags> INA226::read_alert_flags() noexcept
{
    if (!initialized_)
    {
        return {core::StatusCode::NotInitialized, core::Source::Device};
    }
    if (sampling_.load(std::memory_order_acquire))
    {
        return {core::StatusCode::Busy, core::Source::Device};
    }

    const auto reg = read_reg(REG_MASK_ENABLE);
    if (!reg.is_ok())
    {
        return reg.status();
    }

    const std::uint16_t value = reg.value();
    INA226AlertFlags flags{};
    flags.alert_triggered = (value & FLAG_AFF) != 0U;
    flags.conversion_ready = (value & FLAG_CVRF) != 0U;
    flags.math_overflow = (value & FLAG_OVF) != 0U;
    return flags;
}

INA226State INA226::decode_and_publish(std::int16_t shunt_raw, std::uint16_t bus_raw,
                                         core::TimePoint now) noexcept
{
    INA226State sample{};
    sample.shunt_voltage_v = static_cast<float>(shunt_raw) * SHUNT_VOLTAGE_LSB_V;
    sample.bus_voltage_v = static_cast<float>(bus_raw) * BUS_VOLTAGE_LSB_V;
    sample.current_a = sample.shunt_voltage_v / config_.shunt_ohms;
    sample.power_w = sample.bus_voltage_v * sample.current_a;
    sample.timestamp = now;
    sample.is_valid = true;

    state_.publish(sample);
    sample_count_.fetch_add(1U, std::memory_order_relaxed);
    return sample;
}

core::Result<INA226State> INA226::sample(core::TimePoint now) noexcept
{
    if (!initialized_)
    {
        return {core::StatusCode::NotInitialized, core::Source::Device};
    }
    if (sampling_.load(std::memory_order_acquire))
    {
        return {core::StatusCode::Busy, core::Source::Device};
    }

    const auto shunt_res = read_reg(REG_SHUNT_VOLTAGE);
    if (!shunt_res.is_ok())
    {
        return shunt_res.status();
    }
    const auto bus_res = read_reg(REG_BUS_VOLTAGE);
    if (!bus_res.is_ok())
    {
        return bus_res.status();
    }

    return decode_and_publish(static_cast<std::int16_t>(shunt_res.value()),
                              bus_res.value(), now);
}

core::Status INA226::sample_async(core::TimePoint now,
                                  INA226SampleCompletion on_done) noexcept
{
    if (!initialized_)
    {
        return {core::StatusCode::NotInitialized, core::Source::Device};
    }
    if (sampling_.load(std::memory_order_acquire))
    {
        return {core::StatusCode::Busy, core::Source::Device};
    }

    async_timestamp_ = now;
    sample_completion_ = on_done;
    async_phase_ = AsyncPhase::ReadingShunt;
    sampling_.store(true, std::memory_order_release);

    const pal::I2CRequest req{config_.address, &reg_shunt_addr_, 1U,
                              async_shunt_rx_, sizeof(async_shunt_rx_)};
    const core::Status submit_status = i2c_.submit(
        req,
        pal::I2CCompletion{
            [this](bool in_isr, core::Status status) noexcept
            {
                on_transport_done(in_isr, status);
            }});
    if (!submit_status.is_ok())
    {
        async_phase_ = AsyncPhase::Idle;
        sample_completion_ = {};
        sampling_.store(false, std::memory_order_release);
        return submit_status;
    }
    return core::Ok;
}

void INA226::finish_async(bool in_isr, core::Status status) noexcept
{
    const INA226SampleCompletion cb = sample_completion_;
    sample_completion_ = {};
    async_phase_ = AsyncPhase::Idle;
    last_async_status_ = status;
    sampling_.store(false, std::memory_order_release);
    if (cb.is_valid())
    {
        cb(in_isr, status);
    }
}

void INA226::on_transport_done(bool in_isr, core::Status status) noexcept
{
    if (!sampling_.load(std::memory_order_acquire))
    {
        return;
    }
    if (!status.is_ok())
    {
        finish_async(in_isr, status);
        return;
    }

    if (async_phase_ == AsyncPhase::ReadingShunt)
    {
        async_phase_ = AsyncPhase::ReadingBus;
        const pal::I2CRequest req{config_.address, &reg_bus_addr_, 1U,
                                  async_bus_rx_, sizeof(async_bus_rx_)};
        const core::Status submit_status = i2c_.submit(
            req,
            pal::I2CCompletion{
                [this](bool done_in_isr, core::Status done_status) noexcept
                {
                    on_transport_done(done_in_isr, done_status);
                }});
        if (!submit_status.is_ok())
        {
            finish_async(in_isr, submit_status);
        }
        return;
    }

    if (async_phase_ == AsyncPhase::ReadingBus)
    {
        const auto shunt_raw = static_cast<std::int16_t>(core::decode_u16_be(async_shunt_rx_));
        const auto bus_raw = core::decode_u16_be(async_bus_rx_);
        (void)decode_and_publish(shunt_raw, bus_raw, async_timestamp_);
        finish_async(in_isr, core::Ok);
    }
}

INA226State INA226::state() const noexcept
{
    return state_.read();
}

bool INA226::is_online(core::TimePoint now) const noexcept
{
    const INA226State current = state_.read();
    return current.is_valid && !core::is_stale(current.timestamp, now, config_.online_timeout);
}

bool INA226::is_sampling() const noexcept
{
    return sampling_.load(std::memory_order_acquire);
}

core::Status INA226::last_async_status() const noexcept
{
    (void)sampling_.load(std::memory_order_acquire);
    return last_async_status_;
}

std::uint32_t INA226::sample_count() const noexcept
{
    return sample_count_.load(std::memory_order_relaxed);
}

bool INA226::is_initialized() const noexcept
{
    return initialized_;
}

std::uint16_t INA226::calibration_value() const noexcept
{
    return cal_value_;
}
}    // namespace unimux::device
