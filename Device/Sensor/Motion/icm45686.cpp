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
#include "Sensor/Motion/icm45686.hpp"
#include "units.hpp"

namespace unimux::device
{
namespace
{
constexpr std::uint8_t REG_ACCEL_DATA_X = 0x00U;
constexpr std::uint8_t REG_PWR_MGMT0 = 0x10U;
constexpr std::uint8_t REG_INT1_CONFIG0 = 0x16U;
constexpr std::uint8_t REG_INT1_CONFIG1 = 0x17U;
constexpr std::uint8_t REG_INT1_CONFIG2 = 0x18U;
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
// INT1_CONFIG0 的 DRDY 使能位(推挽、锁存、高有效)。
// 取自可用的 EXAMEN 6P AHRS 工程配置,与上升沿 EXTI 匹配。
constexpr std::uint8_t INT_DRDY_ENABLE = 0x04U;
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
                   const ICM45686Config &config, pal::EXTIPort *exti,
                   ICM45686DrdyControl drdy_control) noexcept
    : spi_{spi},
      gpio_{gpio},
      clock_{clock},
      config_{config},
      cs_{gpio, config.cs},
      exti_{exti},
      drdy_control_{drdy_control},
      accel_sensitivity_{accel_sensitivity(config.accel_range)},
      gyro_sensitivity_{gyro_sensitivity(config.gyro_range)}
{
    // 突发读的请求:首字节是寄存器号加读位,其余补 0 产生时钟。
    tx_[0] = static_cast<std::uint8_t>(REG_ACCEL_DATA_X | SPI_READ);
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

    frame_count_.store(0U);
    error_count_.store(0U);
    dropped_count_.store(0U);
    has_sample_ = false;
    is_initialized_ = true;
    return core::Ok;
}

MotionSample ICM45686::to_sample(const std::array<std::uint8_t, BURST_SIZE> &raw,
                              core::TimePoint stamp) const noexcept
{
    MotionSample sample{};
    for (std::size_t axis = 0U; axis < 3U; ++axis)
    {
        sample.accel[axis] =
            core::Mps2{static_cast<float>(decode_le(&raw[axis * 2U])) * accel_sensitivity_};
        sample.gyro[axis] =
            core::Radps{static_cast<float>(decode_le(&raw[6U + axis * 2U])) * gyro_sensitivity_};
    }
    sample.temperature = core::Cel{25.0f + static_cast<float>(decode_le(&raw[12U])) / 128.0f};
    sample.timestamp = stamp;
    sample.fresh = MotionChannels::Accel | MotionChannels::Gyro;
    sample.is_valid = true;
    return sample;
}

core::Result<MotionSample> ICM45686::read(core::TimePoint now) noexcept
{
    using core::Source;
    using core::StatusCode;

    if (!is_initialized_)
    {
        return {StatusCode::NotInitialized, Source::Device};
    }

    // 中断触发模式:不再发起总线事务,只取中断链路刚发布的那一帧。
    // 没有新帧返回 NotReady —— 让上层按真实 ODR 决定这一拍要不要推进滤波器,
    // 而不是拿同一帧反复积分。
    if (is_async())
    {
        const std::uint32_t version = latest_.version();
        if (version == 0U || version == last_read_version_)
        {
            return {StatusCode::NotReady, Source::Device};
        }
        last_read_version_ = version;
        const Pending pending = latest_.read();
        last_sample_ = pending.stamp;
        has_sample_ = true;
        return to_sample(pending.raw, pending.stamp);
    }

    std::uint8_t raw[BURST_SIZE]{};
    if (!read_regs(REG_ACCEL_DATA_X, raw, sizeof(raw)))
    {
        error_count_.fetch_add(1U);
        return {StatusCode::PlatformError, Source::Device, STEP_READ_DATA};
    }

    std::array<std::uint8_t, BURST_SIZE> burst{};
    std::copy_n(raw, BURST_SIZE, burst.begin());
    const MotionSample sample = to_sample(burst, now);

    frame_count_.fetch_add(1U);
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

// ---------- 中断触发 DMA ----------

bool ICM45686::is_async() const noexcept
{
    return started_.load(std::memory_order_acquire);
}

bool ICM45686::submit_locked() noexcept
{
    const pal::SPISegment segment{tx_.data(), tx_.size(), rx_.data(), rx_.size()};
    const core::Status status = spi_.submit(pal::SPIRequest{&cs_, {&segment, 1U}},
                                            pal::SPICompletion{&ICM45686::on_complete, this});
    if (!status.is_ok())
    {
        return false;
    }
    return true;
}

core::Status ICM45686::enable_drdy(bool enable) noexcept
{
    using core::Source;
    using core::StatusCode;

    if (drdy_control_.is_valid())
    {
        return drdy_control_(enable);
    }

    // INT1_CONFIG0 的 DRDY 使能位;CONFIG1/2 保持 0(推挽、锁存、高有效)
    if (!write_reg(REG_INT1_CONFIG0, enable ? INT_DRDY_ENABLE : 0x00U) ||
        !write_reg(REG_INT1_CONFIG1, 0x00U) || !write_reg(REG_INT1_CONFIG2, 0x00U))
    {
        return {StatusCode::PlatformError, Source::Device};
    }
    return core::Ok;
}

core::Status ICM45686::start() noexcept
{
    using core::Source;
    using core::StatusCode;

    if (!is_initialized_)
    {
        return {StatusCode::NotInitialized, Source::Device};
    }
    if (exti_ == nullptr || !config_.drdy.is_valid())
    {
        // 没接数据就绪线就只能用阻塞读法
        return {StatusCode::Unsupported, Source::Device};
    }
    if (started_.load(std::memory_order_acquire))
    {
        return core::Ok;
    }

    // 先让传感器开始拉 DRDY,再挂中断:反过来的话挂上到使能之间那段没有任何边沿,
    // 而上电初期少一帧比收到一个还没配置好的中断安全。
    const core::Status enabled = enable_drdy(true);
    if (!enabled.is_ok())
    {
        return enabled;
    }

    const core::Status attached = exti_->attach(config_.drdy, pal::Edge::Rising, pal::PinPull::None,
                                                pal::EXTICallback{&ICM45686::on_drdy, this});
    if (!attached.is_ok())
    {
        (void)enable_drdy(false);
        return attached;
    }

    in_flight_.store(false, std::memory_order_release);
    started_.store(true, std::memory_order_release);
    return core::Ok;
}

core::Status ICM45686::stop() noexcept
{
    using core::Source;
    using core::StatusCode;

    if (!started_.load(std::memory_order_acquire))
    {
        return core::Ok;
    }
    started_.store(false, std::memory_order_release);

    if (exti_ != nullptr && config_.drdy.is_valid())
    {
        const core::Status detached = exti_->detach(config_.drdy);
        if (!detached.is_ok() && detached.code != StatusCode::InvalidArgument)
        {
            return detached;
        }
    }
    (void)enable_drdy(false);
    return core::Ok;
}

void ICM45686::on_drdy(void *context, bool in_isr) noexcept
{
    (void)in_isr;
    auto *self = static_cast<ICM45686 *>(context);

    // 采样时刻取 DRDY 边沿,不是 DMA 完成时刻:完成时刻含传输时长和中断排队抖动。
    self->drdy_stamp_ = self->clock_.now();

    // 上一帧还在途:这次 DRDY 的数据只能丢,但计数,便于判断总线是否过载
    if (self->in_flight_.exchange(true, std::memory_order_acq_rel))
    {
        self->dropped_count_.fetch_add(1U);
        return;
    }
    if (!self->submit_locked())
    {
        self->in_flight_.store(false, std::memory_order_release);
        self->error_count_.fetch_add(1U);
    }
}

void ICM45686::on_complete(void *context, bool in_isr, core::Status status) noexcept
{
    auto *self = static_cast<ICM45686 *>(context);
    self->in_flight_.store(false, std::memory_order_release);

    if (!status.is_ok())
    {
        self->error_count_.fetch_add(1U);
        return;
    }

    Pending pending{};
    // rx_[0] 是读命令期间的填充字节,数据从 rx_[1] 开始
    std::copy_n(self->rx_.begin() + 1, BURST_SIZE, pending.raw.begin());
    pending.stamp = self->drdy_stamp_;
    self->latest_.publish(pending);
    self->frame_count_.fetch_add(1U);
    self->event_hook_.fire(in_isr);
}

bool ICM45686::is_initialized() const noexcept
{
    return is_initialized_;
}

std::uint32_t ICM45686::frame_count() const noexcept
{
    return frame_count_.load(std::memory_order_relaxed);
}

std::uint32_t ICM45686::error_count() const noexcept
{
    return error_count_.load(std::memory_order_relaxed);
}

std::uint32_t ICM45686::dropped() const noexcept
{
    return dropped_count_.load(std::memory_order_relaxed);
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
