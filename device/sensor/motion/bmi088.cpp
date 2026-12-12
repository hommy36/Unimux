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
 * @brief unimux 库文件:device/sensor/motion/bmi088.cpp
================================================================================
 */
#include "unimux/device/sensor/motion/bmi088.hpp"
#include "unimux/core/codec.hpp"

namespace unimux::device
{
namespace
{
// 加速度计寄存器地址
constexpr std::uint8_t REG_ACC_CHIP_ID = 0x00U;
constexpr std::uint8_t REG_ACC_DATA = 0x12U;    // 0x12~0x17: X/Y/Z 各 2 字节
constexpr std::uint8_t REG_ACC_TEMP = 0x22U;
constexpr std::uint8_t REG_ACC_CONF = 0x40U;
constexpr std::uint8_t REG_ACC_RANGE = 0x41U;
constexpr std::uint8_t REG_ACC_INT1_IO_CTRL = 0x53U;
constexpr std::uint8_t REG_ACC_INT_MAP_DATA = 0x58U;
constexpr std::uint8_t REG_ACC_PWR_CONF = 0x7CU;
constexpr std::uint8_t REG_ACC_PWR_CTRL = 0x7DU;
constexpr std::uint8_t REG_ACC_SOFTRESET = 0x7EU;

// 陀螺仪寄存器地址
constexpr std::uint8_t REG_GYRO_CHIP_ID = 0x00U;
constexpr std::uint8_t REG_GYRO_DATA = 0x02U;    // 0x02~0x07: X/Y/Z 各 2 字节
constexpr std::uint8_t REG_GYRO_RANGE = 0x0FU;
constexpr std::uint8_t REG_GYRO_BANDWIDTH = 0x10U;
constexpr std::uint8_t REG_GYRO_LPM1 = 0x11U;
constexpr std::uint8_t REG_GYRO_SOFTRESET = 0x14U;
constexpr std::uint8_t REG_GYRO_CTRL = 0x15U;
constexpr std::uint8_t REG_GYRO_INT3_INT4_IO_CONF = 0x16U;
constexpr std::uint8_t REG_GYRO_INT3_INT4_IO_MAP = 0x18U;

// 寄存器取值:地址用 REG_ 前缀,取值与位定义不带,两类常量不混在一起
constexpr std::uint8_t ACC_CHIP_ID_VALUE = 0x1EU;
constexpr std::uint8_t ACC_PWR_CTRL_ON = 0x04U;
constexpr std::uint8_t ACC_CONF_NORMAL = 0x20U;
constexpr std::uint8_t ACC_CONF_MUST_SET = 0x80U;
constexpr std::uint8_t GYRO_CHIP_ID_VALUE = 0x0FU;
constexpr std::uint8_t GYRO_BANDWIDTH_MUST_SET = 0x80U;
constexpr std::uint8_t GYRO_NORMAL_MODE = 0x00U;
constexpr std::uint8_t GYRO_DRDY_ON = 0x80U;
constexpr std::uint8_t SOFT_RESET_VALUE = 0xB6U;
constexpr std::uint8_t READ_BIT = 0x80U;
constexpr std::uint8_t WRITE_MASK = 0x7FU;

// 数据就绪输出的引脚配置位。取自可用的 THM_H7_RM_Framework 配置。
constexpr std::uint8_t ACC_INT1_IO_ENABLE = 0x08U;    // 使能 INT1 引脚
constexpr std::uint8_t ACC_INT1_GPIO_PP = 0x00U;      // 推挽
constexpr std::uint8_t ACC_INT1_GPIO_HIGH = 0x02U;    // 高有效,配上升沿
constexpr std::uint8_t ACC_INT1_DRDY = 0x04U;         // 把 DRDY 映到 INT1
constexpr std::uint8_t GYRO_INT3_GPIO_PP = 0x00U;     // 推挽
constexpr std::uint8_t GYRO_INT3_GPIO_HIGH = 0x01U;   // 高有效,配上升沿
constexpr std::uint8_t GYRO_DRDY_IO_INT3 = 0x01U;     // 把 DRDY 映到 INT3

constexpr std::uint32_t ACCEL_RESET_US = 80'000U;
constexpr std::uint32_t GYRO_RESET_US = 30'000U;
constexpr std::uint32_t POWER_UP_US = 5'000U;
// BMI088 手册:退出 suspend(ACC_PWR_CONF=0x00)后需等待 >= 450 us 才能正常写配置寄存器
constexpr std::uint32_t SUSPEND_EXIT_US = 500U;
// 连续寄存器访问之间的最小间隔。手册要求 2 微秒,取 150 微秒与已验证的驱动一致。
constexpr std::uint32_t REGISTER_WAIT_US = 150U;

constexpr float TEMP_FACTOR = 0.125f;
constexpr float TEMP_OFFSET = 23.0f;

// PlatformError 的 detail:记录失败发生在哪一步。
constexpr std::uint8_t STEP_INIT_ACCEL = 0x01U;
constexpr std::uint8_t STEP_INIT_GYRO = 0x02U;
constexpr std::uint8_t STEP_READ_ACCEL = 0x03U;
constexpr std::uint8_t STEP_READ_GYRO = 0x04U;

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
               const BMI088Config &config, pal::EXTIPort *exti,
               BMI088DrdyControl accel_drdy_control,
               BMI088DrdyControl gyro_drdy_control) noexcept
    : spi_{spi},
      gpio_{gpio},
      clock_{clock},
      config_{config},
      accel_cs_{gpio, config.accel_cs},
      gyro_cs_{gpio, config.gyro_cs},
      accel_sensitivity_{accel_sensitivity(config.accel_range)},
      gyro_sensitivity_{gyro_sensitivity(config.gyro_range)},
      exti_{exti},
      accel_drdy_control_{accel_drdy_control},
      gyro_drdy_control_{gyro_drdy_control}
{
    // 突发读请求:加速度计要 1 个填充字节,陀螺仪不要
    accel_tx_[0] = static_cast<std::uint8_t>(REG_ACC_DATA | READ_BIT);
    gyro_tx_[0] = static_cast<std::uint8_t>(REG_GYRO_DATA | READ_BIT);
    // 温度在加速度计那颗裸片上,同样要 1 个填充字节
    temp_tx_[0] = static_cast<std::uint8_t>(REG_ACC_TEMP | READ_BIT);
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

    frame_count_.store(0U);
    error_count_.store(0U);
    dropped_count_.store(0U);
    has_sample_.store(false, std::memory_order_release);
    is_initialized_ = true;
    return core::Ok;
}

core::Result<MotionSample> BMI088::read(core::TimePoint now) noexcept
{
    using core::Source;
    using core::StatusCode;

    if (!is_initialized_)
    {
        return {StatusCode::NotInitialized, Source::Device};
    }

    // 中断触发模式:两路各自取最近一帧,只有拿到新数据才组帧。
    // 两路的时间戳本来不同,这里取较新的那个;要独立时间戳请用 read_accel / read_gyro。
    if (is_async())
    {
        const auto accel_reading = accel_latest_.read_with_version();
        const auto gyro_reading = gyro_latest_.read_with_version();
        const bool accel_new = accel_reading.version != 0U &&
                               accel_reading.version != accel_read_version_;
        const bool gyro_new = gyro_reading.version != 0U &&
                              gyro_reading.version != gyro_read_version_;
        if (!accel_new && !gyro_new)
        {
            return {StatusCode::NotReady, Source::Device};
        }

        MotionSample sample{};
        sample.fresh = MotionChannels::None;
        if (accel_new)
        {
            const ChannelSlot &slot = accel_reading.value;
            for (std::size_t axis = 0U; axis < 3U; ++axis)
            {
                sample.accel[axis] = core::Mps2{
                    static_cast<float>(core::decode_i16_le(&slot.raw[axis * 2U])) * accel_sensitivity_};
            }
            sample.timestamp = slot.stamp;
            sample.fresh = sample.fresh | MotionChannels::Accel;
            accel_read_version_ = accel_reading.version;
        }
        if (gyro_new)
        {
            const ChannelSlot &slot = gyro_reading.value;
            for (std::size_t axis = 0U; axis < 3U; ++axis)
            {
                sample.gyro[axis] = core::Radps{
                    static_cast<float>(core::decode_i16_le(&slot.raw[axis * 2U])) * gyro_sensitivity_};
            }
            sample.timestamp = slot.stamp > sample.timestamp ? slot.stamp : sample.timestamp;
            sample.fresh = sample.fresh | MotionChannels::Gyro;
            gyro_read_version_ = gyro_reading.version;
        }
        sample.temperature = core::Cel{last_temperature_c_.load(std::memory_order_relaxed)};
        sample.is_valid = true;
        last_sample_.publish(sample.timestamp);
        has_sample_.store(true, std::memory_order_release);
        return sample;
    }

    std::uint8_t accel_raw[6]{};
    if (!read_accel_regs(REG_ACC_DATA, accel_raw, sizeof(accel_raw)))
    {
        error_count_.fetch_add(1U);
        return {StatusCode::PlatformError, Source::Device, STEP_READ_ACCEL};
    }

    std::uint8_t gyro_raw[6]{};
    if (!read_gyro_regs(REG_GYRO_DATA, gyro_raw, sizeof(gyro_raw)))
    {
        error_count_.fetch_add(1U);
        return {StatusCode::PlatformError, Source::Device, STEP_READ_GYRO};
    }

    // 温度变化慢,按帧数分频读取,失败不影响本帧数据。
    if ((frame_count_.load(std::memory_order_relaxed) % TEMP_DIV) == 0U)
    {
        std::uint8_t temperature_raw[2]{};
        if (read_accel_regs(REG_ACC_TEMP, temperature_raw, sizeof(temperature_raw)))
        {
            std::int16_t raw = static_cast<std::int16_t>(
                (static_cast<std::uint16_t>(temperature_raw[0]) << 3U) |
                (static_cast<std::uint16_t>(temperature_raw[1]) >> 5U));
            if (raw > 1023)
            {
                raw = static_cast<std::int16_t>(raw - 2048);
            }
            last_temperature_c_.store(static_cast<float>(raw) * TEMP_FACTOR + TEMP_OFFSET,
                                      std::memory_order_relaxed);
        }
        else
        {
            error_count_.fetch_add(1U);
        }
    }

    MotionSample sample{};
    for (std::size_t axis = 0U; axis < 3U; ++axis)
    {
        sample.accel[axis] =
            core::Mps2{static_cast<float>(core::decode_i16_le(&accel_raw[axis * 2U])) * accel_sensitivity_};
        sample.gyro[axis] =
            core::Radps{static_cast<float>(core::decode_i16_le(&gyro_raw[axis * 2U])) * gyro_sensitivity_};
    }
    sample.temperature = core::Cel{last_temperature_c_.load(std::memory_order_relaxed)};
    sample.timestamp = now;
    sample.is_valid = true;

    frame_count_.fetch_add(1U);
    last_sample_.publish(now);
    has_sample_.store(true, std::memory_order_release);
    return sample;
}

bool BMI088::is_online(core::TimePoint now) const noexcept
{
    if (!is_initialized_ || !has_sample_.load(std::memory_order_acquire))
    {
        return false;
    }
    const core::TimePoint stamp = last_sample_.read();
    return now < stamp || !core::is_stale(stamp, now, config_.online_timeout);
}

bool BMI088::is_initialized() const noexcept
{
    return is_initialized_;
}

core::Cel BMI088::temperature() const noexcept
{
    return core::Cel{last_temperature_c_.load(std::memory_order_relaxed)};
}

std::uint32_t BMI088::frame_count() const noexcept
{
    return frame_count_.load(std::memory_order_relaxed);
}

std::uint32_t BMI088::error_count() const noexcept
{
    return error_count_.load(std::memory_order_relaxed);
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
    // 加速度计上电后固定落在 I2C 模式(手册 6.1),必须在 CSB1 上打一次上升沿
    // 才能切到 SPI;而这一次读回的值无效,必须丢掉。少了这一步,后面的软复位
    // 写不进去、ID 读到的就是那个无效值,init() 必然失败。
    std::uint8_t dummy = 0U;
    (void)read_accel_regs(REG_ACC_CHIP_ID, &dummy, 1U);
    clock_.delay(core::us{REGISTER_WAIT_US});

    if (!write_accel_reg(REG_ACC_SOFTRESET, SOFT_RESET_VALUE))
    {
        return false;
    }
    clock_.delay(core::us{ACCEL_RESET_US});

    // 软复位「近似于掉电」(手册 4.8),加速度计会退回 I2C 模式:
    // 必须再打一次上升沿切回 SPI,这一次读回的值同样无效。
    (void)read_accel_regs(REG_ACC_CHIP_ID, &dummy, 1U);
    clock_.delay(core::us{REGISTER_WAIT_US});

    std::uint8_t chip_id = 0U;
    if (!read_accel_regs(REG_ACC_CHIP_ID, &chip_id, 1U) || chip_id != ACC_CHIP_ID_VALUE)
    {
        return false;
    }

    // 手册第 3 章:d 步写 ACC_PWR_CTRL 之后必须等 450 微秒再做别的寄存器访问。
    // 这两条写原来背靠背,间隔只有一次 2 字节事务(约 3 微秒),ACC_PWR_CONF 会被丢掉;
    // 而它在复位后的默认值是 0x03(suspend),丢掉就意味着加速度计永远不出数据、
    // 也不拉 DRDY —— 表现就是加速度三轴恒为 0,而陀螺一切正常。
    if (!write_accel_reg(REG_ACC_PWR_CTRL, ACC_PWR_CTRL_ON))
    {
        return false;
    }
    clock_.delay(core::us{POWER_UP_US});

    if (!write_accel_reg(REG_ACC_PWR_CONF, 0x00U))
    {
        return false;
    }
    clock_.delay(core::us{SUSPEND_EXIT_US});

    const std::uint8_t config = static_cast<std::uint8_t>(
        ACC_CONF_MUST_SET | ACC_CONF_NORMAL | static_cast<std::uint8_t>(config_.accel_odr));
    if (!write_accel_reg(REG_ACC_CONF, config))
    {
        return false;
    }
    clock_.delay(core::us{REGISTER_WAIT_US});
    return write_accel_reg(REG_ACC_RANGE, static_cast<std::uint8_t>(config_.accel_range));
}

bool BMI088::init_gyro() noexcept
{
    if (!write_gyro_reg(REG_GYRO_SOFTRESET, SOFT_RESET_VALUE))
    {
        return false;
    }
    clock_.delay(core::us{GYRO_RESET_US});

    // 陀螺接口由 PS 引脚决定,复位后仍是 SPI;这里补一次哑读只为对齐时序,
    // 顺便覆盖 PS 接 VDDIO 的板子。
    std::uint8_t dummy = 0U;
    (void)read_gyro_regs(REG_GYRO_CHIP_ID, &dummy, 1U);
    clock_.delay(core::us{REGISTER_WAIT_US});

    std::uint8_t chip_id = 0U;
    if (!read_gyro_regs(REG_GYRO_CHIP_ID, &chip_id, 1U) || chip_id != GYRO_CHIP_ID_VALUE)
    {
        return false;
    }

    const std::uint8_t bandwidth = static_cast<std::uint8_t>(
        GYRO_BANDWIDTH_MUST_SET | static_cast<std::uint8_t>(config_.gyro_bandwidth));
    return write_gyro_reg(REG_GYRO_RANGE, static_cast<std::uint8_t>(config_.gyro_range)) &&
           write_gyro_reg(REG_GYRO_BANDWIDTH, bandwidth) &&
           write_gyro_reg(REG_GYRO_LPM1, GYRO_NORMAL_MODE);
}

// ---------- 中断触发 DMA ----------

bool BMI088::is_async() const noexcept
{
    return started_.load(std::memory_order_acquire);
}

bool BMI088::submit_locked(InFlight which) noexcept
{
    pal::SPISegment segment{};
    const pal::CSPin *cs = nullptr;
    if (which == InFlight::Accel)
    {
        segment = pal::SPISegment{accel_tx_.data(), accel_tx_.size(), accel_rx_.data(),
                                  accel_rx_.size()};
        cs = &accel_cs_;
    }
    else if (which == InFlight::Temp)
    {
        // 温度挂在加速度计那颗裸片上,片选共用
        segment = pal::SPISegment{temp_tx_.data(), temp_tx_.size(), temp_rx_.data(),
                                  temp_rx_.size()};
        cs = &accel_cs_;
    }
    else
    {
        segment = pal::SPISegment{gyro_tx_.data(), gyro_tx_.size(), gyro_rx_.data(),
                                  gyro_rx_.size()};
        cs = &gyro_cs_;
    }

    const core::Status status = spi_.submit(
        pal::SPIRequest{cs, {&segment, 1U}},
        pal::SPICompletion{[this](bool in_isr, core::Status result) noexcept
                           { on_complete(in_isr, result); }});
    return status.is_ok();
}

void BMI088::service() noexcept
{
    if (!started_.load(std::memory_order_acquire))
    {
        return;
    }
    // 总线一次只允许一个异步事务;两路都想要时先发加速度计,陀螺仪挂起等回调补发。
    if (in_flight_.load(std::memory_order_acquire) != InFlight::None)
    {
        return;
    }

    InFlight target = InFlight::None;
    if (accel_wanted_.exchange(false, std::memory_order_acq_rel))
    {
        target = InFlight::Accel;
    }
    else if (gyro_wanted_.exchange(false, std::memory_order_acq_rel))
    {
        target = InFlight::Gyro;
    }
    else if (temp_wanted_.exchange(false, std::memory_order_acq_rel))
    {
        // 温度变化慢,排在两路数据后面,只在总线空闲时插一帧
        target = InFlight::Temp;
    }
    if (target == InFlight::None)
    {
        return;
    }

    InFlight expected = InFlight::None;
    if (!in_flight_.compare_exchange_strong(expected, target, std::memory_order_acq_rel))
    {
        // 抢占总线失败(被高优先级中断抢先):恢复对应的挂起请求标志,不丢本次采样
        if (target == InFlight::Accel)
        {
            accel_wanted_.store(true, std::memory_order_release);
        }
        else if (target == InFlight::Gyro)
        {
            gyro_wanted_.store(true, std::memory_order_release);
        }
        else if (target == InFlight::Temp)
        {
            temp_wanted_.store(true, std::memory_order_release);
        }
        return;
    }
    active_stamp_ = target == InFlight::Accel ? accel_stamp_.read() : gyro_stamp_.read();
    if (!submit_locked(target))
    {
        in_flight_.store(InFlight::None, std::memory_order_release);
        error_count_.fetch_add(1U);
    }
}

core::Status BMI088::enable_accel_drdy(bool enable) noexcept
{
    using core::Source;
    using core::StatusCode;

    if (accel_drdy_control_.is_valid())
    {
        return accel_drdy_control_(enable);
    }
    // INT1: 使能 + 推挽 + 高有效;再把 DRDY 映到 INT1
    const std::uint8_t io_ctrl =
        enable ? static_cast<std::uint8_t>(ACC_INT1_IO_ENABLE | ACC_INT1_GPIO_PP |
                                          ACC_INT1_GPIO_HIGH)
               : 0x00U;
    const std::uint8_t int_map = enable ? ACC_INT1_DRDY : 0x00U;
    if (!write_accel_reg(REG_ACC_INT1_IO_CTRL, io_ctrl) || !write_accel_reg(REG_ACC_INT_MAP_DATA, int_map))
    {
        return {StatusCode::PlatformError, Source::Device};
    }
    return core::Ok;
}

core::Status BMI088::enable_gyro_drdy(bool enable) noexcept
{
    using core::Source;
    using core::StatusCode;

    if (gyro_drdy_control_.is_valid())
    {
        return gyro_drdy_control_(enable);
    }
    // DRDY 打开;INT3 推挽 + 高有效;再把 DRDY 映到 INT3
    const std::uint8_t ctrl = enable ? GYRO_DRDY_ON : 0x00U;
    const std::uint8_t io_conf =
        enable ? static_cast<std::uint8_t>(GYRO_INT3_GPIO_PP | GYRO_INT3_GPIO_HIGH) : 0x00U;
    const std::uint8_t int_map = enable ? GYRO_DRDY_IO_INT3 : 0x00U;
    if (!write_gyro_reg(REG_GYRO_CTRL, ctrl) || !write_gyro_reg(REG_GYRO_INT3_INT4_IO_CONF, io_conf) ||
        !write_gyro_reg(REG_GYRO_INT3_INT4_IO_MAP, int_map))
    {
        return {StatusCode::PlatformError, Source::Device};
    }
    return core::Ok;
}

core::Status BMI088::start() noexcept
{
    using core::Source;
    using core::StatusCode;

    if (!is_initialized_)
    {
        return {StatusCode::NotInitialized, Source::Device};
    }
    if (exti_ == nullptr || (!config_.accel_drdy.is_valid() && !config_.gyro_drdy.is_valid()))
    {
        return {StatusCode::Unsupported, Source::Device};
    }
    if (started_.load(std::memory_order_acquire))
    {
        return core::Ok;
    }

    const bool want_accel = config_.accel_drdy.is_valid();
    const bool want_gyro = config_.gyro_drdy.is_valid();

    // 在打开芯片 DRDY 和挂 EXTI 之前先清状态,避免首个边沿立刻触发后被 start() 末尾覆盖
    accel_wanted_.store(false, std::memory_order_release);
    gyro_wanted_.store(false, std::memory_order_release);
    temp_wanted_.store(false, std::memory_order_release);
    in_flight_.store(InFlight::None, std::memory_order_release);
    temp_divider_ = 0U;
    started_.store(true, std::memory_order_release);

    // 先让芯片开始拉 DRDY,再挂中断
    if (want_accel)
    {
        const core::Status enabled = enable_accel_drdy(true);
        if (!enabled.is_ok())
        {
            started_.store(false, std::memory_order_release);
            return enabled;
        }
    }
    if (want_gyro)
    {
        const core::Status enabled = enable_gyro_drdy(true);
        if (!enabled.is_ok())
        {
            if (want_accel)
            {
                (void)enable_accel_drdy(false);
            }
            started_.store(false, std::memory_order_release);
            return enabled;
        }
    }

    core::Status attached = core::Ok;
    if (want_accel)
    {
        attached = exti_->attach(config_.accel_drdy, pal::Edge::Rising, pal::PinPull::None,
                                 pal::EXTICallback{[this](bool in_isr) noexcept
                                                   { on_accel_drdy(in_isr); }});
        if (!attached.is_ok())
        {
            if (want_gyro)
            {
                (void)enable_gyro_drdy(false);
            }
            (void)enable_accel_drdy(false);
            started_.store(false, std::memory_order_release);
            return attached;
        }
    }
    if (want_gyro)
    {
        attached = exti_->attach(config_.gyro_drdy, pal::Edge::Rising, pal::PinPull::None,
                                 pal::EXTICallback{[this](bool in_isr) noexcept
                                                   { on_gyro_drdy(in_isr); }});
        if (!attached.is_ok())
        {
            if (want_accel)
            {
                (void)exti_->detach(config_.accel_drdy);
                (void)enable_accel_drdy(false);
            }
            (void)enable_gyro_drdy(false);
            started_.store(false, std::memory_order_release);
            return attached;
        }
    }

    return core::Ok;
}

core::Status BMI088::stop() noexcept
{
    if (!started_.load(std::memory_order_acquire))
    {
        return core::Ok;
    }
    started_.store(false, std::memory_order_release);

    if (exti_ != nullptr)
    {
        if (config_.accel_drdy.is_valid())
        {
            (void)exti_->detach(config_.accel_drdy);
        }
        if (config_.gyro_drdy.is_valid())
        {
            (void)exti_->detach(config_.gyro_drdy);
        }
    }
    // 如有在途异步 DMA,先中止再阻塞写寄存器关闭 DRDY,避免 SPI 冲突
    if (in_flight_.exchange(InFlight::None, std::memory_order_acq_rel) != InFlight::None)
    {
        (void)spi_.abort();
    }
    accel_wanted_.store(false, std::memory_order_release);
    gyro_wanted_.store(false, std::memory_order_release);
    temp_wanted_.store(false, std::memory_order_release);

    if (config_.accel_drdy.is_valid())
    {
        (void)enable_accel_drdy(false);
    }
    if (config_.gyro_drdy.is_valid())
    {
        (void)enable_gyro_drdy(false);
    }
    return core::Ok;
}

void BMI088::on_accel_drdy(bool) noexcept
{
    accel_stamp_.publish(clock_.now());
    if (accel_wanted_.exchange(true, std::memory_order_acq_rel))
    {
        // 上一次挂起的还没发出去,这次的边沿信息被覆盖
        dropped_count_.fetch_add(1U);
    }
    service();
}

void BMI088::on_gyro_drdy(bool) noexcept
{
    gyro_stamp_.publish(clock_.now());
    if (gyro_wanted_.exchange(true, std::memory_order_acq_rel))
    {
        dropped_count_.fetch_add(1U);
    }
    service();
}

void BMI088::on_complete(bool in_isr, core::Status status) noexcept
{
    // 必须先拷贝接收缓冲与时间戳,全部发布完毕后再释放 in_flight_,
    // 防止更高优先级的 EXTI DRDY 中断抢占本回调并提前启动新一轮 DMA 覆写 *_rx_ 和 active_stamp_。
    const InFlight which = in_flight_.load(std::memory_order_acquire);
    const core::TimePoint completed_stamp = active_stamp_;

    if (status.is_ok())
    {
        if (which == InFlight::Accel)
        {
            ChannelSlot slot{};
            // 加速度计读事务有两个填充字节:命令 + 等待
            std::copy_n(accel_rx_.begin() + 2, slot.raw.size(), slot.raw.begin());
            slot.stamp = completed_stamp;
            accel_latest_.publish(slot);
            last_sample_.publish(completed_stamp);
            has_sample_.store(true, std::memory_order_release);
            frame_count_.fetch_add(1U);
            // 温度按加速度帧分频,不额外占节拍
            if (++temp_divider_ >= TEMP_DIV)
            {
                temp_divider_ = 0U;
                temp_wanted_.store(true, std::memory_order_release);
            }
        }
        else if (which == InFlight::Temp)
        {
            // 与阻塞路径同一套解码:11 位有符号数,首尾字节都要参与
            std::int16_t raw = static_cast<std::int16_t>(
                (static_cast<std::uint16_t>(temp_rx_[2]) << 3U) |
                (static_cast<std::uint16_t>(temp_rx_[3]) >> 5U));
            if (raw > 1023)
            {
                raw = static_cast<std::int16_t>(raw - 2048);
            }
            last_temperature_c_.store(static_cast<float>(raw) * TEMP_FACTOR + TEMP_OFFSET,
                                      std::memory_order_relaxed);
        }
        else if (which == InFlight::Gyro)
        {
            ChannelSlot slot{};
            // 陀螺仪读事务只有一个填充字节:命令
            std::copy_n(gyro_rx_.begin() + 1, slot.raw.size(), slot.raw.begin());
            slot.stamp = completed_stamp;
            gyro_latest_.publish(slot);
            last_sample_.publish(completed_stamp);
            has_sample_.store(true, std::memory_order_release);
            frame_count_.fetch_add(1U);
        }
    }
    else
    {
        error_count_.fetch_add(1U);
    }

    in_flight_.store(InFlight::None, std::memory_order_release);

    if (status.is_ok())
    {
        event_hook_.fire(in_isr);
    }

    // 立刻补发另一路挂起的请求
    service();
}

core::Result<TimedAxis<core::Mps2>> BMI088::read_accel(core::TimePoint now) noexcept
{
    using core::Source;
    using core::StatusCode;

    if (!is_initialized_)
    {
        return {StatusCode::NotInitialized, Source::Device};
    }

    if (is_async())
    {
        const auto latest = accel_latest_.read_with_version();
        if (latest.version == 0U || latest.version == accel_read_version_)
        {
            return {StatusCode::NotReady, Source::Device};
        }
        accel_read_version_ = latest.version;
        const ChannelSlot &slot = latest.value;
        TimedAxis<core::Mps2> reading{};
        for (std::size_t axis = 0U; axis < 3U; ++axis)
        {
            reading.value[axis] = core::Mps2{
                static_cast<float>(core::decode_i16_le(&slot.raw[axis * 2U])) * accel_sensitivity_};
        }
        reading.timestamp = slot.stamp;
        return reading;
    }

    // 阻塞模式:现场读一次并更新在线时间戳与帧计数
    std::uint8_t raw[6]{};
    if (!read_accel_regs(REG_ACC_DATA, raw, sizeof(raw)))
    {
        error_count_.fetch_add(1U);
        return {StatusCode::PlatformError, Source::Device};
    }
    TimedAxis<core::Mps2> reading{};
    for (std::size_t axis = 0U; axis < 3U; ++axis)
    {
        reading.value[axis] =
            core::Mps2{static_cast<float>(core::decode_i16_le(&raw[axis * 2U])) * accel_sensitivity_};
    }
    reading.timestamp = now;
    last_sample_.publish(now);
    has_sample_.store(true, std::memory_order_release);
    frame_count_.fetch_add(1U);
    return reading;
}

core::Result<TimedAxis<core::Radps>> BMI088::read_gyro(core::TimePoint now) noexcept
{
    using core::Source;
    using core::StatusCode;

    if (!is_initialized_)
    {
        return {StatusCode::NotInitialized, Source::Device};
    }

    if (is_async())
    {
        const auto latest = gyro_latest_.read_with_version();
        if (latest.version == 0U || latest.version == gyro_read_version_)
        {
            return {StatusCode::NotReady, Source::Device};
        }
        gyro_read_version_ = latest.version;
        const ChannelSlot &slot = latest.value;
        TimedAxis<core::Radps> reading{};
        for (std::size_t axis = 0U; axis < 3U; ++axis)
        {
            reading.value[axis] = core::Radps{
                static_cast<float>(core::decode_i16_le(&slot.raw[axis * 2U])) * gyro_sensitivity_};
        }
        reading.timestamp = slot.stamp;
        return reading;
    }

    std::uint8_t raw[6]{};
    if (!read_gyro_regs(REG_GYRO_DATA, raw, sizeof(raw)))
    {
        error_count_.fetch_add(1U);
        return {StatusCode::PlatformError, Source::Device};
    }
    TimedAxis<core::Radps> reading{};
    for (std::size_t axis = 0U; axis < 3U; ++axis)
    {
        reading.value[axis] =
            core::Radps{static_cast<float>(core::decode_i16_le(&raw[axis * 2U])) * gyro_sensitivity_};
    }
    reading.timestamp = now;
    last_sample_.publish(now);
    has_sample_.store(true, std::memory_order_release);
    frame_count_.fetch_add(1U);
    return reading;
}

std::uint32_t BMI088::dropped() const noexcept
{
    return dropped_count_.load(std::memory_order_relaxed);
}

}    // namespace unimux::device
