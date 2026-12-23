/**
================================================================================

          ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
          ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
          ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
          ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
          ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
           ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
last update: 2026-12-22
================================================================================
 * @brief unimux 库文件:device/sensor/motion/examen_ahrs.cpp
================================================================================
 */
#include "unimux/device/sensor/motion/examen_ahrs.hpp"
#include "unimux/core/codec.hpp"
#include "unimux/core/units.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace unimux::device
{
namespace
{
constexpr std::uint8_t UART_HEADER_0 = 0x36U;
constexpr std::uint8_t UART_HEADER_1 = 0xAFU;
constexpr std::uint8_t CRC8_INIT = 0xFFU;
constexpr std::uint8_t CRC8_POLY_REFLECTED = 0x8CU;

constexpr std::uint8_t CMD_SUBSCRIBE = 0x90U;
constexpr std::uint8_t CMD_STREAM_MODE = 0x91U;
constexpr std::uint8_t CMD_RESET = 0x92U;
constexpr std::uint8_t CMD_RESET_ARG = 0x01U;
constexpr std::uint8_t CMD_SET_YAW = 0x94U;
constexpr std::uint8_t CMD_QUERY_ALLOC = 0x96U;

constexpr std::uint8_t TYPE_ACCEL = 0xA1U;
constexpr std::uint8_t TYPE_GYRO = 0xA2U;
constexpr std::uint8_t TYPE_EULER = 0xA3U;
constexpr std::uint8_t TYPE_QUATERNION = 0xA4U;
constexpr std::uint8_t TYPE_TEMPERATURE = 0xA5U;
constexpr std::uint8_t TYPE_CPU = 0xA8U;
constexpr std::uint8_t TYPE_DIAGNOSTICS = 0xA9U;
constexpr std::uint8_t TYPE_RESET_ACK = 0x93U;
constexpr std::uint8_t TYPE_YAW_ACK = 0x95U;
constexpr std::uint8_t TYPE_ALLOC_ACK = 0x97U;

constexpr std::uint16_t MAX_IMU_HZ = 3200U;
constexpr std::uint16_t MAX_SLOW_HZ = 1000U;
constexpr std::uint16_t DIAG_FIXED_HZ = 1U;
constexpr std::int16_t XV_TEMP_INVALID_RAW = static_cast<std::int16_t>(-32768);

constexpr float ACCEL_SCALE_MPS2 = 0.01f;
constexpr float GYRO_UART_SCALE_DPS = 0.001f;
constexpr float EULER_SCALE_DEG = 0.01f;
constexpr float QUAT_UART_INV_SCALE = 1.0f / 32767.0f;
constexpr float QUAT_CAN_INV_SCALE = 1.0f / 8191.0f;
constexpr float TEMP_SCALE_C = 0.01f;
constexpr float CPU_SCALE_PCT = 0.1f;

constexpr float DEG_TO_RAD = core::PI / 180.0f;
constexpr std::size_t UART_POLL_BUFFER_SIZE = 64U;
constexpr std::size_t MAX_UART_CMD_SIZE = 8U;

constexpr std::size_t uart_frame_length(std::uint8_t type) noexcept
{
    switch (type)
    {
        case TYPE_ACCEL:
            return 10U;
        case TYPE_GYRO:
            return 16U;
        case TYPE_EULER:
            return 10U;
        case TYPE_QUATERNION:
            return 12U;
        case TYPE_TEMPERATURE:
            return 8U;
        case TYPE_CPU:
            return 6U;
        case TYPE_DIAGNOSTICS:
            return 28U;
        case TYPE_RESET_ACK:
            return 5U;
        case TYPE_YAW_ACK:
            return 6U;
        case TYPE_ALLOC_ACK:
            return 11U;
        default:
            return 0U;
    }
}

constexpr std::size_t can_payload_length(std::uint8_t type) noexcept
{
    switch (type)
    {
        case TYPE_ACCEL:
            return 6U;
        case TYPE_GYRO:
            return 7U;
        case TYPE_EULER:
            return 6U;
        case TYPE_QUATERNION:
            return 7U;
        case TYPE_TEMPERATURE:
            return 4U;
        case TYPE_CPU:
            return 2U;
        case TYPE_RESET_ACK:
            return 1U;
        case TYPE_YAW_ACK:
            return 2U;
        case TYPE_ALLOC_ACK:
            return 7U;
        default:
            return 0U;
    }
}

constexpr std::int32_t sign_extend(std::uint64_t value, unsigned bits) noexcept
{
    const std::uint64_t sign_bit = 1ULL << (bits - 1U);
    const std::uint64_t mask = (1ULL << bits) - 1ULL;
    const std::uint64_t masked = value & mask;
    return static_cast<std::int32_t>((masked ^ sign_bit) - sign_bit);
}

constexpr std::uint64_t unpack_u56_le(const std::uint8_t *bytes) noexcept
{
    return static_cast<std::uint64_t>(bytes[0]) |
           (static_cast<std::uint64_t>(bytes[1]) << 8U) |
           (static_cast<std::uint64_t>(bytes[2]) << 16U) |
           (static_cast<std::uint64_t>(bytes[3]) << 24U) |
           (static_cast<std::uint64_t>(bytes[4]) << 32U) |
           (static_cast<std::uint64_t>(bytes[5]) << 40U) |
           (static_cast<std::uint64_t>(bytes[6]) << 48U);
}

void normalize_quat(std::array<float, 4> &q) noexcept
{
    const float norm_sq = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
    if (norm_sq > 1.0e-12f)
    {
        const float inv_norm = 1.0f / std::sqrt(norm_sq);
        q[0] *= inv_norm;
        q[1] *= inv_norm;
        q[2] *= inv_norm;
        q[3] *= inv_norm;
    }
    else
    {
        q = {1.0f, 0.0f, 0.0f, 0.0f};
    }
}
}    // namespace

ExamenAHRS::ExamenAHRS(pal::UARTPort &uart, const ExamenAHRSConfig &config) noexcept
    : uart_{&uart}, config_{config}
{
}

ExamenAHRS::ExamenAHRS(pal::CANPort &can, const ExamenAHRSConfig &config) noexcept
    : can_{&can}, config_{config}
{
}

std::uint8_t ExamenAHRS::compute_crc8(std::span<const std::uint8_t> data) noexcept
{
    std::uint8_t crc = CRC8_INIT;
    for (const std::uint8_t byte : data)
    {
        crc ^= byte;
        for (unsigned bit = 0U; bit < 8U; ++bit)
        {
            if ((crc & 0x01U) != 0U)
            {
                crc = static_cast<std::uint8_t>((crc >> 1U) ^ CRC8_POLY_REFLECTED);
            }
            else
            {
                crc = static_cast<std::uint8_t>(crc >> 1U);
            }
        }
    }
    return crc;
}

core::Status ExamenAHRS::validate_config() const noexcept
{
    if (config_.online_timeout.count() <= 0)
    {
        return {core::StatusCode::InvalidArgument, core::Source::Device};
    }
    if (can_ != nullptr)
    {
        const pal::CANId tx{config_.can_tx_id, false};
        const pal::CANId rx{config_.can_rx_id, false};
        if (!tx.is_valid() || !rx.is_valid() || config_.tx_timeout.count() < 0)
        {
            return {core::StatusCode::InvalidArgument, core::Source::Device};
        }
    }
    return core::Ok;
}

core::Status ExamenAHRS::validate_channel(ExamenAHRSDataType type, std::uint16_t hz,
                                          bool enable) const noexcept
{
    switch (type)
    {
        case ExamenAHRSDataType::Accel:
        case ExamenAHRSDataType::Gyro:
        case ExamenAHRSDataType::Euler:
        case ExamenAHRSDataType::Quaternion:
            if (enable && (hz == 0U || hz > MAX_IMU_HZ))
            {
                return {core::StatusCode::OutOfRange, core::Source::Device};
            }
            return core::Ok;
        case ExamenAHRSDataType::Temperature:
        case ExamenAHRSDataType::Cpu:
            if (enable && (hz == 0U || hz > MAX_SLOW_HZ))
            {
                return {core::StatusCode::OutOfRange, core::Source::Device};
            }
            return core::Ok;
        case ExamenAHRSDataType::Diagnostics:
            if (can_ != nullptr)
            {
                return {core::StatusCode::Unsupported, core::Source::Device};
            }
            if (enable && hz != DIAG_FIXED_HZ)
            {
                return {core::StatusCode::OutOfRange, core::Source::Device};
            }
            return core::Ok;
        case ExamenAHRSDataType::All:
        default:
            return {core::StatusCode::InvalidArgument, core::Source::Device};
    }
}

core::Status ExamenAHRS::validate_subscription(const ExamenAHRSSubscription &sub) const noexcept
{
    if (sub.gyro)
    {
        const core::Status st = validate_channel(ExamenAHRSDataType::Gyro, sub.gyro_hz, true);
        if (!st.is_ok())
        {
            return st;
        }
    }
    if (sub.accel)
    {
        const core::Status st = validate_channel(ExamenAHRSDataType::Accel, sub.accel_hz, true);
        if (!st.is_ok())
        {
            return st;
        }
    }
    if (sub.euler)
    {
        const core::Status st = validate_channel(ExamenAHRSDataType::Euler, sub.euler_hz, true);
        if (!st.is_ok())
        {
            return st;
        }
    }
    if (sub.quaternion)
    {
        const core::Status st =
            validate_channel(ExamenAHRSDataType::Quaternion, sub.quaternion_hz, true);
        if (!st.is_ok())
        {
            return st;
        }
    }
    if (sub.temperature)
    {
        const core::Status st =
            validate_channel(ExamenAHRSDataType::Temperature, sub.temperature_hz, true);
        if (!st.is_ok())
        {
            return st;
        }
    }
    if (sub.cpu)
    {
        const core::Status st = validate_channel(ExamenAHRSDataType::Cpu, sub.cpu_hz, true);
        if (!st.is_ok())
        {
            return st;
        }
    }
    if (sub.diagnostics)
    {
        const core::Status st =
            validate_channel(ExamenAHRSDataType::Diagnostics, DIAG_FIXED_HZ, true);
        if (!st.is_ok())
        {
            return st;
        }
    }
    return core::Ok;
}

core::Status ExamenAHRS::send_command(std::span<const std::uint8_t> cmd) noexcept
{
    if (cmd.empty())
    {
        return {core::StatusCode::InvalidArgument, core::Source::Device};
    }

    if (can_ != nullptr)
    {
        if (cmd.size() > 8U)
        {
            return {core::StatusCode::InvalidArgument, core::Source::Device};
        }
        pal::CANFrame frame{};
        frame.id = {config_.can_tx_id, false};
        frame.size = static_cast<std::uint8_t>(cmd.size());
        std::copy_n(cmd.data(), cmd.size(), frame.data);
        return can_->send(frame, config_.tx_timeout);
    }

    if (uart_ != nullptr)
    {
        if (cmd.size() + 3U > MAX_UART_CMD_SIZE)
        {
            return {core::StatusCode::InvalidArgument, core::Source::Device};
        }
        std::array<std::uint8_t, MAX_UART_CMD_SIZE> packet{};
        packet[0] = UART_HEADER_0;
        packet[1] = UART_HEADER_1;
        std::copy_n(cmd.data(), cmd.size(), packet.data() + 2U);
        const std::size_t body_len = cmd.size() + 2U;
        packet[body_len] = compute_crc8({packet.data(), body_len});
        return uart_->write(packet.data(), body_len + 1U);
    }

    return {core::StatusCode::NotInitialized, core::Source::Device};
}

core::Status ExamenAHRS::init() noexcept
{
    const core::Status cfg_status = validate_config();
    if (!cfg_status.is_ok())
    {
        return cfg_status;
    }

    reset_parser();
    const core::Status sub_status = apply_subscriptions();
    if (!sub_status.is_ok())
    {
        return sub_status;
    }

    initialized_ = true;
    return core::Ok;
}

core::Status ExamenAHRS::apply_subscriptions() noexcept
{
    const ExamenAHRSSubscription &sub = config_.subscribe;
    const core::Status valid = validate_subscription(sub);
    if (!valid.is_ok())
    {
        return valid;
    }

    if (sub.clear_before_subscribe)
    {
        const core::Status st = set_stream_mode(ExamenAHRSStreamMode::StopClear);
        if (!st.is_ok())
        {
            return st;
        }
    }

    // 严格按优先级下发:0xA1~0xA4 中首个启用的通道为主通道,Gyro 始终最先
    struct Item
    {
        bool enabled;
        ExamenAHRSDataType type;
        std::uint16_t hz;
    };
    const std::array<Item, 7U> items{{
        {sub.gyro, ExamenAHRSDataType::Gyro, sub.gyro_hz},
        {sub.accel, ExamenAHRSDataType::Accel, sub.accel_hz},
        {sub.euler, ExamenAHRSDataType::Euler, sub.euler_hz},
        {sub.quaternion, ExamenAHRSDataType::Quaternion, sub.quaternion_hz},
        {sub.temperature, ExamenAHRSDataType::Temperature, sub.temperature_hz},
        {sub.cpu, ExamenAHRSDataType::Cpu, sub.cpu_hz},
        {sub.diagnostics, ExamenAHRSDataType::Diagnostics, DIAG_FIXED_HZ},
    }};

    for (const Item &item : items)
    {
        if (!item.enabled)
        {
            continue;
        }
        const core::Status st = subscribe(item.type, item.hz, true);
        if (!st.is_ok())
        {
            return st;
        }
    }

    return set_stream_mode(ExamenAHRSStreamMode::Start);
}

core::Status ExamenAHRS::subscribe(ExamenAHRSDataType type, std::uint16_t hz,
                                   bool enable) noexcept
{
    const core::Status valid = validate_channel(type, hz, enable);
    if (!valid.is_ok())
    {
        return valid;
    }

    std::array<std::uint8_t, 5U> cmd{};
    cmd[0] = CMD_SUBSCRIBE;
    cmd[1] = static_cast<std::uint8_t>(type);
    core::encode_u16_le(&cmd[2], hz);
    cmd[4] = enable ? 0x01U : 0x00U;
    return send_command(cmd);
}

core::Status ExamenAHRS::set_stream_mode(ExamenAHRSStreamMode mode) noexcept
{
    const std::uint8_t value = static_cast<std::uint8_t>(mode);
    if (value > static_cast<std::uint8_t>(ExamenAHRSStreamMode::StopClear))
    {
        return {core::StatusCode::InvalidArgument, core::Source::Device};
    }

    const std::array<std::uint8_t, 2U> cmd{CMD_STREAM_MODE, value};
    return send_command(cmd);
}

core::Status ExamenAHRS::request_reset() noexcept
{
    const std::array<std::uint8_t, 2U> cmd{CMD_RESET, CMD_RESET_ARG};
    return send_command(cmd);
}

core::Status ExamenAHRS::set_yaw(float yaw_rad) noexcept
{
    if (!std::isfinite(yaw_rad))
    {
        return {core::StatusCode::InvalidArgument, core::Source::Device};
    }

    float yaw_deg = core::to_deg(core::Rad{yaw_rad}).deg;
    yaw_deg = std::fmod(yaw_deg, 360.0f);
    if (yaw_deg <= -180.0f)
    {
        yaw_deg += 360.0f;
    }
    else if (yaw_deg > 180.0f)
    {
        yaw_deg -= 360.0f;
    }

    const long scaled = std::lround(static_cast<double>(yaw_deg) * 100.0);
    const std::int16_t yaw_cdeg =
        static_cast<std::int16_t>(std::clamp(scaled, -32768L, 32767L));

    std::array<std::uint8_t, 3U> cmd{};
    cmd[0] = CMD_SET_YAW;
    core::encode_i16_le(&cmd[1], yaw_cdeg);
    return send_command(cmd);
}

core::Status ExamenAHRS::query_allocation(ExamenAHRSDataType type) noexcept
{
    if (type != ExamenAHRSDataType::All &&
        type != ExamenAHRSDataType::Accel &&
        type != ExamenAHRSDataType::Gyro &&
        type != ExamenAHRSDataType::Euler &&
        type != ExamenAHRSDataType::Quaternion &&
        type != ExamenAHRSDataType::Temperature &&
        type != ExamenAHRSDataType::Cpu &&
        type != ExamenAHRSDataType::Diagnostics)
    {
        return {core::StatusCode::InvalidArgument, core::Source::Device};
    }

    if (can_ != nullptr && type == ExamenAHRSDataType::Diagnostics)
    {
        return {core::StatusCode::Unsupported, core::Source::Device};
    }

    const std::array<std::uint8_t, 2U> cmd{CMD_QUERY_ALLOC, static_cast<std::uint8_t>(type)};
    return send_command(cmd);
}

bool ExamenAHRS::poll(core::TimePoint now) noexcept
{
    if (uart_ == nullptr)
    {
        return false;
    }

    std::array<std::uint8_t, UART_POLL_BUFFER_SIZE> buffer{};
    bool parsed_any = false;
    while (true)
    {
        const core::Result<std::size_t> read_res = uart_->read(buffer.data(), buffer.size());
        if (!read_res.is_ok())
        {
            break;
        }
        const std::size_t count = read_res.value();
        if (count == 0U)
        {
            break;
        }
        if (feed_bytes({buffer.data(), count}, now))
        {
            parsed_any = true;
        }
    }
    return parsed_any;
}

bool ExamenAHRS::feed_bytes(std::span<const std::uint8_t> bytes, core::TimePoint now) noexcept
{
    if (uart_ == nullptr)
    {
        return false;
    }

    bool parsed_any = false;
    for (const std::uint8_t byte : bytes)
    {
        if (parse_byte(byte, now))
        {
            parsed_any = true;
        }
    }
    return parsed_any;
}

bool ExamenAHRS::feed(const pal::CANFrame &frame, core::TimePoint now) noexcept
{
    if (can_ == nullptr)
    {
        return false;
    }

    if (frame.id.is_extended || frame.id.value != config_.can_rx_id)
    {
        return false;
    }

    if (frame.size < 1U)
    {
        bad_frame_count_.fetch_add(1U, std::memory_order_relaxed);
        return false;
    }

    const std::uint8_t type = frame.data[0];
    const std::size_t required_payload = can_payload_length(type);
    if (required_payload == 0U || frame.size < 1U + required_payload)
    {
        bad_frame_count_.fetch_add(1U, std::memory_order_relaxed);
        return false;
    }

    return handle_payload(type, &frame.data[1], required_payload, true, now);
}

MotionSample ExamenAHRS::to_motion_sample() const noexcept
{
    const ExamenAHRSState s = state_.read();
    MotionSample sample{};
    for (std::size_t i = 0U; i < 3U; ++i)
    {
        sample.accel[i] = core::Mps2{s.accel_mps2[i]};
        sample.gyro[i] = core::Radps{s.gyro_radps[i]};
    }
    sample.temperature = core::Cel{s.temperature_icm_c};

    MotionChannels fresh = MotionChannels::None;
    if (s.has_accel)
    {
        fresh = fresh | MotionChannels::Accel;
    }
    if (s.has_gyro)
    {
        fresh = fresh | MotionChannels::Gyro;
    }
    sample.fresh = fresh;
    sample.is_valid = s.has_accel || s.has_gyro;

    if (s.has_accel && s.has_gyro)
    {
        sample.timestamp = s.gyro_timestamp >= s.accel_timestamp ? s.gyro_timestamp
                                                                 : s.accel_timestamp;
    }
    else if (s.has_gyro)
    {
        sample.timestamp = s.gyro_timestamp;
    }
    else if (s.has_accel)
    {
        sample.timestamp = s.accel_timestamp;
    }
    else
    {
        sample.timestamp = s.last_update;
    }
    return sample;
}

bool ExamenAHRS::is_online(core::TimePoint now) const noexcept
{
    const auto reading = state_.read_with_version();
    return reading.version != 0U &&
           !core::is_stale(reading.value.last_update, now, config_.online_timeout);
}

void ExamenAHRS::reset_parser() noexcept
{
    parse_state_ = ParseState::Header0;
    rx_len_ = 0U;
    expected_len_ = 0U;
}

bool ExamenAHRS::parse_byte(std::uint8_t byte, core::TimePoint now) noexcept
{
    switch (parse_state_)
    {
        case ParseState::Header0:
            if (byte == UART_HEADER_0)
            {
                rx_buf_[0] = byte;
                rx_len_ = 1U;
                parse_state_ = ParseState::Header1;
            }
            return false;

        case ParseState::Header1:
            if (byte == UART_HEADER_1)
            {
                rx_buf_[1] = byte;
                rx_len_ = 2U;
                parse_state_ = ParseState::Type;
            }
            else if (byte == UART_HEADER_0)
            {
                // 连续出现 0x36 0x36 0xAF 时保留最后一个 0x36 作为新帧头
                rx_buf_[0] = byte;
                rx_len_ = 1U;
            }
            else
            {
                reset_parser();
            }
            return false;

        case ParseState::Type:
        {
            const std::size_t len = uart_frame_length(byte);
            if (len == 0U || len > MAX_UART_FRAME_SIZE)
            {
                bad_frame_count_.fetch_add(1U, std::memory_order_relaxed);
                if (byte == UART_HEADER_0)
                {
                    rx_buf_[0] = byte;
                    rx_len_ = 1U;
                    parse_state_ = ParseState::Header1;
                }
                else
                {
                    reset_parser();
                }
                return false;
            }
            rx_buf_[2] = byte;
            rx_len_ = 3U;
            expected_len_ = len;
            parse_state_ = (expected_len_ > 4U) ? ParseState::Payload : ParseState::Checksum;
            return false;
        }

        case ParseState::Payload:
            rx_buf_[rx_len_++] = byte;
            if (rx_len_ >= expected_len_ - 1U)
            {
                parse_state_ = ParseState::Checksum;
            }
            return false;

        case ParseState::Checksum:
        {
            const std::size_t body_len = expected_len_ - 1U;
            const std::uint8_t type = rx_buf_[2];
            const std::uint8_t expected_crc = compute_crc8({rx_buf_.data(), body_len});
            const std::size_t payload_len = expected_len_ - 4U;
            reset_parser();

            if (expected_crc != byte)
            {
                bad_frame_count_.fetch_add(1U, std::memory_order_relaxed);
                return false;
            }
            return handle_payload(type, &rx_buf_[3], payload_len, false, now);
        }
    }

    reset_parser();
    return false;
}

bool ExamenAHRS::handle_payload(std::uint8_t type, const std::uint8_t *payload,
                                std::size_t payload_len, bool is_can,
                                core::TimePoint now) noexcept
{
    switch (type)
    {
        case TYPE_ACCEL:
            if (payload_len < 6U)
            {
                bad_frame_count_.fetch_add(1U, std::memory_order_relaxed);
                return false;
            }
            working_state_.accel_mps2[0] =
                static_cast<float>(core::decode_i16_le(&payload[0])) * ACCEL_SCALE_MPS2;
            working_state_.accel_mps2[1] =
                static_cast<float>(core::decode_i16_le(&payload[2])) * ACCEL_SCALE_MPS2;
            working_state_.accel_mps2[2] =
                static_cast<float>(core::decode_i16_le(&payload[4])) * ACCEL_SCALE_MPS2;
            working_state_.has_accel = true;
            working_state_.accel_timestamp = now;
            working_state_.last_update = now;
            state_.publish(working_state_);
            frame_count_.fetch_add(1U, std::memory_order_relaxed);
            return true;

        case TYPE_GYRO:
            if (is_can)
            {
                if (payload_len < 7U)
                {
                    bad_frame_count_.fetch_add(1U, std::memory_order_relaxed);
                    return false;
                }
                const std::uint64_t packed = unpack_u56_le(payload);
                const std::int32_t raw_x = sign_extend(packed, 18U);
                const std::int32_t raw_y = sign_extend(packed >> 18U, 19U);
                const std::int32_t raw_z = sign_extend(packed >> 37U, 19U);
                working_state_.gyro_dps[0] = static_cast<float>(raw_x) * (1.0f / 32.0f);
                working_state_.gyro_dps[1] = static_cast<float>(raw_y) * (1.0f / 64.0f);
                working_state_.gyro_dps[2] = static_cast<float>(raw_z) * (1.0f / 64.0f);
            }
            else
            {
                if (payload_len < 12U)
                {
                    bad_frame_count_.fetch_add(1U, std::memory_order_relaxed);
                    return false;
                }
                working_state_.gyro_dps[0] =
                    static_cast<float>(core::decode_i32_le(&payload[0])) * GYRO_UART_SCALE_DPS;
                working_state_.gyro_dps[1] =
                    static_cast<float>(core::decode_i32_le(&payload[4])) * GYRO_UART_SCALE_DPS;
                working_state_.gyro_dps[2] =
                    static_cast<float>(core::decode_i32_le(&payload[8])) * GYRO_UART_SCALE_DPS;
            }
            for (std::size_t i = 0U; i < 3U; ++i)
            {
                working_state_.gyro_radps[i] = working_state_.gyro_dps[i] * DEG_TO_RAD;
            }
            working_state_.has_gyro = true;
            working_state_.gyro_timestamp = now;
            working_state_.last_update = now;
            state_.publish(working_state_);
            frame_count_.fetch_add(1U, std::memory_order_relaxed);
            return true;

        case TYPE_EULER:
            if (payload_len < 6U)
            {
                bad_frame_count_.fetch_add(1U, std::memory_order_relaxed);
                return false;
            }
            working_state_.roll_deg =
                static_cast<float>(core::decode_i16_le(&payload[0])) * EULER_SCALE_DEG;
            working_state_.pitch_deg =
                static_cast<float>(core::decode_i16_le(&payload[2])) * EULER_SCALE_DEG;
            working_state_.yaw_deg =
                static_cast<float>(core::decode_i16_le(&payload[4])) * EULER_SCALE_DEG;
            working_state_.roll_rad = working_state_.roll_deg * DEG_TO_RAD;
            working_state_.pitch_rad = working_state_.pitch_deg * DEG_TO_RAD;
            working_state_.yaw_rad = working_state_.yaw_deg * DEG_TO_RAD;
            working_state_.has_euler = true;
            working_state_.euler_timestamp = now;
            working_state_.last_update = now;
            state_.publish(working_state_);
            frame_count_.fetch_add(1U, std::memory_order_relaxed);
            return true;

        case TYPE_QUATERNION:
        {
            std::array<float, 4> q{};
            if (is_can)
            {
                if (payload_len < 7U)
                {
                    bad_frame_count_.fetch_add(1U, std::memory_order_relaxed);
                    return false;
                }
                const std::uint64_t packed = unpack_u56_le(payload);
                q[0] = static_cast<float>(sign_extend(packed, 14U)) * QUAT_CAN_INV_SCALE;
                q[1] = static_cast<float>(sign_extend(packed >> 14U, 14U)) * QUAT_CAN_INV_SCALE;
                q[2] = static_cast<float>(sign_extend(packed >> 28U, 14U)) * QUAT_CAN_INV_SCALE;
                q[3] = static_cast<float>(sign_extend(packed >> 42U, 14U)) * QUAT_CAN_INV_SCALE;
            }
            else
            {
                if (payload_len < 8U)
                {
                    bad_frame_count_.fetch_add(1U, std::memory_order_relaxed);
                    return false;
                }
                q[0] = static_cast<float>(core::decode_i16_le(&payload[0])) * QUAT_UART_INV_SCALE;
                q[1] = static_cast<float>(core::decode_i16_le(&payload[2])) * QUAT_UART_INV_SCALE;
                q[2] = static_cast<float>(core::decode_i16_le(&payload[4])) * QUAT_UART_INV_SCALE;
                q[3] = static_cast<float>(core::decode_i16_le(&payload[6])) * QUAT_UART_INV_SCALE;
            }
            normalize_quat(q);
            working_state_.quaternion = q;
            working_state_.has_quaternion = true;
            working_state_.quaternion_timestamp = now;
            working_state_.last_update = now;
            state_.publish(working_state_);
            frame_count_.fetch_add(1U, std::memory_order_relaxed);
            return true;
        }

        case TYPE_TEMPERATURE:
        {
            if (payload_len < 4U)
            {
                bad_frame_count_.fetch_add(1U, std::memory_order_relaxed);
                return false;
            }
            const std::int16_t icm_raw = core::decode_i16_le(&payload[0]);
            const std::int16_t xv_raw = core::decode_i16_le(&payload[2]);
            working_state_.temperature_icm_c = static_cast<float>(icm_raw) * TEMP_SCALE_C;
            if (xv_raw == XV_TEMP_INVALID_RAW)
            {
                working_state_.xv_temp_valid = false;
                working_state_.temperature_xv_c = 0.0f;
            }
            else
            {
                working_state_.xv_temp_valid = true;
                working_state_.temperature_xv_c = static_cast<float>(xv_raw) * TEMP_SCALE_C;
            }
            working_state_.has_temperature = true;
            working_state_.temperature_timestamp = now;
            working_state_.last_update = now;
            state_.publish(working_state_);
            frame_count_.fetch_add(1U, std::memory_order_relaxed);
            return true;
        }

        case TYPE_CPU:
            if (payload_len < 2U)
            {
                bad_frame_count_.fetch_add(1U, std::memory_order_relaxed);
                return false;
            }
            working_state_.cpu_usage_pct =
                static_cast<float>(core::decode_u16_le(&payload[0])) * CPU_SCALE_PCT;
            working_state_.has_cpu = true;
            working_state_.cpu_timestamp = now;
            working_state_.last_update = now;
            state_.publish(working_state_);
            frame_count_.fetch_add(1U, std::memory_order_relaxed);
            return true;

        case TYPE_DIAGNOSTICS:
        {
            if (is_can || payload_len < 24U)
            {
                bad_frame_count_.fetch_add(1U, std::memory_order_relaxed);
                return false;
            }
            ExamenAHRSDiagnostics diag{};
            diag.version = payload[0];
            diag.rate_valid = (payload[1] & 0x01U) != 0U;
            diag.xv_disabled = (payload[1] & 0x02U) != 0U;
            diag.icm_rate_hz = core::decode_u16_le(&payload[2]);
            diag.processed_rate_hz = core::decode_u16_le(&payload[4]);
            diag.xv_consumed_rate_hz = core::decode_u16_le(&payload[6]);
            diag.dropped_frames = core::decode_u32_le(&payload[8]);
            diag.icm_queue_overflow_count = core::decode_u32_le(&payload[12]);
            diag.xv_queue_overflow_count = core::decode_u32_le(&payload[16]);
            diag.usb_sample_drop_count = core::decode_u32_le(&payload[20]);
            diag.timestamp = now;
            diagnostics_.publish(diag);
            working_state_.last_update = now;
            state_.publish(working_state_);
            frame_count_.fetch_add(1U, std::memory_order_relaxed);
            return true;
        }

        case TYPE_RESET_ACK:
            if (payload_len < 1U)
            {
                bad_frame_count_.fetch_add(1U, std::memory_order_relaxed);
                return false;
            }
            reset_ack_count_.fetch_add(1U, std::memory_order_relaxed);
            working_state_.last_update = now;
            state_.publish(working_state_);
            frame_count_.fetch_add(1U, std::memory_order_relaxed);
            return true;

        case TYPE_YAW_ACK:
        {
            if (payload_len < 2U)
            {
                bad_frame_count_.fetch_add(1U, std::memory_order_relaxed);
                return false;
            }
            ExamenAHRSYawAck ack{};
            ack.yaw_deg = static_cast<float>(core::decode_i16_le(&payload[0])) * EULER_SCALE_DEG;
            ack.yaw_rad = ack.yaw_deg * DEG_TO_RAD;
            ack.timestamp = now;
            last_yaw_ack_.publish(ack);
            working_state_.last_update = now;
            state_.publish(working_state_);
            frame_count_.fetch_add(1U, std::memory_order_relaxed);
            return true;
        }

        case TYPE_ALLOC_ACK:
        {
            if (payload_len < 7U)
            {
                bad_frame_count_.fetch_add(1U, std::memory_order_relaxed);
                return false;
            }
            const std::uint8_t flags = payload[5];
            ExamenAHRSAllocation alloc{};
            alloc.type = static_cast<ExamenAHRSDataType>(payload[0]);
            alloc.requested_hz = core::decode_u16_le(&payload[1]);
            alloc.allocated_hz = core::decode_u16_le(&payload[3]);
            alloc.enabled = (flags & 0x01U) != 0U;
            alloc.primary = (flags & 0x02U) != 0U;
            alloc.downshifted = (flags & 0x04U) != 0U;
            alloc.rejected = (flags & 0x08U) != 0U;
            alloc.auto_allocated = (flags & 0x10U) != 0U;
            alloc.reject_reason =
                static_cast<ExamenAHRSRejectReason>((flags >> 5U) & 0x03U);
            alloc.order = payload[6];
            alloc.timestamp = now;
            last_allocation_.publish(alloc);
            working_state_.last_update = now;
            state_.publish(working_state_);
            frame_count_.fetch_add(1U, std::memory_order_relaxed);
            return true;
        }

        default:
            bad_frame_count_.fetch_add(1U, std::memory_order_relaxed);
            return false;
    }
}
}    // namespace unimux::device
