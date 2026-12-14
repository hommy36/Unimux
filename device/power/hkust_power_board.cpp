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
 * @brief unimux 库文件:device/power/hkust_power_board.cpp
================================================================================
 */
#include "unimux/device/power/hkust_power_board.hpp"
#include "unimux/core/codec.hpp"

#include <algorithm>
#include <bit>
#include <cmath>

namespace unimux::device
{
namespace
{
constexpr float POWER_SCALE_INV = 1.0f / 64.0f;    // 0.015625 W/LSB
constexpr std::int32_t POWER_OFFSET_RAW = 16384;   // 零功率偏置(对应 -256 W ~ +768 W)
constexpr float CAP_ENERGY_FULL_RAW = 250.0f;      // 电容能量协议满量程

float decode_scaled_power(const std::uint8_t *bytes) noexcept
{
    const std::uint16_t raw = core::decode_u16_le(bytes);
    return static_cast<float>(static_cast<std::int32_t>(raw) - POWER_OFFSET_RAW) *
           POWER_SCALE_INV;
}
}    // namespace

HKUSTPowerBoard::HKUSTPowerBoard(pal::CANPort &can,
                                 const HKUSTPowerBoardConfig &config) noexcept
    : can_{can}, config_{config}
{
}

core::Status HKUSTPowerBoard::send(const HKUSTPowerBoardCommand &command) noexcept
{
    const pal::CANId tx_id{config_.tx_id, false};
    if (!tx_id.is_valid())
    {
        return {core::StatusCode::InvalidArgument, core::Source::Device};
    }

    pal::CANFrame frame{};
    frame.id = tx_id;
    frame.size = 8U;
    frame.data[0] = static_cast<std::uint8_t>(
        (command.enable_dcdc ? 0x01U : 0U) |
        (command.system_restart ? 0x02U : 0U) |
        (command.clear_error ? 0x20U : 0U) |
        (command.enable_active_charging_limit ? 0x40U : 0U) |
        (command.use_new_feedback ? 0x80U : 0U));
    core::encode_u16_le(&frame.data[1], command.referee_power_limit_w);
    core::encode_u16_le(&frame.data[3], command.referee_energy_buffer_j);
    frame.data[5] = command.active_charging_limit_ratio;
    frame.data[6] = 0U;
    frame.data[7] = 0U;

    return can_.send(frame, config_.send_timeout);
}

bool HKUSTPowerBoard::feed(const pal::CANFrame &frame, core::TimePoint now) noexcept
{
    if (frame.id.is_extended || frame.size < 8U)
    {
        return false;
    }

    const bool is_new_id = frame.id.value == config_.rx_id_new;
    const bool is_legacy_id = frame.id.value == config_.rx_id_legacy;
    if (!is_new_id && !is_legacy_id)
    {
        return false;
    }

    const std::uint8_t status = frame.data[0];
    HKUSTPowerBoardState sample{};
    sample.status_raw = status;
    sample.is_output_enabled = ((status >> 7U) & 0x01U) != 0U;
    sample.is_new_feedback = ((status >> 6U) & 0x01U) != 0U;
    sample.wpt_status = static_cast<PowerBoardWPTStatus>((status >> 4U) & 0x03U);
    sample.limit_factor = static_cast<PowerBoardLimitFactor>((status >> 2U) & 0x03U);
    sample.error_level = static_cast<PowerBoardErrorLevel>(status & 0x03U);

    if (is_new_id)
    {
        sample.chassis_power_w = decode_scaled_power(&frame.data[1]);
        sample.referee_power_w = decode_scaled_power(&frame.data[3]);
        sample.has_referee_power = true;
    }
    else
    {
        const std::uint32_t chassis_bits = core::decode_u32_le(&frame.data[1]);
        const float chassis_power = std::bit_cast<float>(chassis_bits);
        if (!std::isfinite(chassis_power))
        {
            return false;
        }
        sample.chassis_power_w = chassis_power;
        sample.referee_power_w = 0.0f;
        sample.has_referee_power = false;
    }

    sample.chassis_power_limit_w = core::decode_u16_le(&frame.data[5]);
    sample.cap_energy_raw = frame.data[7];
    sample.cap_energy_ratio =
        std::clamp(static_cast<float>(sample.cap_energy_raw) / CAP_ENERGY_FULL_RAW,
                   0.0f, 1.0f);
    sample.timestamp = now;
    sample.is_valid = true;

    state_.publish(sample);
    frame_count_.fetch_add(1U, std::memory_order_relaxed);
    return true;
}

HKUSTPowerBoardState HKUSTPowerBoard::state() const noexcept
{
    return state_.read();
}

bool HKUSTPowerBoard::is_online(core::TimePoint now) const noexcept
{
    const HKUSTPowerBoardState current = state_.read();
    return current.is_valid && !core::is_stale(current.timestamp, now, config_.online_timeout);
}

std::uint32_t HKUSTPowerBoard::frame_count() const noexcept
{
    return frame_count_.load(std::memory_order_relaxed);
}

std::uint32_t HKUSTPowerBoard::tx_id() const noexcept
{
    return config_.tx_id;
}

std::uint32_t HKUSTPowerBoard::rx_id_legacy() const noexcept
{
    return config_.rx_id_legacy;
}

std::uint32_t HKUSTPowerBoard::rx_id_new() const noexcept
{
    return config_.rx_id_new;
}
}    // namespace unimux::device
