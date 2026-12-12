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
 * @brief unimux 库文件:device/bridge/mcp25625.cpp
================================================================================
 */
#include "unimux/device/bridge/mcp25625.hpp"

#include <cstring>

namespace unimux::device
{
namespace
{
constexpr std::uint8_t CMD_RESET = 0xC0U;
constexpr std::uint8_t CMD_READ = 0x03U;
constexpr std::uint8_t CMD_WRITE = 0x02U;
constexpr std::uint8_t CMD_BIT_MODIFY = 0x05U;
constexpr std::uint8_t CMD_READ_STATUS = 0xA0U;
constexpr std::uint8_t CMD_RTS_TXB_BASE = 0x80U;

constexpr std::uint8_t REG_CANSTAT = 0x0EU;
constexpr std::uint8_t REG_CANCTRL = 0x0FU;
constexpr std::uint8_t REG_CNF3 = 0x28U;    // 连续写 CNF3、CNF2、CNF1 三个字节
constexpr std::uint8_t REG_CANINTE = 0x2BU;
constexpr std::uint8_t REG_CANINTF = 0x2CU;
constexpr std::uint8_t REG_EFLG = 0x2DU;
constexpr std::uint8_t REG_TEC = 0x1CU;
constexpr std::uint8_t REG_TXB0CTRL = 0x30U;
constexpr std::uint8_t REG_TXB0SIDH = 0x31U;
constexpr std::uint8_t REG_TXB_STRIDE = 0x10U;
constexpr std::uint8_t REG_RXB0CTRL = 0x60U;
constexpr std::uint8_t REG_RXB1CTRL = 0x70U;
constexpr std::uint8_t REG_RXB0SIDH = 0x61U;
constexpr std::uint8_t REG_RXB1SIDH = 0x71U;
constexpr std::uint8_t REG_BFPCTRL = 0x0CU;
constexpr std::uint8_t REG_TXRTSCTRL = 0x0DU;

// 状态寄存器里的中断标志与发送请求位
constexpr std::uint8_t STATUS_RX0IF = 0x01U;
constexpr std::uint8_t STATUS_RX1IF = 0x02U;
constexpr std::uint8_t STATUS_TXREQ_MASKS[] = {0x04U, 0x10U, 0x40U};
constexpr std::uint8_t CANINTE_RX_ENABLE = STATUS_RX0IF | STATUS_RX1IF;

// 接收滤波器与屏蔽寄存器的起始地址:每组 4 字节,最后两组是屏蔽寄存器
constexpr std::uint8_t FILTER_ADDRESSES[] = {0x00U, 0x04U, 0x08U, 0x10U, 0x14U, 0x18U, 0x20U, 0x24U};
constexpr std::size_t FILTER_REGISTER_BYTES = 4U;

// 寄存器位值(MCP25625 数据手册 RXB0CTRL=0x60 / RXB1CTRL=0x70):
// RXM[1:0] = 11(bit6:5) 关闭滤波接收全部标准+扩展帧; BUKT(bit2) = 1 允许 RXB0 溢出到 RXB1
constexpr std::uint8_t RXB0CTRL_RECEIVE_ALL = 0x64U;    // RXM=11, BUKT=1
constexpr std::uint8_t RXB1CTRL_RECEIVE_ALL = 0x60U;    // RXM=11
constexpr std::uint8_t TXB0CTRL_SEND_HIGH_PRIORITY = 0x03U;    // 请求发送并选高优先级
constexpr std::uint8_t CANCTRL_CONFIG_MODE = 0x80U;
constexpr std::uint8_t CANCTRL_ONE_SHOT = 0x08U;
constexpr std::uint8_t MODE_MASK = 0xE0U;    // CANCTRL 与 CANSTAT 里的模式位

// 位时序:CNF3、CNF2、CNF1。500 kbit/s 用默认表,其余只改需要动的那一字节
constexpr std::uint8_t TIMING_DEFAULT[3] = {0x03U, 0xBEU, 0x00U};
constexpr std::uint8_t TIMING_1M[3] = {0x01U, 0x8CU, 0x00U};
constexpr std::uint8_t CNF1_125K = 0x03U;
constexpr std::uint8_t CNF1_250K = 0x01U;

// 缓冲尺寸:发送是 命令 + 地址 + 4 字节 ID + 1 字节 DLC + 8 字节数据;
// 接收是 4 字节 ID + 1 字节 DLC + 8 字节数据;寄存器读写是 命令 + 地址 + 数据
constexpr std::size_t TX_BUFFER_SIZE = 16U;
constexpr std::size_t RX_BUFFER_SIZE = 13U;
constexpr std::size_t REGISTER_DATA_MAX = 14U;
constexpr std::size_t REGISTER_BUFFER_SIZE = 16U;

// PlatformError 的 detail:记录 SPI 操作失败在哪一步。
constexpr std::uint8_t STEP_READ_STATUS = 0x01U;      // 读状态寄存器
constexpr std::uint8_t STEP_LOAD_BUFFER = 0x02U;      // 写发送缓冲
constexpr std::uint8_t STEP_WRITE_CONTROL = 0x03U;    // 写发送控制与缓冲
constexpr std::uint8_t STEP_REQUEST_TX = 0x04U;       // 请求发送
constexpr std::uint8_t STEP_READ_BUFFER = 0x05U;      // 读接收缓冲
constexpr std::uint8_t STEP_CLEAR_FLAG = 0x06U;       // 清接收中断标志
constexpr std::uint8_t STEP_INIT_RESET = 0x10U;       // 初始化:复位命令
constexpr std::uint8_t STEP_INIT_MODE = 0x11U;        // 初始化:切模式
constexpr std::uint8_t STEP_INIT_TIMING = 0x12U;      // 初始化:写位时序
constexpr std::uint8_t STEP_INIT_FILTERS = 0x13U;     // 初始化:清滤波与屏蔽
constexpr std::uint8_t STEP_INIT_CONTROL = 0x14U;     // 初始化:写接收与总线控制
constexpr std::uint8_t EFLG_BUS_ERROR = 0x38U;        // RXEP、TXEP、TXBO

constexpr std::uint32_t SPI_TIMEOUT_MS = 5U;
constexpr std::uint32_t SEND_POLL_US = 100U;
}    // namespace

MCP25625::MCP25625(pal::SPIPort &spi, pal::GPIO &gpio, pal::Clock &clock,
                   const MCP25625Config &config) noexcept
    : spi_{spi}, gpio_{gpio}, clock_{clock}, config_{config}, cs_{gpio, config.cs}
{
}

core::Status MCP25625::init() noexcept
{
    using core::Source;
    using core::StatusCode;

    is_initialized_ = false;
    // rst 允许为 NO_PIN(硬件拉高不控制),仅 cs 必须有效
    if (!config_.cs.is_valid() || config_.oscillator_hz != 20'000'000U)
    {
        return {StatusCode::InvalidArgument, Source::Device};
    }
    if (config_.bitrate != 125'000U && config_.bitrate != 250'000U &&
        config_.bitrate != 500'000U && config_.bitrate != 1'000'000U)
    {
        return {StatusCode::InvalidArgument, Source::Device};
    }

    // 片选初始为高;若配置了复位脚则执行硬复位脉冲
    UNIMUX_TRY(gpio_.set_output(config_.cs, pal::PinOutputType::PushPull, true,
                                pal::PinSpeed::VeryHigh));
    if (config_.rst.is_valid())
    {
        UNIMUX_TRY(gpio_.set_output(config_.rst, pal::PinOutputType::PushPull, false,
                                    pal::PinSpeed::VeryHigh));
        clock_.delay(core::us{1'000U});
        gpio_.write(config_.rst, true);
        clock_.delay(core::us{10'000U});
    }

    const std::uint8_t reset_command = CMD_RESET;
    std::uint8_t response = 0U;
    if (!transfer(&reset_command, &response, 1U))
    {
        return {StatusCode::PlatformError, Source::Device, STEP_INIT_RESET};
    }
    clock_.delay(core::us{10'000U});

    if (!set_mode(MCP25625Mode::Config))
    {
        return {StatusCode::PlatformError, Source::Device, STEP_INIT_MODE};
    }
    if (!load_timing())
    {
        return {StatusCode::PlatformError, Source::Device, STEP_INIT_TIMING};
    }

    const std::uint8_t zeros[FILTER_REGISTER_BYTES] = {};
    for (const std::uint8_t address : FILTER_ADDRESSES)
    {
        if (!write_regs(address, zeros, sizeof(zeros)))
        {
            return {StatusCode::PlatformError, Source::Device, STEP_INIT_FILTERS};
        }
    }

    const std::uint8_t value_zero = 0U;
    const std::uint8_t rx0_control = RXB0CTRL_RECEIVE_ALL;
    const std::uint8_t rx1_control = RXB1CTRL_RECEIVE_ALL;
    if (!write_regs(REG_BFPCTRL, &value_zero, 1U) ||
        !write_regs(REG_TXRTSCTRL, &value_zero, 1U) ||
        !write_regs(REG_RXB0CTRL, &rx0_control, 1U) ||
        !write_regs(REG_RXB1CTRL, &rx1_control, 1U) ||
        !write_regs(REG_CANINTE, &value_zero, 1U) ||
        !write_regs(REG_CANINTF, &value_zero, 1U))
    {
        return {StatusCode::PlatformError, Source::Device, STEP_INIT_CONTROL};
    }

    const std::uint8_t can_control = static_cast<std::uint8_t>(
        CANCTRL_CONFIG_MODE | (config_.one_shot ? CANCTRL_ONE_SHOT : 0x00U));
    if (!write_regs(REG_CANCTRL, &can_control, 1U) || !set_mode(config_.mode))
    {
        return {StatusCode::PlatformError, Source::Device, STEP_INIT_MODE};
    }

    is_initialized_ = true;
    error_count_ = 0U;
    return core::Ok;
}

core::Status MCP25625::send(const pal::CANFrame &frame, core::Duration timeout) noexcept
{
    using core::Source;
    using core::StatusCode;
    if (!frame.id.is_valid() || frame.size > 8U || timeout < core::Duration::zero())
    {
        return {StatusCode::InvalidArgument, Source::Device};
    }
    if (!is_initialized_)
    {
        return {StatusCode::NotInitialized, Source::Device};
    }

    const auto start = clock_.now();
    std::uint8_t tx_buffer = 0U;
    for (;;)
    {
        std::uint8_t status = 0U;
        if (!read_status(status))
        {
            ++error_count_;
            return {StatusCode::PlatformError, Source::Device, STEP_READ_STATUS};
        }
        bool buffer_available = false;
        for (std::uint8_t index = 0U; index < 3U; ++index)
        {
            if ((status & STATUS_TXREQ_MASKS[index]) == 0U)
            {
                tx_buffer = index;
                buffer_available = true;
                break;
            }
        }
        if (buffer_available)
        {
            break;
        }
        if (clock_.now() - start >= timeout)
        {
            ++error_count_;
            return {timeout == core::Duration::zero() ? StatusCode::Busy : StatusCode::Timeout,
                    Source::Device};
        }
        clock_.delay(core::us{SEND_POLL_US});
    }

    const std::uint8_t tx_control_address =
        static_cast<std::uint8_t>(REG_TXB0CTRL + tx_buffer * REG_TXB_STRIDE);
    std::uint8_t buffer[TX_BUFFER_SIZE] = {CMD_WRITE, tx_control_address,
                                           TXB0CTRL_SEND_HIGH_PRIORITY};
    if (frame.id.is_extended)
    {
        const std::uint32_t id = frame.id.value;
        buffer[3] = static_cast<std::uint8_t>(id >> 21U);
        buffer[4] = static_cast<std::uint8_t>(((id >> 18U) & 0x07U) << 5U | 0x08U |
                                              ((id >> 16U) & 0x03U));
        buffer[5] = static_cast<std::uint8_t>(id >> 8U);
        buffer[6] = static_cast<std::uint8_t>(id & 0xFFU);
    }
    else
    {
        buffer[3] = static_cast<std::uint8_t>(frame.id.value >> 3U);
        buffer[4] = static_cast<std::uint8_t>((frame.id.value & 0x07U) << 5U);
        buffer[5] = 0U;
        buffer[6] = 0U;
    }
    buffer[7] = frame.size;
    std::memcpy(&buffer[8], frame.data, frame.size);

    if (!transfer(buffer, nullptr, sizeof(buffer)))
    {
        ++error_count_;
        return {StatusCode::PlatformError, Source::Device, STEP_LOAD_BUFFER};
    }

    const std::uint8_t rts = static_cast<std::uint8_t>(CMD_RTS_TXB_BASE | (1U << tx_buffer));
    std::uint8_t response = 0U;
    if (!transfer(&rts, &response, 1U))
    {
        ++error_count_;
        return {StatusCode::PlatformError, Source::Device, STEP_REQUEST_TX};
    }

    return core::Ok;
}

core::Status MCP25625::enable_receive_interrupts() noexcept
{
    using core::Source;
    using core::StatusCode;

    if (!is_initialized_)
    {
        return {StatusCode::NotInitialized, Source::Device};
    }
    if (!write_regs(REG_CANINTE, &CANINTE_RX_ENABLE, 1U))
    {
        ++error_count_;
        return {StatusCode::PlatformError, Source::Device, STEP_INIT_CONTROL};
    }
    return core::Ok;
}

core::Result<MCP25625Diagnostics> MCP25625::diagnostics() const noexcept
{
    using core::Source;
    using core::StatusCode;

    if (!is_initialized_)
    {
        return {StatusCode::NotInitialized, Source::Device};
    }

    std::uint8_t counters[2]{};
    MCP25625Diagnostics snapshot{};
    if (!read_regs(REG_TEC, counters, sizeof(counters)) ||
        !read_regs(REG_EFLG, &snapshot.error_flags, 1U) ||
        !read_status(snapshot.transmit_requests))
    {
        return {StatusCode::PlatformError, Source::Device, STEP_READ_STATUS};
    }
    snapshot.transmit_errors = counters[0];
    snapshot.receive_errors = counters[1];
    snapshot.transmit_requests = static_cast<std::uint8_t>(
        ((snapshot.transmit_requests & STATUS_TXREQ_MASKS[0]) != 0U ? 0x01U : 0U) |
        ((snapshot.transmit_requests & STATUS_TXREQ_MASKS[1]) != 0U ? 0x02U : 0U) |
        ((snapshot.transmit_requests & STATUS_TXREQ_MASKS[2]) != 0U ? 0x04U : 0U));
    return snapshot;
}

core::Result<pal::CANFrame> MCP25625::receive() noexcept
{
    using core::Source;
    using core::StatusCode;

    if (!is_initialized_)
    {
        return {StatusCode::NotInitialized, Source::Device};
    }

    std::uint8_t status = 0U;
    if (!read_status(status))
    {
        return {StatusCode::PlatformError, Source::Device, STEP_READ_STATUS};
    }

    const bool has_rx0 = (status & STATUS_RX0IF) != 0U;
    const bool has_rx1 = (status & STATUS_RX1IF) != 0U;
    if (!has_rx0 && !has_rx1)
    {
        return {StatusCode::NotReady, Source::Device};
    }

    const std::uint8_t address = has_rx0 ? REG_RXB0SIDH : REG_RXB1SIDH;
    std::uint8_t raw[RX_BUFFER_SIZE] = {};
    if (!read_regs(address, raw, sizeof(raw)))
    {
        return {StatusCode::PlatformError, Source::Device, STEP_READ_BUFFER};
    }

    const bool is_extended = (raw[1] & 0x08U) != 0U;
    // 标准帧的 RTR 位在 SIDL.SRR，扩展帧的 RTR 位在 DLC.RTR。
    const bool is_remote = is_extended ? (raw[4] & 0x40U) != 0U : (raw[1] & 0x10U) != 0U;
    std::uint32_t id = static_cast<std::uint32_t>(raw[0]) << 3U | (raw[1] >> 5U);
    if (is_extended)
    {
        id = (id << 18U) | (static_cast<std::uint32_t>(raw[1] & 0x03U) << 16U) |
             (static_cast<std::uint32_t>(raw[2]) << 8U) | raw[3];
    }

    // 先清标志再判定远程帧:远程帧同样要消费掉,否则会一直卡在同一个缓冲。
    if (!modify(REG_CANINTF, has_rx0 ? STATUS_RX0IF : STATUS_RX1IF, 0U))
    {
        return {StatusCode::PlatformError, Source::Device, STEP_CLEAR_FLAG};
    }
    if (is_remote)
    {
        return {StatusCode::Unsupported, Source::Device};
    }

    pal::CANFrame sample{};
    sample.id = pal::CANId{id, is_extended};
    const auto dlc = static_cast<std::uint8_t>(raw[4] & 0x0FU);
    sample.size = dlc < 8U ? dlc : 8U;
    std::memcpy(sample.data, &raw[5], sample.size);
    return sample;
}

bool MCP25625::is_bus_ok() const noexcept
{
    std::uint8_t error_flags = 0U;
    return is_initialized_ && read_regs(REG_EFLG, &error_flags, 1U) &&
           (error_flags & EFLG_BUS_ERROR) == 0U;
}

bool MCP25625::is_initialized() const noexcept
{
    return is_initialized_;
}

std::uint32_t MCP25625::error_count() const noexcept
{
    return error_count_;
}

bool MCP25625::transfer(const std::uint8_t *tx, std::uint8_t *rx, std::uint16_t size) const noexcept
{
    if (tx == nullptr || size == 0U)
    {
        return false;
    }
    if (rx == nullptr)
    {
        return spi_.write(&cs_, {tx, size}, core::ms{SPI_TIMEOUT_MS}).is_ok();
    }
    return spi_.write_read(&cs_, {tx, size}, {rx, size}, core::ms{SPI_TIMEOUT_MS}).is_ok();
}

bool MCP25625::read_regs(std::uint8_t address, std::uint8_t *data, std::uint8_t size) const noexcept
{
    if (data == nullptr || size == 0U || size > REGISTER_DATA_MAX)
    {
        return false;
    }

    std::uint8_t tx[REGISTER_BUFFER_SIZE] = {CMD_READ, address};
    std::uint8_t rx[REGISTER_BUFFER_SIZE] = {};
    if (!transfer(tx, rx, static_cast<std::uint16_t>(size + 2U)))
    {
        return false;
    }
    std::memcpy(data, &rx[2], size);
    return true;
}

bool MCP25625::write_regs(std::uint8_t address, const std::uint8_t *data,
                          std::uint8_t size) noexcept
{
    if (data == nullptr || size == 0U || size > REGISTER_DATA_MAX)
    {
        return false;
    }

    std::uint8_t tx[REGISTER_BUFFER_SIZE] = {CMD_WRITE, address};
    std::memcpy(&tx[2], data, size);
    return transfer(tx, nullptr, static_cast<std::uint16_t>(size + 2U));
}

bool MCP25625::modify(std::uint8_t address, std::uint8_t mask, std::uint8_t value) noexcept
{
    const std::uint8_t tx[4] = {CMD_BIT_MODIFY, address, mask, value};
    return transfer(tx, nullptr, sizeof(tx));
}

bool MCP25625::read_status(std::uint8_t &status) const noexcept
{
    const std::uint8_t tx[2] = {CMD_READ_STATUS, 0U};
    std::uint8_t rx[2] = {};
    if (!transfer(tx, rx, sizeof(tx)))
    {
        return false;
    }
    status = rx[1];
    return true;
}

bool MCP25625::set_mode(MCP25625Mode mode) noexcept
{
    if (!modify(REG_CANCTRL, MODE_MASK, static_cast<std::uint8_t>(mode)))
    {
        return false;
    }

    for (std::uint32_t attempt = 0U; attempt < MODE_TIMEOUT_MS; ++attempt)
    {
        std::uint8_t state = 0U;
        if (!read_regs(REG_CANSTAT, &state, 1U))
        {
            return false;
        }
        if ((state & MODE_MASK) == static_cast<std::uint8_t>(mode))
        {
            return true;
        }
        clock_.delay(core::us{1'000U});
    }
    return false;
}

bool MCP25625::load_timing() noexcept
{
    std::uint8_t timing[3] = {TIMING_DEFAULT[0], TIMING_DEFAULT[1], TIMING_DEFAULT[2]};
    switch (config_.bitrate)
    {
        case 125'000U:
            timing[2] = CNF1_125K;
            break;
        case 250'000U:
            timing[2] = CNF1_250K;
            break;
        case 500'000U:
            break;
        case 1'000'000U:
            timing[0] = TIMING_1M[0];
            timing[1] = TIMING_1M[1];
            break;
        default:
            return false;
    }

    if (!write_regs(REG_CNF3, timing, sizeof(timing)))
    {
        return false;
    }

    std::uint8_t readback[3] = {};
    return read_regs(REG_CNF3, readback, sizeof(readback)) &&
           std::memcmp(timing, readback, sizeof(timing)) == 0;
}
}    // namespace unimux::device
