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
 * @brief 提供设备层的主机测试。
================================================================================
 */
#include "unimux/device/actuator/led/ws2812.hpp"
#include "unimux/device/link/can_router.hpp"
#include "unimux/device/bridge/mcp25625.hpp"
#include "unimux/device/sensor/input/rc.hpp"
#include "unimux/device/actuator/motor/damiao_motor.hpp"
#include "unimux/device/actuator/motor/dji_motor.hpp"
#include "unimux/device/actuator/motor/robostride_motor.hpp"
#include "unimux/device/actuator/motor/unitree_servo.hpp"
#include "unimux/pal/ports/exti.hpp"
#include "unimux/pal/ports/flash.hpp"
#include "unimux/device/sensor/distance/tof_sense.hpp"
#include "unimux/device/display/font_4x6.hpp"
#include "unimux/device/display/font_6x8.hpp"
#include "unimux/device/display/font_6x12.hpp"
#include "unimux/device/display/font_8x16.hpp"
#include "unimux/device/display/font_12x24.hpp"
#include "unimux/device/display/font_16x32.hpp"
#include "unimux/device/display/font_cn_12x12.hpp"
#include "unimux/device/display/font_cn_16x16.hpp"
#include "unimux/device/display/mono_oled.hpp"
#include "unimux/device/display/st7789.hpp"
#include "unimux/device/power/hkust_power_board.hpp"
#include "unimux/device/sensor/power/ina226.hpp"
#include "unimux/device/sensor/motion/bmi088.hpp"
#include "unimux/device/sensor/motion/examen_ahrs.hpp"
#include "unimux/device/sensor/motion/icm45686.hpp"
#include "unimux/device/sensor/motion/motion.hpp"
#include "unimux/device/sensor/motion/motion_collector.hpp"
#include "unimux/core/codec.hpp"
#include "unimux/core/event_hook.hpp"
#include "test_check.hpp"
#include <algorithm>
#include <array>
#include <bit>
#include <chrono>
#include <cmath>
#include <span>

namespace
{
using namespace unimux;

class TestUART final : public pal::UARTPort
{
public:
    core::Status write(const std::uint8_t *bytes, std::size_t size) noexcept override
    {
        if (tx_count < tx.size())
        {
            const std::size_t count = std::min(size, tx[tx_count].size());
            std::copy_n(bytes, count, tx[tx_count].begin());
            tx_size[tx_count] = size;
        }
        ++tx_count;
        return core::Ok;
    }

    core::Status write_blocking(const std::uint8_t *bytes, std::size_t size,
                                core::Duration) noexcept override
    {
        return write(bytes, size);
    }

    std::size_t tx_pending() const noexcept override
    {
        return 0U;
    }

    core::Result<std::size_t> read(std::uint8_t *out, std::size_t capacity) noexcept override
    {
        const core::Result<std::size_t> peeked = peek(out, capacity);
        if (!peeked.is_ok())
        {
            return peeked.status();
        }
        const std::size_t count = peeked.value();
        consume(count);
        if (count == 0U)
        {
            return core::Status{core::StatusCode::NotReady, core::Source::Pal};
        }
        return count;
    }

    core::Result<std::size_t> peek(std::uint8_t *out, std::size_t capacity) const noexcept override
    {
        if (out == nullptr || capacity == 0U)
        {
            return {core::StatusCode::InvalidArgument, core::Source::Pal};
        }
        const std::size_t count = std::min(capacity, read_available());
        std::copy_n(data.begin() + position_, count, out);
        return count;
    }

    void consume(std::size_t count) noexcept override
    {
        position_ += static_cast<std::uint32_t>(count);
    }

    std::size_t read_available() const noexcept override
    {
        return length - position_;
    }

    // 复位读指针,便于同一份字节重复解析。
    void position_reset() noexcept
    {
        position_ = 0U;
    }

    std::array<std::uint8_t, 64> data{};
    std::size_t length{0U};

    // 发送记录,按帧保存
    std::array<std::array<std::uint8_t, 32>, 4> tx{};
    std::array<std::size_t, 4> tx_size{};
    std::size_t tx_count{0U};

private:
    std::uint32_t position_{0U};
};

void test_dbus()
{
    TestUART uart;
    // 四个摇杆居中，S1/S2 有效。键盘、滚轮、鼠标均使用不同的字节序列。
    constexpr std::array<std::uint8_t, 18> frame{
        0x00, 0x04, 0x20, 0x00, 0x01, 0x58, 0x12, 0x00, 0xFE, 0xFF,
        0x33, 0x00, 0x01, 0x00, 0x84, 0x81, 0xFF, 0x05};
    std::copy(frame.begin(), frame.end(), uart.data.begin() + 7);
    std::copy(frame.begin(), frame.end(), uart.data.begin() + 25);
    uart.length = 36;
    device::RC rc{uart, {}};
    const core::TimePoint now{std::chrono::milliseconds{20}};
    CHECK(!rc.poll(now));
    uart.length = 43;
    CHECK(rc.poll(now));
    const auto state = rc.state();
    CHECK_EQ(state.mouse_x, 18);
    CHECK_EQ(state.mouse_y, -2);
    CHECK_EQ(state.mouse_z, 51);
    CHECK_EQ(state.keyboard, 0x8184U);
    CHECK(state.is_left_clicked);
    CHECK(!state.is_right_clicked);
    CHECK(state.wheel > 0.77f && state.wheel < 0.78f);
    CHECK(state.timestamp == now);
    CHECK(rc.is_online(now));
    CHECK(!rc.is_online(now + std::chrono::milliseconds{101}));
    // 首拍 36 字节里两帧位置错开,凑不出同步判据,记一次校验失败
    CHECK_EQ(rc.checksum_errors(), 1U);

    // 结构校验失败:全零窗口凑不出两帧同步,计入错误计数
    TestUART garbage;
    garbage.length = 36;
    device::RC broken{garbage, {}};
    CHECK(!broken.poll(now));
    CHECK(broken.checksum_errors() > 0U);
}

void test_can_router()
{
    // CANId 已并入 Ports/can.hpp,范围检查在这里验证
    CHECK((pal::CANId{0x201, false}.is_valid()));
    CHECK((pal::CANId{0x7FF, false}.is_valid()));
    CHECK(!(pal::CANId{0x800, false}.is_valid()));
    CHECK((pal::CANId{0x1FFFFFFF, true}.is_valid()));
    CHECK((pal::CANId{0x800, true}.is_valid()));
    CHECK(!(pal::CANId{0x20000000, true}.is_valid()));
    CHECK((pal::CANId{0x201, false} == pal::CANId{0x201, false}));
    CHECK((pal::CANId{0x201, false} != pal::CANId{0x201, true}));

    device::CANRouter router;
    unsigned extended = 0U;
    unsigned standard = 0U;
    const auto on_frame = [](void *context, const pal::CANFrame &) noexcept
    {
        ++*static_cast<unsigned *>(context);
    };
    CHECK(router.add_masked({0x02000000U, true}, 0x1F000000U, {on_frame, &extended}).is_ok());
    CHECK(router.add({0x15U, false}, {on_frame, &standard}).is_ok());

    pal::CANFrame frame{};
    frame.id = {0x02000115U, true};
    CHECK(router.dispatch(frame));
    frame.id = {0x15U, false};
    CHECK(router.dispatch(frame));
    frame.id = {0x15U, true};
    CHECK(!router.dispatch(frame));
    CHECK_EQ(extended, 1U);
    CHECK_EQ(standard, 1U);
    CHECK_EQ(router.dropped(), 1U);

    // FD 路由是独立的表,与经典路由互不影响
    unsigned fd_hits = 0U;
    const auto on_fd_frame = [](void *context, const pal::CANFDFrame &) noexcept
    {
        ++*static_cast<unsigned *>(context);
    };
    CHECK(router.add_fd({0x301U, false}, {on_fd_frame, &fd_hits}).is_ok());
    CHECK_EQ(router.fd_count(), 1U);

    pal::CANFDFrame fd_frame{};
    fd_frame.id = {0x301U, false};
    fd_frame.size = 32U;
    fd_frame.brs = true;
    CHECK(router.dispatch(fd_frame));
    CHECK_EQ(fd_hits, 1U);

    fd_frame.id = {0x999U, false};
    CHECK(!router.dispatch(fd_frame));
    CHECK_EQ(router.fd_dropped(), 1U);
    CHECK_EQ(router.dropped(), 1U);
}

class TestClock final : public pal::Clock
{
public:
    core::TimePoint now() noexcept override
    {
        return current;
    }
    void delay(core::Duration duration) noexcept override
    {
        current += duration;
    }
    core::TimePoint current{};
};

class TestGPIO final : public pal::GPIO
{
public:
    core::Status set_input(pal::Pin, pal::PinPull) noexcept override
    {
        return core::Ok;
    }
    core::Status set_output(pal::Pin, pal::PinOutputType, bool, pal::PinSpeed) noexcept override
    {
        return core::Ok;
    }
    void write(pal::Pin, bool) noexcept override
    {
    }
    core::Result<bool> read(pal::Pin) const noexcept override
    {
        return false;
    }
};

class MCPRegisters final : public pal::SPIPort
{
public:
    core::Status transfer(const pal::SPIRequest &request, core::Duration) noexcept override
    {
        using core::Source;
        using core::StatusCode;

        if (fail || request.segments.empty())
            return {StatusCode::InvalidArgument, Source::Pal};

        const pal::SPISegment &segment = request.segments.front();
        if (segment.tx == nullptr || segment.tx_size == 0U)
            return {StatusCode::InvalidArgument, Source::Pal};

        const auto *bytes = segment.tx;
        const std::size_t size = segment.tx_size;
        switch (bytes[0])
        {
            case 0xC0:    // RESET
                regs.fill(0U);
                return core::Ok;
            case 0xA0:    // READ STATUS
                if (segment.rx == nullptr)
                    return {StatusCode::InvalidArgument, Source::Pal};
                segment.rx[1] = static_cast<std::uint8_t>(
                    (regs[0x2C] & 3U) | ((tx_busy_mask & 1U) != 0U ? 0x04U : 0U) |
                    ((tx_busy_mask & 2U) != 0U ? 0x10U : 0U) |
                    ((tx_busy_mask & 4U) != 0U ? 0x40U : 0U));
                return core::Ok;
            case 0x81:    // RTS TXB0
            case 0x82:    // RTS TXB1
            case 0x84:    // RTS TXB2
                tx_busy_mask = static_cast<std::uint8_t>(tx_busy_mask | (bytes[0] & 0x07U));
                return core::Ok;
            case 0x03:    // READ
                if (segment.rx == nullptr)
                    return {StatusCode::InvalidArgument, Source::Pal};
                std::copy_n(regs.begin() + bytes[1], size - 2U, segment.rx + 2);
                return core::Ok;
            case 0x02:    // WRITE
                std::copy_n(bytes + 2, size - 2U, regs.begin() + bytes[1]);
                return core::Ok;
            case 0x05:    // BIT MODIFY
                regs[bytes[1]] = static_cast<std::uint8_t>((regs[bytes[1]] & ~bytes[2]) | (bytes[3] & bytes[2]));
                if (bytes[1] == 0x0FU)
                    regs[0x0E] = regs[0x0F] & 0xE0U;
                return core::Ok;
            default:
                return {StatusCode::PlatformError, Source::Pal};
        }
    }
    std::array<std::uint8_t, 256> regs{};
    std::uint8_t tx_busy_mask{};
    bool fail{};
};

void test_mcp25625()
{
    using enum core::StatusCode;
    MCPRegisters spi;
    TestClock clock;
    TestGPIO gpio;
    device::MCP25625 can{spi, gpio, clock, {1U, 2U}};
    pal::CANFrame frame{{0x1FFFABCDU, true}, {0xA5U}, 1U};
    CHECK_EQ(can.send(frame, core::Duration{0}).code, NotInitialized);
    CHECK(can.init().is_ok());
    // 按 MCP25625 手册:RXB0CTRL=0x64(RXM=11 全接收 + BUKT=1), RXB1CTRL=0x60(RXM=11 全接收)
    CHECK_EQ(spi.regs[0x60], 0x64U);
    CHECK_EQ(spi.regs[0x70], 0x60U);
    // rst == NO_PIN 允许仅靠软件 RESET 完成初始化
    {
        MCPRegisters no_rst_spi;
        device::MCP25625 no_rst_can{no_rst_spi, gpio, clock, {1U, pal::NO_PIN}};
        CHECK(no_rst_can.init().is_ok());
        CHECK_EQ(no_rst_spi.regs[0x60], 0x64U);
    }
    CHECK_EQ(can.send(frame, core::Duration{-1}).code, InvalidArgument);
    CHECK(can.send(frame, core::Duration{0}).is_ok());
    CHECK(can.send(frame, core::Duration{0}).is_ok());
    CHECK(can.send(frame, core::Duration{0}).is_ok());
    CHECK_EQ(can.send(frame, core::Duration{0}).code, Busy);
    CHECK_EQ(can.send(frame, core::Duration{200}).code, Timeout);

    // SIDH, SIDL, EID8, EID0, DLC, DATA0. EID17 和 EID16 均置位。
    constexpr std::array<std::uint8_t, 6> encoded{0xFFU, 0xEBU, 0xABU, 0xCDU, 1U, 0xA5U};
    CHECK(std::equal(encoded.begin(), encoded.end(), spi.regs.begin() + 0x31));
    std::copy(encoded.begin(), encoded.end(), spi.regs.begin() + 0x61);
    spi.regs[0x2C] = 1U;
    const auto received_result = can.receive();
    CHECK(received_result.is_ok());
    const pal::CANFrame received = received_result.value();
    CHECK_EQ(received.id, frame.id);
    CHECK_EQ(received.size, 1U);
    CHECK_EQ(received.data[0], 0xA5U);
    // 队列空:暂时没有数据
    CHECK_EQ(can.receive().status().code, NotReady);
    // 标准远程帧使用 SIDL.SRR，扩展远程帧使用 DLC.RTR。
    spi.regs[0x62] = 0x10U;
    spi.regs[0x2C] = 1U;
    CHECK_EQ(can.receive().status().code, Unsupported);
    spi.regs[0x62] = 0x08U;
    spi.regs[0x65] = 0x40U;
    spi.regs[0x2C] = 1U;
    CHECK_EQ(can.receive().status().code, Unsupported);
    spi.fail = true;
    CHECK_EQ(can.send(frame, core::Duration{0}).code, PlatformError);
    const auto init_failed = can.init();
    CHECK(!init_failed.is_ok());
    CHECK_EQ(init_failed.code, PlatformError);
    CHECK(!can.is_initialized());
}

class LedSPI final : public pal::SPIPort
{
public:
    core::Status transfer(const pal::SPIRequest &request, core::Duration) noexcept override
    {
        if (request.segments.empty())
            return {core::StatusCode::InvalidArgument, core::Source::Pal};

        const pal::SPISegment &segment = request.segments.front();
        if (segment.tx == nullptr || segment.tx_size > bytes.size())
            return {core::StatusCode::InvalidArgument, core::Source::Pal};

        length = segment.tx_size;
        std::copy_n(segment.tx, length, bytes.begin());
        return core::Ok;
    }
    std::array<std::uint8_t, 512> bytes{};
    std::size_t length{};
};

void test_ws2812_spi()
{
    LedSPI spi;
    device::WS2812SPI strip{spi, 6'000'000U, 8U};
    CHECK_EQ(strip.init().code, core::StatusCode::Ok);
    strip.set_pixel(7U, 0U, 0x80U, 0U);
    CHECK_EQ(strip.show().code, core::StatusCode::Ok);
    // WS2812B-V5 复位脉宽 >= 280 us (取 300 us): 192 + ceil(300e-6 * 6e6 / 8) + 1 = 418
    CHECK_EQ(spi.length, 418U);
    CHECK_EQ(spi.bytes[168], 0x7CU);
    CHECK_EQ(spi.bytes[169], 0x60U);
    CHECK(std::all_of(spi.bytes.begin() + 192, spi.bytes.begin() + spi.length,
                      [](auto byte)
                      { return byte == 0U; }));
    device::WS2812SPI invalid{spi, 1'000'000U, 8U};
    // 1 MHz 凑不出合规时序
    CHECK_EQ(invalid.init().code, core::StatusCode::InvalidArgument);
    CHECK_EQ(invalid.show().code, core::StatusCode::NotInitialized);
}

class LedPWM final : public pal::PWMStream
{
public:
    core::Status write_stream(std::span<const float> ratios, core::Duration) noexcept override
    {
        if (ratios.size() > values.size())
            return {core::StatusCode::InvalidArgument, core::Source::Pal};
        length = ratios.size();
        std::copy(ratios.begin(), ratios.end(), values.begin());
        return core::Ok;
    }
    std::array<float, 512> values{};
    std::size_t length{};
};

void test_ws2812_pwm()
{
    LedPWM pwm;
    device::WS2812PWM strip{pwm, 8U};
    CHECK_EQ(strip.init().code, core::StatusCode::Ok);
    strip.set_pixel(7U, 0U, 0x80U, 0U);
    CHECK_EQ(strip.show().code, core::StatusCode::Ok);
    // WS2812B-V5 复位脉宽 300 us @ 800 kHz: 192 + 240 = 432
    CHECK_EQ(pwm.length, 432U);
    CHECK_EQ(pwm.values[168], 0.6f);
    CHECK_EQ(pwm.values[169], 0.3f);
    CHECK(std::all_of(pwm.values.begin() + 192, pwm.values.begin() + pwm.length,
                      [](auto ratio)
                      { return ratio == 0.0f; }));

    device::WS2812PWM invalid{pwm, 0U};
    // 灯数为 0 非法
    CHECK_EQ(invalid.init().code, core::StatusCode::InvalidArgument);
    CHECK_EQ(invalid.show().code, core::StatusCode::NotInitialized);
}

class TestCAN final : public pal::CANPort
{
public:
    pal::CANFrame last{};
    bool has_last{false};
    std::size_t send_count{0U};

    core::Status send(const pal::CANFrame &frame, core::Duration) noexcept override
    {
        last = frame;
        has_last = true;
        ++send_count;
        return core::Status{};
    }
    core::Result<pal::CANFrame> receive() noexcept override
    {
        return core::Status{core::StatusCode::NotReady, core::Source::Pal};
    }
    bool is_bus_ok() const noexcept override
    {
        return true;
    }
};

void test_tof_can()
{
    TestCAN can;
    device::TOFSenseConfig config{};
    config.device_id = 0x01U;
    device::TOFSense tof{can, config};

    const std::chrono::milliseconds at{100};
    const core::TimePoint now{at};

    pal::CANFrame frame{};
    frame.id = {0x201U, false};
    frame.size = 8U;
    // 1500 mm,状态 0,信号 100
    frame.data[0] = 0xDCU;
    frame.data[1] = 0x05U;
    frame.data[2] = 0x00U;
    frame.data[3] = 0x00U;
    frame.data[4] = 0x64U;
    frame.data[5] = 0x00U;

    CHECK(tof.feed(frame, now));
    CHECK(std::fabs(tof.sample().distance_m - 1.5f) < 1e-5f);
    CHECK(tof.sample().is_valid);
    CHECK_EQ(tof.sample_version(), 1U);
    CHECK(tof.is_online(now));
    CHECK(!tof.is_online(now + std::chrono::milliseconds{151}));

    // 状态非 0:收到帧但数据无效
    frame.data[3] = 0x01U;
    CHECK(tof.feed(frame, now));
    CHECK(!tof.sample().is_valid);
    CHECK_EQ(tof.sample_version(), 2U);

    // ID 不匹配、扩展帧、短帧都不接收
    frame.data[3] = 0x00U;
    frame.id = {0x202U, false};
    CHECK(!tof.feed(frame, now));
    frame.id = {0x201U, true};
    CHECK(!tof.feed(frame, now));
    frame.id = {0x201U, false};
    frame.size = 7U;
    CHECK(!tof.feed(frame, now));
    CHECK_EQ(tof.bad_frame_count(), 1U);
}

void test_tof_uart()
{
    TestUART uart;
    device::TOFSenseConfig config{};
    config.device_id = 0x01U;
    device::TOFSense tof{uart, config};

    // NLink_TOFSense_Frame0: [0]=0x57, [1]=0x00, [2]=reserved, [3]=ID,
    // [8..10]=dis(mm, int24 LE), [11]=status, [12..13]=signal(uint16 LE), [15]=sum
    std::array<std::uint8_t, 16> frame{};
    frame[0] = 0x57U;
    frame[1] = 0x00U;
    frame[3] = 0x01U;    // ID = 1
    frame[8] = 0xD0U;    // 2000 mm
    frame[9] = 0x07U;
    frame[11] = 0x00U;   // status = 0
    frame[12] = 0x10U;   // signal = 16
    std::uint8_t sum = 0U;
    for (std::size_t i = 0U; i < 15U; ++i)
    {
        sum = static_cast<std::uint8_t>(sum + frame[i]);
    }
    frame[15] = sum;

    std::copy(frame.begin(), frame.end(), uart.data.begin());
    uart.length = frame.size();

    const core::TimePoint now{std::chrono::milliseconds{50}};
    CHECK(tof.poll(now));
    CHECK(std::fabs(tof.sample().distance_m - 2.0f) < 1e-5f);
    CHECK(tof.sample().is_valid);
    CHECK_EQ(tof.sample().signal_strength, 16U);
    CHECK(tof.is_online(now));

    // 校验错:拒绝,并计入坏帧,且不会在残留坏字节上活锁
    uart.position_reset();
    uart.data[15] = static_cast<std::uint8_t>(sum + 1U);
    uart.length = 16U;
    CHECK(!tof.poll(now));
    CHECK_EQ(tof.bad_frame_count(), 1U);
    CHECK_EQ(tof.sample_version(), 1U);

    // 坏帧头紧跟合法帧:必须能跳过坏字节并同步解析后续合法帧
    uart.position_reset();
    uart.data[0] = 0x57U;
    uart.data[1] = 0x00U;
    uart.data[2] = 0xFFU;
    std::copy(frame.begin(), frame.end(), uart.data.begin() + 3);
    uart.length = 3U + frame.size();
    CHECK(tof.poll(now));
    CHECK(std::fabs(tof.sample().distance_m - 2.0f) < 1e-5f);

    // 残帧内载荷含 0x57 时正向重同步不得把真正帧头切碎
    uart.position_reset();
    std::array<std::uint8_t, 16> frame_with_57 = frame;
    frame_with_57[8] = 0x57U;    // 载荷里包含 0x57 (0x0757 = 1879 mm,在 8000 mm 量程内)
    frame_with_57[15] = 0U;
    for (std::size_t i = 0U; i < 15U; ++i)
    {
        frame_with_57[15] = static_cast<std::uint8_t>(frame_with_57[15] + frame_with_57[i]);
    }
    // 前面 4 字节垃圾 + 有效帧的前 12 字节(含载荷内的 0x57),此时还凑不齐完整帧
    uart.data[0] = 0xAAU;
    uart.data[1] = 0xBBU;
    uart.data[2] = 0xCCU;
    uart.data[3] = 0xDDU;
    std::copy_n(frame_with_57.begin(), 12U, uart.data.begin() + 4);
    uart.length = 16U;
    CHECK(!tof.poll(now));
    // 补齐剩余 4 字节后必须完整解出该帧
    std::copy_n(frame_with_57.begin() + 12, 4U, uart.data.begin() + uart.length);
    uart.length += 4U;
    CHECK(tof.poll(now));
    CHECK(tof.sample().is_valid);

    // 非 FD 端口上 poll_fd() 应直接返回 Unsupported,而不是假成功返回 Ok(budget)
    {
        TestCAN classic_can;
        device::CANRouter router;
        CHECK_EQ(router.poll_fd(classic_can).status().code, core::StatusCode::Unsupported);
    }

    // SBUS 失控保护(is_fail_safe)触发时,RC::is_online() 必须返回 false
    {
        TestUART sbus_uart;
        device::RCConfig sbus_cfg{};
        sbus_cfg.protocol = device::RCProtocol::SBUS;
        device::RC rc{sbus_uart, sbus_cfg};
        std::array<std::uint8_t, 25> sbus_frame{};
        sbus_frame[0] = 0x0FU;
        sbus_frame[23] = 0x08U;    // bit3 = fail_safe
        sbus_frame[24] = 0x00U;
        for (int n = 0; n < 5; ++n)
        {
            sbus_uart.position_reset();
            std::copy(sbus_frame.begin(), sbus_frame.end(), sbus_uart.data.begin());
            sbus_uart.length = sbus_frame.size();
            CHECK(rc.poll(now));
        }
        CHECK(rc.state().is_fail_safe);
        CHECK(!rc.is_online(now));
    }

    // 超出量程:收到帧但数据无效
    uart.position_reset();
    std::copy(frame.begin(), frame.end(), uart.data.begin());
    uart.data[8] = 0x41U;    // 0x1F41 = 8001 mm,超出量程
    uart.data[9] = 0x1FU;
    uart.data[15] = 0U;
    for (std::size_t i = 0U; i < 15U; ++i)
    {
        uart.data[15] = static_cast<std::uint8_t>(uart.data[15] + uart.data[i]);
    }
    uart.length = 16U;
    CHECK(tof.poll(now));
    CHECK(!tof.sample().is_valid);
}
// ---------- 端口事件模型接线 ----------

// 假端口按后端语义工作:先入队再 fire 回调,in_isr 由调用方给定
class EventCAN final : public pal::CANPort
{
public:
    static constexpr std::size_t DEPTH = 4U;

    pal::CANFrame queue[DEPTH]{};
    std::size_t queued{0};
    std::uint32_t dropped_frames{0};
    pal::CANPort::RXCallback rx_callback{};
    core::EventHook event_hook{};

    core::Status send(const pal::CANFrame &, core::Duration) noexcept override
    {
        return core::Status{};
    }
    core::Result<pal::CANFrame> receive() noexcept override
    {
        if (queued == 0U)
        {
            return core::Status{core::StatusCode::NotReady, core::Source::Pal};
        }
        const pal::CANFrame frame = queue[0];
        for (std::size_t i = 1U; i < queued; ++i)
        {
            queue[i - 1U] = queue[i];
        }
        --queued;
        return frame;
    }
    bool is_bus_ok() const noexcept override
    {
        return true;
    }
    std::uint32_t dropped() const noexcept override
    {
        return dropped_frames;
    }

    void set_rx_callback(pal::CANPort::RXCallback callback) noexcept override
    {
        rx_callback = callback;
    }
    void set_event_hook(core::EventHook hook) noexcept override
    {
        event_hook = hook;
    }

    // 模拟一次收帧中断:队列满则丢弃并计数,回调仍然 fire
    void on_rx(const pal::CANFrame &frame, bool in_isr) noexcept
    {
        if (queued < DEPTH)
        {
            queue[queued++] = frame;
        }
        else
        {
            ++dropped_frames;
        }
        rx_callback(in_isr, frame);
    }

    void on_event(bool in_isr) noexcept
    {
        event_hook.fire(in_isr);
    }
};

// 范式 A:回调直连,in_isr 由框架告知,应用不用自己判断
struct CANService
{
    device::CANRouter router;
    unsigned frames{0};
    unsigned isr_frames{0};
    bool last_in_isr{false};

    static void on_frame(void *context, bool in_isr, const pal::CANFrame &frame) noexcept
    {
        auto *self = static_cast<CANService *>(context);
        ++self->frames;
        if (in_isr)
        {
            ++self->isr_frames;
        }
        self->last_in_isr = in_isr;
        (void)self->router.dispatch(frame);
    }
};

void test_can_event_model()
{
    pal::CANFrame frame{};
    frame.id = {0x201U, false};
    frame.size = 8U;

    // 未绑定回调时后端照常入队,不得崩溃
    EventCAN idle;
    idle.on_rx(frame, true);
    CHECK_EQ(idle.queued, 1U);

    EventCAN can;
    CANService service;
    can.set_rx_callback({&CANService::on_frame, &service});

    // 回调里能取到本帧:后端先入队再 fire
    can.on_rx(frame, true);
    CHECK_EQ(service.frames, 1U);
    CHECK_EQ(service.isr_frames, 1U);
    CHECK(service.last_in_isr);
    CHECK(can.receive().is_ok());

    // in_isr 由后端现场判定并原样传上来,不是恒为 true
    can.on_rx(frame, false);
    CHECK_EQ(service.frames, 2U);
    CHECK_EQ(service.isr_frames, 1U);
    CHECK(!service.last_in_isr);

    // 队列满:帧丢弃并计入 dropped(),回调仍然 fire——帧按引用传入,不丢数据
    for (std::size_t i = 0U; i < EventCAN::DEPTH + 2U; ++i)
    {
        can.on_rx(frame, true);
    }
    CHECK_EQ(can.dropped(), 3U);
    CHECK_EQ(service.frames, 8U);

    // 范式 C:裸机标志位,事件钩子只负责「来读了」
    core::EventFlag flag;
    can.set_event_hook(flag.hook());
    CHECK(!flag.is_pending());
    can.on_event(true);
    CHECK(flag.is_pending());
    CHECK(flag.take());
    CHECK(!flag.take());

    // 不实现 set_fd_rx_callback 的后端走基类默认空实现,调用不崩
    can.set_fd_rx_callback(pal::CANPort::FDRXCallback{});
}
// ---------- 端口生命周期契约 ----------

// 覆写了生命周期的端口:start/stop 可调用,状态跟着变
class StartableCAN final : public pal::CANPort
{
public:
    bool started{false};

    core::Status start() noexcept override
    {
        started = true;
        return core::Status{};
    }
    core::Status stop() noexcept override
    {
        started = false;
        return core::Status{};
    }
    core::Status send(const pal::CANFrame &, core::Duration) noexcept override
    {
        return core::Status{};
    }
    core::Result<pal::CANFrame> receive() noexcept override
    {
        return core::Status{core::StatusCode::NotReady, core::Source::Pal};
    }
    bool is_bus_ok() const noexcept override
    {
        return true;
    }
};

// Flash 契约是偏移语义:参数是相对 region 起点的偏移,不是绝对地址
class FakeFlash final : public pal::FlashPort
{
public:
    std::size_t last_erase_offset{0};
    std::size_t last_write_offset{0};
    mutable std::size_t last_read_offset{0};

    core::Status erase(std::size_t offset, std::size_t) noexcept override
    {
        last_erase_offset = offset;
        return core::Status{};
    }
    core::Status write(std::size_t offset, const std::uint8_t *, std::size_t) noexcept override
    {
        last_write_offset = offset;
        return core::Status{};
    }
    core::Status read(std::size_t offset, std::uint8_t *, std::size_t) const noexcept override
    {
        last_read_offset = offset;
        return core::Status{};
    }
    core::Result<pal::EraseUnit> erase_unit_at(std::size_t offset) const noexcept override
    {
        pal::EraseUnit unit{};
        unit.start = offset & ~static_cast<std::size_t>(0xFFU);
        unit.size = 0x100U;
        return unit;
    }
    std::size_t write_unit() const noexcept override
    {
        return 8U;
    }
    std::size_t size() const noexcept override
    {
        return 0x10000U;
    }
};

void test_port_lifecycle()
{
    // 没覆写生命周期的端口:默认返回 Unsupported,不假装成功
    TestCAN plain_can;
    CHECK_EQ(plain_can.start().code, core::StatusCode::Unsupported);
    CHECK_EQ(plain_can.stop().code, core::StatusCode::Unsupported);

    TestUART plain_uart;
    CHECK_EQ(plain_uart.start().code, core::StatusCode::Unsupported);
    CHECK_EQ(plain_uart.stop().code, core::StatusCode::Unsupported);

    // 覆写过的端口:生命周期可调用,状态跟着变
    StartableCAN can;
    CHECK(can.start().is_ok());
    CHECK(can.started);
    CHECK(can.stop().is_ok());
    CHECK(!can.started);

    // Flash 契约是偏移语义
    FakeFlash flash;
    CHECK_EQ(flash.size(), 0x10000U);
    CHECK_EQ(flash.write_unit(), 8U);
    CHECK(flash.erase(0x2000U, 0x1000U).is_ok());
    CHECK_EQ(flash.last_erase_offset, 0x2000U);
    CHECK(flash.write(0x3000U, nullptr, 4U).is_ok());
    CHECK_EQ(flash.last_write_offset, 0x3000U);
    CHECK(flash.read(0x4000U, nullptr, 4U).is_ok());
    CHECK_EQ(flash.last_read_offset, 0x4000U);
    const core::Result<pal::EraseUnit> unit = flash.erase_unit_at(0x1234U);
    CHECK(unit.is_ok());
    CHECK_EQ(unit.value().size, 0x100U);
    CHECK_EQ(unit.value().start, 0x1200U);
}

// ---------- IMU 驱动:寄存器文件 + 可手动完成的异步 SPI ----------

// 片选指针 → 从机槽位;lead 是读事务里的填充字节数(ICM 1,BMI 加速度计 2,陀螺 1)。
class FakeImuSpi final : public pal::SPIPort
{
public:
    static constexpr std::size_t kMaxSlaves = 3U;

    void add_slave(pal::Pin pin, std::size_t lead) noexcept
    {
        if (slave_count < kMaxSlaves)
        {
            slaves_[slave_count] = Slave{pin, lead};
            ++slave_count;
        }
    }

    std::uint8_t *regs_of(pal::Pin pin) noexcept
    {
        const int index = index_of(pin);
        return index >= 0 ? regs_[index] : nullptr;
    }

    core::Status transfer(const pal::SPIRequest &request, core::Duration) noexcept override
    {
        using core::Source;
        using core::StatusCode;

        const int dev = index_of(request);
        if (dev < 0 || request.segments.empty())
        {
            return {StatusCode::InvalidArgument, Source::Pal};
        }
        const pal::SPISegment &segment = request.segments.front();
        if (segment.tx == nullptr || segment.tx_size == 0U)
        {
            return {StatusCode::InvalidArgument, Source::Pal};
        }

        const std::uint8_t head = segment.tx[0];
        const std::uint8_t reg = static_cast<std::uint8_t>(head & 0x7FU);
        if ((head & 0x80U) != 0U)    // 读
        {
            if (segment.rx == nullptr)
            {
                return {StatusCode::InvalidArgument, Source::Pal};
            }
            const std::size_t lead = slaves_[dev].lead;
            for (std::size_t i = 0U; i + lead < segment.rx_size; ++i)
            {
                segment.rx[i + lead] = regs_[dev][static_cast<std::uint8_t>(reg + i)];
            }
            return core::Ok;
        }

        for (std::size_t i = 1U; i < segment.tx_size; ++i)
        {
            regs_[dev][static_cast<std::uint8_t>(reg + i - 1U)] = segment.tx[i];
        }
        return core::Ok;
    }

    core::Status submit(const pal::SPIRequest &request, pal::SPICompletion callback) noexcept override
    {
        using core::Source;
        using core::StatusCode;

        const int dev = index_of(request);
        if (dev < 0 || request.segments.empty())
        {
            return {StatusCode::InvalidArgument, Source::Pal};
        }
        const pal::SPISegment &segment = request.segments.front();
        if (segment.tx == nullptr || segment.rx == nullptr)
        {
            return {StatusCode::InvalidArgument, Source::Pal};
        }
        if (in_flight)
        {
            return {StatusCode::Busy, Source::Pal};
        }
        dev_ = dev;
        reg_ = static_cast<std::uint8_t>(segment.tx[0] & 0x7FU);
        rx_ = segment.rx;
        rx_size_ = segment.rx_size;
        callback_ = callback;
        in_flight = true;
        ++submit_count;
        return core::Ok;
    }

    bool is_busy() const noexcept override
    {
        return in_flight;
    }

    // 测试驱动:模拟 DMA 完成,把寄存器内容搬进 rx
    void complete(core::Status status = {}) noexcept
    {
        if (!in_flight)
        {
            return;
        }
        in_flight = false;
        if (status.is_ok() && rx_ != nullptr && dev_ >= 0)
        {
            const std::size_t lead = slaves_[dev_].lead;
            for (std::size_t i = 0U; i + lead < rx_size_; ++i)
            {
                rx_[i + lead] = regs_[dev_][static_cast<std::uint8_t>(reg_ + i)];
            }
        }
        if (callback_.is_valid())
        {
            callback_(false, status);
        }
    }

    int submit_count{0};
    bool in_flight{false};

private:
    struct Slave
    {
        pal::Pin pin{};
        std::size_t lead{0U};
    };

    [[nodiscard]] int index_of(pal::Pin pin) const noexcept
    {
        for (std::size_t i = 0U; i < slave_count; ++i)
        {
            if (slaves_[i].pin == pin)
            {
                return static_cast<int>(i);
            }
        }
        return -1;
    }

    [[nodiscard]] int index_of(const pal::SPIRequest &request) const noexcept
    {
        if (request.cs == nullptr)
        {
            return -1;
        }
        return index_of(request.cs->pin());
    }

    Slave slaves_[kMaxSlaves]{};
    std::size_t slave_count{0U};
    std::uint8_t regs_[kMaxSlaves][256]{};

    int dev_{-1};
    std::uint8_t reg_{0U};
    std::uint8_t *rx_{nullptr};
    std::size_t rx_size_{0U};
    pal::SPICompletion callback_{};
};

class FakeEXTI final : public pal::EXTIPort
{
public:
    static constexpr std::size_t kMax = 4U;

    core::Status attach(pal::Pin pin, pal::Edge, pal::PinPull,
                        pal::EXTICallback callback) noexcept override
    {
        for (auto &slot : slots_)
        {
            if (slot.attached && slot.pin == pin)
            {
                slot.callback = callback;
                return core::Ok;
            }
        }
        for (auto &slot : slots_)
        {
            if (!slot.attached)
            {
                slot = Slot{pin, callback, true};
                return core::Ok;
            }
        }
        return {core::StatusCode::Overflow, core::Source::Pal};
    }

    core::Status detach(pal::Pin pin) noexcept override
    {
        for (auto &slot : slots_)
        {
            if (slot.attached && slot.pin == pin)
            {
                slot.attached = false;
                slot.callback = pal::EXTICallback{};
                return core::Ok;
            }
        }
        return {core::StatusCode::InvalidArgument, core::Source::Pal};
    }

    [[nodiscard]] bool is_attached(pal::Pin pin) const noexcept
    {
        for (const auto &slot : slots_)
        {
            if (slot.attached && slot.pin == pin)
            {
                return true;
            }
        }
        return false;
    }

    [[nodiscard]] std::size_t attached_count() const noexcept
    {
        std::size_t count = 0U;
        for (const auto &slot : slots_)
        {
            count += slot.attached ? 1U : 0U;
        }
        return count;
    }

    // 测试驱动:模拟某个引脚的中断边沿
    void fire(pal::Pin pin, bool in_isr = true) noexcept
    {
        for (auto &slot : slots_)
        {
            if (slot.attached && slot.pin == pin)
            {
                slot.callback(in_isr);
                return;
            }
        }
    }

private:
    struct Slot
    {
        pal::Pin pin{};
        pal::EXTICallback callback{};
        bool attached{false};
    };

    Slot slots_[kMax]{};
};

// ---------- IMU 多源合并 ----------

// 一体式:一次读全,记录被读了几次,用来验证收集器每拍只读一次。
class FakeImuSource final : public device::MotionSource
{
public:
    explicit FakeImuSource(float accel_x = 0.0f, float gyro_z = 0.0f) noexcept
        : accel_x_{accel_x}, gyro_z_{gyro_z}
    {
    }

    core::Result<device::MotionSample> read(core::TimePoint now) noexcept override
    {
        ++reads;
        if (!ok)
        {
            return {core::StatusCode::PlatformError, core::Source::Device};
        }
        device::MotionSample sample{};
        sample.accel[0] = core::Mps2{accel_x_};
        sample.gyro[2] = core::Radps{gyro_z_};
        sample.timestamp = now;
        sample.fresh = device::MotionChannels::Accel | device::MotionChannels::Gyro;
        sample.is_valid = true;
        return sample;
    }

    bool is_online(core::TimePoint) const noexcept override
    {
        return ok;
    }

    int reads{0};
    bool ok{true};

private:
    float accel_x_{0.0f};
    float gyro_z_{0.0f};
};

// 分体式:只提供磁力计。
class FakeMagSource final : public device::MotionChannelSource
{
public:
    core::Result<device::TimedAxis<core::uT>> read_mag(core::TimePoint now) noexcept override
    {
        ++reads;
        if (!enabled)
        {
            return {core::StatusCode::NotReady, core::Source::Device};
        }
        device::TimedAxis<core::uT> reading{};
        reading.value[1] = core::uT{ut_y_};
        reading.timestamp = now + offset;
        return reading;
    }

    int reads{0};
    bool enabled{true};
    core::Duration offset{};    // 让磁力计时间戳比陀螺新,验证样本时间戳取陀螺

private:
    float ut_y_{21.0f};
};

// ---------- ICM45686:中断触发 DMA ----------

void test_icm45686_async()
{
    TEST_SECTION("ICM45686 async");
    using device::MotionChannels;

    // 时间点从毫秒构造;TimePoint 的 duration 构造是 explicit 的
    const auto at = [](std::int32_t milliseconds) {
        return core::TimePoint{core::ms{milliseconds}};
    };

    constexpr pal::Pin CS_PIN{0xA1U};
    constexpr pal::Pin DRDY_PIN{0xB1U};

    FakeImuSpi spi;
    spi.add_slave(CS_PIN, 1U);    // ICM 读事务前有 1 个填充字节
    std::uint8_t *regs = spi.regs_of(CS_PIN);
    CHECK(regs != nullptr);
    regs[0x72] = 0xE9U;    // WHO_AM_I
    regs[0x19] = 0x80U;    // INT1_STATUS0: RESET_DONE

    TestGPIO gpio;
    TestClock clock;
    FakeEXTI exti;

    struct Hook
    {
        int calls{0};
        bool enabled{false};
    };
    Hook hook{};
    const device::ICM45686DrdyControl drdy_control{
        [](void *context, bool enable) noexcept -> core::Status
        {
            auto *h = static_cast<Hook *>(context);
            ++h->calls;
            h->enabled = enable;
            return core::Ok;
        },
        &hook};

    device::ICM45686Config config{};
    config.cs = CS_PIN;
    config.drdy = DRDY_PIN;

    device::ICM45686 imu{spi, gpio, clock, config, &exti, drdy_control};
    CHECK(imu.init().is_ok());
    CHECK(!imu.is_async());

    CHECK(imu.start().is_ok());
    CHECK(imu.is_async());
    CHECK(exti.is_attached(DRDY_PIN));
    CHECK_EQ(hook.calls, 1);
    CHECK(hook.enabled);

    // DRDY 边沿:记录采样时刻并发起一次异步读
    clock.current = at(100);
    exti.fire(DRDY_PIN);
    CHECK_EQ(spi.submit_count, 1);
    CHECK(spi.in_flight);

    // 在途时又来 DRDY:本次数据丢弃并计数,不重复提交
    exti.fire(DRDY_PIN);
    CHECK_EQ(spi.submit_count, 1);
    CHECK_EQ(imu.dropped(), 1U);

    // 让 DMA 完成:rx 从寄存器文件里搬出来
    regs[0x00] = 0x40U;    // accel x LSB
    regs[0x01] = 0x00U;
    spi.complete(core::Ok);
    CHECK_EQ(imu.frame_count(), 1U);

    const core::Result<device::MotionSample> first = imu.read(at(105));
    CHECK(first.is_ok());
    // 时间戳取 DRDY 边沿,不是完成时刻
    CHECK_EQ(first.value().timestamp, at(100));
    CHECK(device::has(first.value().fresh, MotionChannels::Gyro));
    CHECK(device::has(first.value().fresh, MotionChannels::Accel));
    CHECK(first.value().is_valid);

    // 没有新帧:NotReady —— 不能拿同一帧反复积分
    CHECK_EQ(imu.read(at(106)).status().code, core::StatusCode::NotReady);

    // 再来一帧:可以继续读
    clock.current = at(200);
    exti.fire(DRDY_PIN);
    spi.complete(core::Ok);
    CHECK_EQ(imu.frame_count(), 2U);
    const core::Result<device::MotionSample> second = imu.read(at(205));
    CHECK(second.is_ok());
    CHECK_EQ(second.value().timestamp, at(200));

    // 传输失败:计错误,不发布新帧
    clock.current = at(300);
    exti.fire(DRDY_PIN);
    spi.complete({core::StatusCode::PlatformError, core::Source::Pal});
    CHECK_EQ(imu.error_count(), 1U);
    CHECK_EQ(imu.frame_count(), 2U);
    CHECK_EQ(imu.read(at(305)).status().code, core::StatusCode::NotReady);

    // 停止:摘中断并关掉传感器的 DRDY 输出
    CHECK(imu.stop().is_ok());
    CHECK(!imu.is_async());
    CHECK(!exti.is_attached(DRDY_PIN));
    CHECK(!hook.enabled);
    CHECK_EQ(hook.calls, 2);

    // 没接 DRDY 的板子:start() 明确返回 Unsupported,阻塞读法仍然可用
    device::ICM45686 blocking{spi, gpio, clock, config};
    CHECK(blocking.init().is_ok());
    CHECK_EQ(blocking.start().code, core::StatusCode::Unsupported);

    // 板级不给回调时,驱动自己按手册写 DRDY 寄存器
    regs[0x16] = 0x00U;
    device::ICM45686 builtin{spi, gpio, clock, config, &exti};
    CHECK(builtin.init().is_ok());
    CHECK(builtin.start().is_ok());
    CHECK_EQ(regs[0x16], 0x04U);    // INT1_CONFIG0: DRDY 使能
    CHECK_EQ(regs[0x18], 0x01U);    // INT1_CONFIG2: 高有效 + 脉冲 + 推挽
    CHECK(builtin.stop().is_ok());
    CHECK_EQ(regs[0x16], 0x00U);
}

// ---------- BMI088:双从机串行化的中断触发 DMA ----------

void test_bmi088_async()
{
    TEST_SECTION("BMI088 async");
    using device::MotionChannels;

    constexpr pal::Pin ACCEL_CS{0xA1U};
    constexpr pal::Pin GYRO_CS{0xA2U};
    constexpr pal::Pin ACCEL_DRDY{0xB1U};
    constexpr pal::Pin GYRO_DRDY{0xB2U};

    const auto at = [](std::int32_t milliseconds) {
        return core::TimePoint{core::ms{milliseconds}};
    };

    FakeImuSpi spi;
    spi.add_slave(ACCEL_CS, 2U);    // 命令 + 等待字节
    spi.add_slave(GYRO_CS, 1U);     // 只有命令字节
    std::uint8_t *accel_regs = spi.regs_of(ACCEL_CS);
    std::uint8_t *gyro_regs = spi.regs_of(GYRO_CS);
    CHECK(accel_regs != nullptr);
    CHECK(gyro_regs != nullptr);
    accel_regs[0x00] = 0x1EU;    // 加速度计 CHIP_ID
    gyro_regs[0x00] = 0x0FU;     // 陀螺仪 CHIP_ID

    TestGPIO gpio;
    TestClock clock;
    FakeEXTI exti;

    struct Hook
    {
        int accel_calls{0};
        int gyro_calls{0};
        bool accel_on{false};
        bool gyro_on{false};
    };
    Hook hook{};
    const device::BMI088DrdyControl accel_ctrl{
        [](void *context, bool enable) noexcept -> core::Status
        {
            auto *h = static_cast<Hook *>(context);
            ++h->accel_calls;
            h->accel_on = enable;
            return core::Ok;
        },
        &hook};
    const device::BMI088DrdyControl gyro_ctrl{
        [](void *context, bool enable) noexcept -> core::Status
        {
            auto *h = static_cast<Hook *>(context);
            ++h->gyro_calls;
            h->gyro_on = enable;
            return core::Ok;
        },
        &hook};

    device::BMI088Config config{};
    config.accel_cs = ACCEL_CS;
    config.gyro_cs = GYRO_CS;
    config.accel_drdy = ACCEL_DRDY;
    config.gyro_drdy = GYRO_DRDY;

    device::BMI088 imu{spi, gpio, clock, config, &exti, accel_ctrl, gyro_ctrl};
    CHECK(imu.init().is_ok());
    CHECK(!imu.is_async());

    CHECK(imu.start().is_ok());
    CHECK(imu.is_async());
    CHECK_EQ(exti.attached_count(), 2U);
    CHECK(exti.is_attached(ACCEL_DRDY));
    CHECK(exti.is_attached(GYRO_DRDY));
    CHECK_EQ(hook.accel_calls, 1);
    CHECK_EQ(hook.gyro_calls, 1);

    // 两路几乎同时到:总线一次只允许一个异步事务,先发加速度计,陀螺仪挂起
    clock.current = at(10);
    exti.fire(ACCEL_DRDY);
    CHECK_EQ(spi.submit_count, 1);
    clock.current = at(11);
    exti.fire(GYRO_DRDY);
    CHECK_EQ(spi.submit_count, 1);

    // 加速度计完成:发布本路,并立刻补发陀螺仪
    accel_regs[0x12] = 0x10U;    // accel x LSB
    accel_regs[0x13] = 0x00U;
    spi.complete(core::Ok);
    CHECK_EQ(spi.submit_count, 2);
    CHECK(spi.in_flight);

    // 陀螺仪完成
    gyro_regs[0x02] = 0x20U;     // gyro x LSB
    gyro_regs[0x03] = 0x00U;
    spi.complete(core::Ok);
    CHECK(!spi.in_flight);

    // 两路各有自己的时间戳:加速计 10,陀螺仪 11;异步模式下 is_online() 应返回 true
    CHECK(imu.is_online(at(15)));
    // BMI088 同时继承 MotionSource 与 MotionChannelSource,直接传给 MotionCollector::add 必须无二义性
    {
        device::MotionCollector collector{};
        CHECK(collector.add(imu).is_ok());
    }
    const core::Result<device::TimedAxis<core::Mps2>> accel = imu.read_accel(at(20));
    CHECK(accel.is_ok());
    CHECK_EQ(accel.value().timestamp, at(10));
    CHECK(accel.value().value[0].mps2 > 0.0f);

    const core::Result<device::TimedAxis<core::Radps>> gyro = imu.read_gyro(at(20));
    CHECK(gyro.is_ok());
    CHECK_EQ(gyro.value().timestamp, at(11));
    CHECK(gyro.value().value[0].radps > 0.0f);

    // 已消费过:不再重复给同一帧
    CHECK_EQ(imu.read_accel(at(21)).status().code, core::StatusCode::NotReady);
    CHECK_EQ(imu.read_gyro(at(21)).status().code, core::StatusCode::NotReady);
    CHECK_EQ(imu.read(at(21)).status().code, core::StatusCode::NotReady);

    // 在途时另一路连续来两次:第一次挂起,第二次覆盖挂起位,计入 dropped
    clock.current = at(30);
    exti.fire(ACCEL_DRDY);    // 立即提交
    exti.fire(GYRO_DRDY);     // 总线忙,挂起
    exti.fire(GYRO_DRDY);     // 挂起位已被占
    CHECK_EQ(imu.dropped(), 1U);
    spi.complete(core::Ok);   // 加速度计完成 → 补发陀螺仪
    CHECK(spi.in_flight);
    spi.complete(core::Ok);
    CHECK(imu.read_accel(at(31)).is_ok());
    CHECK(imu.read_gyro(at(31)).is_ok());

    // 停止:两路都摘掉并关掉 DRDY 输出
    CHECK(imu.stop().is_ok());
    CHECK(!imu.is_async());
    CHECK_EQ(exti.attached_count(), 0U);
    CHECK(!hook.accel_on);
    CHECK(!hook.gyro_on);

    // 没接 DRDY:start() 返回 Unsupported,但阻塞读单轴能返回正确时间戳并递增 frame_count
    device::BMI088 blocking{spi, gpio, clock, config};
    CHECK(blocking.init().is_ok());
    CHECK_EQ(blocking.start().code, core::StatusCode::Unsupported);
    const auto blk_accel = blocking.read_accel(at(42));
    CHECK(blk_accel.is_ok());
    CHECK_EQ(blk_accel.value().timestamp, at(42));
    const auto blk_gyro = blocking.read_gyro(at(43));
    CHECK(blk_gyro.is_ok());
    CHECK_EQ(blk_gyro.value().timestamp, at(43));
    CHECK(blocking.frame_count() >= 2U);

    // 板级不给回调时,驱动自己按手册写两片各自的 DRDY 寄存器
    accel_regs[0x53U] = 0U;
    accel_regs[0x58U] = 0U;
    gyro_regs[0x15U] = 0U;
    gyro_regs[0x18U] = 0U;
    device::BMI088 builtin{spi, gpio, clock, config, &exti};
    CHECK(builtin.init().is_ok());
    CHECK(builtin.start().is_ok());
    CHECK_EQ(accel_regs[0x53U], 0x0AU);    // INT1: 使能 + 推挽 + 高有效
    CHECK_EQ(accel_regs[0x58U], 0x04U);    // DRDY -> INT1
    CHECK_EQ(gyro_regs[0x15U], 0x80U);     // DRDY on
    CHECK_EQ(gyro_regs[0x18U], 0x01U);     // DRDY -> INT3
    CHECK(builtin.stop().is_ok());
    CHECK_EQ(accel_regs[0x53U], 0x00U);
    CHECK_EQ(gyro_regs[0x15U], 0x00U);
}

void test_motion_collector()
{    using device::MotionChannels;

    // 混合装配:一体式 + 独立磁力计
    {
        FakeImuSource imu{9.81f, 1.5f};
        FakeMagSource mag;
        device::MotionCollector collector;
        CHECK(collector.add(imu).is_ok());
        CHECK(collector.add(mag).is_ok());

        const core::TimePoint t0{core::ms{100}};
        CHECK(collector.poll(t0).is_ok());
        // 一体式源每拍只读一次,哪怕收集器问了三个通道
        CHECK_EQ(imu.reads, 1);
        CHECK_EQ(mag.reads, 1);

        const device::MotionSample &s = collector.sample();
        CHECK(s.is_valid);
        CHECK(device::has(s.fresh, MotionChannels::Accel));
        CHECK(device::has(s.fresh, MotionChannels::Gyro));
        CHECK(device::has(s.fresh, MotionChannels::Mag));
        CHECK(std::fabs(s.gyro[2].radps - 1.5f) < 1e-6f);
        CHECK(std::fabs(s.mag[1].ut - 21.0f) < 1e-6f);
        CHECK_EQ(s.timestamp, t0);

        // 磁力计掉线:超过 mag_stale 后只剩 Accel|Gyro,姿态所需的陀螺仍在
        mag.enabled = false;
        const core::TimePoint t1 = t0 + core::ms{300};
        CHECK(collector.poll(t1).is_ok());
        CHECK(imu.reads == 2);
        CHECK(!device::has(collector.sample().fresh, MotionChannels::Mag));
        CHECK(device::has(collector.sample().fresh, MotionChannels::Gyro));
        CHECK(collector.sample().is_valid);
        // 值保留,只是不再声称新鲜
        CHECK(std::fabs(collector.sample().mag[1].ut - 21.0f) < 1e-6f);
    }

    // 只有磁力计:结构可用,但没有陀螺就无法积分姿态 —— 由 fresh 表达,不是 is_valid
    {
        FakeMagSource mag;
        device::MotionCollector collector;
        CHECK(collector.add(mag).is_ok());
        const core::TimePoint t0{core::ms{100}};
        CHECK(collector.poll(t0).is_ok());
        CHECK(collector.sample().is_valid);
        CHECK(device::has(collector.sample().fresh, MotionChannels::Mag));
        CHECK(!device::has(collector.sample().fresh, MotionChannels::Gyro));
        // 陀螺缺失时时间戳退化为最新通道
        CHECK_EQ(collector.sample().timestamp, t0);
    }

    // 时间戳代表陀螺:磁力计更新时样本时间戳仍取陀螺,否则姿态状态会显得
    // 比它实际积分的数据更新,过期判断偏晚
    {
        FakeImuSource imu{9.81f, 1.5f};
        FakeMagSource mag;
        mag.offset = core::ms{20};
        device::MotionCollector collector;
        CHECK(collector.add(imu).is_ok());
        CHECK(collector.add(mag).is_ok());

        const core::TimePoint t0{core::ms{100}};
        CHECK(collector.poll(t0).is_ok());
        const device::MotionSample &s = collector.sample();
        CHECK(device::has(s.fresh, MotionChannels::Gyro));
        CHECK(device::has(s.fresh, MotionChannels::Mag));
        CHECK_EQ(s.timestamp, t0);    // 陀螺时刻,不是磁力计的 t0 + 20 ms
    }

    // 什么源都没有:NotReady,不假装有效
    {
        device::MotionCollector collector;
        CHECK_EQ(collector.poll(core::TimePoint{core::ms{100}}).code,
                 core::StatusCode::NotReady);
        CHECK(!collector.sample().is_valid);
        CHECK_EQ(collector.sample().fresh, MotionChannels::None);
    }

    // 一体式源读失败:本拍没有新数据,返回 NotReady
    {
        FakeImuSource imu;
        imu.ok = false;
        device::MotionCollector collector;
        CHECK(collector.add(imu).is_ok());
        CHECK_EQ(collector.poll(core::TimePoint{core::ms{100}}).code,
                 core::StatusCode::NotReady);
        CHECK(!collector.sample().is_valid);
    }

    // 槽位用尽
    {
        FakeImuSource a;
        FakeImuSource b;
        FakeImuSource c;
        FakeImuSource d;
        FakeImuSource e;
        device::MotionCollector collector;
        CHECK(collector.add(a).is_ok());
        CHECK(collector.add(b).is_ok());
        CHECK(collector.add(c).is_ok());
        CHECK(collector.add(d).is_ok());
        CHECK_EQ(collector.add(e).status().code, core::StatusCode::Overflow);
    }
}
}    // namespace

void test_dji_torque()
{
    device::DJIMotorConfig config{};
    config.type = device::M3508P19;
    config.device_id = 1U;
    device::DJIMotor motor{config};
    motor.enable();

    // 力矩常数 0.3 Nm/A
    CHECK(motor.set_torque(core::Nm{0.3f}));
    CHECK(std::fabs(motor.target_current_a() - 1.0f) < 1e-5f);

    // 超过电流上限时钳位
    CHECK(motor.set_torque(core::Nm{30.0f}));
    CHECK(std::fabs(motor.target_current_a() - 20.0f) < 1e-5f);

    // 转子 1 rad 处。P19 减速比,输出轴约 0.0521 rad
    pal::CANFrame frame{};
    frame.id = {0x201U, false};
    frame.size = 7U;
    const auto raw = static_cast<std::uint16_t>(1.0f * 8192.0f / 6.2831853f);
    frame.data[0] = static_cast<std::uint8_t>(raw >> 8U);
    frame.data[1] = static_cast<std::uint8_t>(raw & 0xFFU);
    frame.data[6] = 40U;
    CHECK(motor.feed(frame, core::TimePoint{}));
    CHECK(std::fabs(motor.position_multi_turn().rad - 1.0f) < 5e-3f);

    // 软件 PD:Kp 为正,目标在当前位置之前 → 反向力矩,之后 → 正向力矩
    motor.set_mit(core::Rad{0.0f}, core::Radps{0.0f}, core::Nm{0.0f}, 1.0f, 0.0f);
    CHECK(motor.target_current_a() < 0.0f);
    motor.set_mit(core::Rad{2.0f}, core::Radps{0.0f}, core::Nm{0.0f}, 1.0f, 0.0f);
    CHECK(motor.target_current_a() > 0.0f);

    // 灵足电机(EL05 与 RS 系列)力矩都在 ID 的 bit23~8,只是量程不同
    TestCAN can;
    device::RoboStrideMotor el05{can, {}};
    CHECK(el05.set_torque(core::Nm{1.0f}));
}

void test_robostride_layout()
{
    TestCAN can;
    device::RoboStrideMotor joint{can, device::RoboStrideMotorConfig{}};
    CHECK(joint.enable().is_ok());

    // EL05:力矩在 ID 的 bit23~8。2 Nm → (2+6)/12*65535 = 43690
    CHECK(joint.set_torque(core::Nm{2.0f}));
    CHECK(joint.send().is_ok());
    CHECK(can.has_last);
    CHECK(can.last.id.is_extended);
    const std::uint32_t id = can.last.id.value;
    CHECK_EQ(id >> 24U, 0x01U);
    CHECK_EQ((id >> 8U) & 0xFFFFU, 43690U);
    CHECK_EQ(id & 0xFFU, 0x7FU);

    // 位置 0 rad 应在 0~65535 的中点
    const int position_raw = int(can.last.data[0]) * 256 + int(can.last.data[1]);
    CHECK(position_raw >= 32767 && position_raw <= 32769);

    // RS00 量程不同:14 Nm 与 33 rad/s。7 Nm → (7+14)/28*65535 = 49151
    device::RoboStrideMotorConfig rs00{};
    rs00.type = device::RS00;
    device::RoboStrideMotor rs{can, rs00};
    CHECK(rs.enable().is_ok());
    CHECK(rs.set_torque(core::Nm{7.0f}));
    CHECK(rs.send().is_ok());
    CHECK_EQ((can.last.id.value >> 8U) & 0xFFFFU, 49151U);

    // 反馈:电机 ID 0x7F,主机 ID 0xFD,位置中点,力矩 0
    pal::CANFrame feedback{};
    feedback.id = {0x02U << 24U | 0x7FU << 8U | 0xFDU, true};
    feedback.size = 8U;
    feedback.data[0] = 0x80U;
    feedback.data[1] = 0x00U;
    feedback.data[4] = 0x80U;
    feedback.data[5] = 0x00U;
    feedback.data[6] = 0x01U;    // 0x0100 = 256 → 25.6 °C
    feedback.data[7] = 0x00U;
    CHECK(joint.feed(feedback, core::TimePoint{}));
    CHECK(std::fabs(joint.feedback().position_rad) < 1e-3f);
    CHECK(std::fabs(joint.feedback().torque_nm) < 1e-3f);
    CHECK(std::fabs(joint.feedback().temperature_c - 25.6f) < 1e-3f);
}

// 使能契约:未使能时 send() 不发控制帧也不补发使能;disable() 清零全部目标,
// 之后 send() 不会把电机重新拉起来。四个电机驱动都按这条契约实现。
void test_motor_enable_contract()
{
    const core::TimePoint now{};

    {
        TestCAN can;
        device::RoboStrideMotor motor{can, device::RoboStrideMotorConfig{}};
        CHECK(!motor.is_enabled());
        CHECK_EQ(motor.send().code, core::StatusCode::NotReady);
        CHECK_EQ(can.send_count, 0U);

        CHECK(motor.enable().is_ok());
        motor.set_mit(core::Rad{1.0f}, core::Radps{2.0f}, core::Nm{3.0f}, 4.0f, 5.0f);
        CHECK(motor.send().is_ok());
        CHECK_EQ(can.send_count, 2U);

        CHECK(motor.disable().is_ok());
        CHECK(!motor.is_enabled());
        CHECK_EQ(motor.send().code, core::StatusCode::NotReady);
        CHECK_EQ(can.send_count, 3U);    // 只有 disable 那一帧

        // 目标已清零:重新使能后发出去的是零目标
        CHECK(motor.enable().is_ok());
        CHECK(motor.send().is_ok());
        CHECK_EQ((can.last.id.value >> 8U) & 0xFFFFU, 32768U);    // 零力矩 = 量程中点
        CHECK_EQ(static_cast<unsigned>(can.last.data[0]), 0x80U);    // 零位置 = 量程中点
        CHECK_EQ(static_cast<unsigned>(can.last.data[1]), 0x00U);
        CHECK_EQ(static_cast<unsigned>(can.last.data[2]), 0x80U);    // 零速度 = 量程中点
        CHECK_EQ(static_cast<unsigned>(can.last.data[3]), 0x00U);
        CHECK_EQ(static_cast<unsigned>(can.last.data[4]), 0x00U);    // Kp = 0
        CHECK_EQ(static_cast<unsigned>(can.last.data[5]), 0x00U);
        CHECK_EQ(static_cast<unsigned>(can.last.data[6]), 0x00U);    // Kd = 0
        CHECK_EQ(static_cast<unsigned>(can.last.data[7]), 0x00U);
    }

    {
        TestCAN can;
        device::DaMiaoMotorConfig config{};
        config.device_id = 0x01U;
        config.master_id = 0x11U;
        device::DaMiaoMotor motor{can, config};

        CHECK(!motor.is_enabled());
        CHECK_EQ(motor.send(now).code, core::StatusCode::NotReady);
        CHECK_EQ(can.send_count, 0U);

        CHECK(motor.enable().is_ok());
        CHECK(motor.is_enabled());
        CHECK_EQ(can.send_count, 1U);

        // 还没有反馈:send 只补发使能,不发 MIT
        CHECK(motor.send(now).is_ok());
        CHECK_EQ(can.send_count, 2U);
        CHECK_EQ(static_cast<unsigned>(can.last.data[7]), 0xFCU);

        pal::CANFrame feedback{};
        feedback.id = {0x11U, false};
        feedback.size = 8U;
        // 低 4 位为电机 ID (0x01),不同 ID 的反馈帧必须拒绝
        feedback.data[0] = 0x02U;
        CHECK(!motor.feed(feedback, now));

        feedback.data[0] = 0x01U;
        CHECK(motor.feed(feedback, now));
        CHECK_EQ(static_cast<unsigned>(motor.feedback().state), 0U);
        CHECK_EQ(static_cast<unsigned>(motor.feedback().fault), 0U);

        // 高 4 位是状态字:1 表示使能,不是故障
        feedback.data[0] = 0x11U;
        CHECK(motor.feed(feedback, now));
        CHECK_EQ(static_cast<unsigned>(motor.feedback().state), 1U);
        CHECK_EQ(static_cast<unsigned>(motor.feedback().fault), 0U);

        // 8 起才是真故障(超压)
        feedback.data[0] = 0x81U;
        CHECK(motor.feed(feedback, now));
        CHECK_EQ(static_cast<unsigned>(motor.feedback().state), 0U);
        CHECK_EQ(static_cast<unsigned>(motor.feedback().fault), 8U);

        // master_id == 0 是达妙默认合法配置
        {
            device::DaMiaoMotorConfig cfg0{};
            cfg0.device_id = 1U;
            cfg0.master_id = 0U;
            device::DaMiaoMotor motor0{can, cfg0};
            pal::CANFrame fb0{};
            fb0.id = {0U, false};
            fb0.size = 8U;
            fb0.data[0] = 0x11U;
            CHECK(motor0.feed(fb0, now));
        }

        motor.set_mit(core::Rad{0.0f}, core::Radps{0.0f}, core::Nm{1.0f}, 0.0f, 0.0f);
        CHECK(motor.send(now).is_ok());
        CHECK_EQ(can.send_count, 3U);

        CHECK(motor.disable().is_ok());
        CHECK(!motor.is_enabled());
        CHECK_EQ(motor.send(now).code, core::StatusCode::NotReady);
        CHECK_EQ(can.send_count, 4U);    // 只有 disable 那一帧

        // disable() 清零全部目标:重新使能后发出去的是零目标
        CHECK(motor.enable().is_ok());
        CHECK(motor.send(now).is_ok());
        CHECK_EQ(can.send_count, 6U);
        CHECK_EQ(static_cast<unsigned>(can.last.data[0]), 0x80U);    // 零位置 = 16 位量程中点
        CHECK_EQ(static_cast<unsigned>(can.last.data[1]), 0x00U);
        CHECK_EQ(static_cast<unsigned>(can.last.data[2]), 0x80U);    // 零速度 = 12 位中点高 8 位
        CHECK_EQ(static_cast<unsigned>(can.last.data[3]), 0x00U);    // 速度低 4 位与 Kp 高 4 位
        CHECK_EQ(static_cast<unsigned>(can.last.data[4]), 0x00U);    // Kp = 0
        CHECK_EQ(static_cast<unsigned>(can.last.data[5]), 0x00U);    // Kd 高 8 位
        CHECK_EQ(static_cast<unsigned>(can.last.data[6]), 0x08U);    // Kd 低 4 位与零力矩高 4 位
        CHECK_EQ(static_cast<unsigned>(can.last.data[7]), 0x00U);
    }

    {
        // 量程非正时不能量化:send() 返回 InvalidArgument 且不发帧
        TestCAN can;
        device::RoboStrideMotorConfig bad{};
        bad.type = device::RoboStrideMotorType{0.0f, 0.0f, 0.0f, 0.0f};
        device::RoboStrideMotor motor{can, bad};
        CHECK(motor.enable().is_ok());
        motor.set_mit(core::Rad{1.0f}, core::Radps{2.0f}, core::Nm{3.0f}, 4.0f, 5.0f);
        CHECK_EQ(motor.send().code, core::StatusCode::InvalidArgument);
        CHECK_EQ(can.send_count, 1U);    // 只有 enable 那一帧
    }
}

std::uint32_t unitree_crc32(const std::uint8_t *data, std::size_t length)
{
    std::uint32_t crc = 0xFFFFFFFFU;
    for (std::size_t index = 0U; index < length; ++index)
    {
        crc ^= static_cast<std::uint32_t>(data[index]) << 24U;
        for (unsigned bit = 0U; bit < 8U; ++bit)
        {
            crc = (crc & 0x80000000U) != 0U ? (crc << 1U) ^ 0x04C11DB7U : (crc << 1U);
        }
    }
    return crc;
}

void test_unitree_protection()
{
    TestUART uart;
    // 26 字节应答:帧头 FC EE,字节 2 的 bit7 置位表示 1 s 保护已触发,模式 0
    std::array<std::uint8_t, 26> frame{};
    frame[0] = 0xFCU;
    frame[1] = 0xEEU;
    frame[2] = 0x80U;
    const std::uint32_t crc = unitree_crc32(&frame[2], 20U);
    frame[22] = static_cast<std::uint8_t>(crc & 0xFFU);
    frame[23] = static_cast<std::uint8_t>((crc >> 8U) & 0xFFU);
    frame[24] = static_cast<std::uint8_t>((crc >> 16U) & 0xFFU);
    frame[25] = static_cast<std::uint8_t>((crc >> 24U) & 0xFFU);
    std::copy(frame.begin(), frame.end(), uart.data.begin());
    uart.length = frame.size();

    device::UnitreeServo servo{uart, {}};
    CHECK(servo.poll(core::TimePoint{}));
    CHECK(servo.feedback().is_protect_triggered);
    CHECK_EQ(static_cast<unsigned>(servo.feedback().mode), 0U);

    // 使能后第一次发送:先 status = 0 解锁,再发正常帧
    servo.enable();
    servo.set_mit(core::Rad{0.0f}, core::Radps{0.0f}, core::Nm{0.0f}, 0.0f, 0.0f);
    CHECK(servo.send().is_ok());
    CHECK_EQ(static_cast<unsigned>(uart.tx_count), 2U);
    CHECK_EQ(static_cast<unsigned>(uart.tx_size[0]), 20U);
    CHECK_EQ(static_cast<unsigned>(uart.tx[0][2]), 0x80U);
    CHECK_EQ(static_cast<unsigned>(uart.tx[1][2]), 0x90U);

    // 标志已清除,下一拍只发一帧
    CHECK(servo.send().is_ok());
    CHECK_EQ(static_cast<unsigned>(uart.tx_count), 3U);
    CHECK_EQ(static_cast<unsigned>(uart.tx[2][2]), 0x90U);

    // 无符号 kp/kd 编码: kp=0.04 (0.04*1280000 = 51200 > 32767),
    // kd=0.0004 (0.0004*128000000 = 51200 > 32767), 满量程高半区不符号翻转
    uart.tx_count = 0U;
    servo.set_mit(core::Rad{0.0f}, core::Radps{0.0f}, core::Nm{0.0f}, 0.04f, 0.0004f);
    CHECK(servo.send().is_ok());
    const std::uint16_t raw_kp = static_cast<std::uint16_t>(
        static_cast<std::uint16_t>(uart.tx[0][12]) |
        (static_cast<std::uint16_t>(uart.tx[0][13]) << 8U));
    const std::uint16_t raw_kd = static_cast<std::uint16_t>(
        static_cast<std::uint16_t>(uart.tx[0][14]) |
        (static_cast<std::uint16_t>(uart.tx[0][15]) << 8U));
    CHECK_EQ(raw_kp, 51200U);
    CHECK_EQ(raw_kd, 51200U);

    // disable() 后再调 set_mit() 不得暗中重新置起使能状态
    servo.disable();
    servo.set_mit(core::Rad{1.0f}, core::Radps{0.0f}, core::Nm{0.0f}, 0.01f, 0.0001f);
    CHECK(servo.send().is_ok());
    CHECK_EQ(static_cast<unsigned>(uart.tx[1][2]), 0x80U);

    // 总线上先出现其他电机的应答帧再出现本电机帧:poll() 跳过非本机帧并解析本机帧
    uart.position_reset();
    std::array<std::uint8_t, 26> other_frame = frame;
    other_frame[2] = 0x05U;    // 其他电机 ID = 5
    const std::uint32_t other_crc = unitree_crc32(&other_frame[2], 20U);
    other_frame[22] = static_cast<std::uint8_t>(other_crc & 0xFFU);
    other_frame[23] = static_cast<std::uint8_t>((other_crc >> 8U) & 0xFFU);
    other_frame[24] = static_cast<std::uint8_t>((other_crc >> 16U) & 0xFFU);
    other_frame[25] = static_cast<std::uint8_t>((other_crc >> 24U) & 0xFFU);
    std::copy(other_frame.begin(), other_frame.end(), uart.data.begin());
    std::copy(frame.begin(), frame.end(), uart.data.begin() + 26);
    uart.length = 52U;
    CHECK(servo.poll(core::TimePoint{}));
    CHECK(servo.feedback().is_protect_triggered);
}

void test_hkust_power_board()
{
    TestCAN can;
    device::HKUSTPowerBoard board{can};

    // 初始状态未收到帧，不在线
    CHECK(!board.state().is_valid);
    CHECK(!board.is_online(core::TimePoint{core::ms{10}}));
    CHECK_EQ(board.frame_count(), 0U);
    CHECK_EQ(board.tx_id(), 0x061U);
    CHECK_EQ(board.rx_id_legacy(), 0x051U);
    CHECK_EQ(board.rx_id_new(), 0x052U);

    // 1. 下发控制帧 (0x061) 字节与位域排布校验
    device::HKUSTPowerBoardCommand cmd{};
    cmd.enable_dcdc = true;
    cmd.system_restart = true;
    cmd.clear_error = true;
    cmd.enable_active_charging_limit = true;
    cmd.use_new_feedback = true;
    cmd.referee_power_limit_w = 120U;
    cmd.referee_energy_buffer_j = 57U;
    cmd.active_charging_limit_ratio = 200U;
    CHECK(board.send(cmd).is_ok());
    CHECK(can.has_last);
    CHECK_EQ(can.last.id.value, 0x061U);
    CHECK(!can.last.id.is_extended);
    CHECK_EQ(static_cast<unsigned>(can.last.size), 8U);
    // bit0=1 | bit1=1 | bit5=1 | bit6=1 | bit7=1 -> 0xE3
    CHECK_EQ(static_cast<unsigned>(can.last.data[0]), 0xE3U);
    CHECK_EQ(core::decode_u16_le(&can.last.data[1]), 120U);
    CHECK_EQ(core::decode_u16_le(&can.last.data[3]), 57U);
    CHECK_EQ(static_cast<unsigned>(can.last.data[5]), 200U);
    CHECK_EQ(static_cast<unsigned>(can.last.data[6]), 0U);
    CHECK_EQ(static_cast<unsigned>(can.last.data[7]), 0U);

    // 非法 tx_id 返回 InvalidArgument
    device::HKUSTPowerBoardConfig bad_cfg{};
    bad_cfg.tx_id = 0x800U;
    device::HKUSTPowerBoard bad_board{can, bad_cfg};
    CHECK_EQ(static_cast<unsigned>(bad_board.send(cmd).code),
             static_cast<unsigned>(core::StatusCode::InvalidArgument));

    // 2. 0x052 新格式反馈解析: 显式位域 + 正/负功率 + 能量比例(满量程 250)
    pal::CANFrame new_frame{};
    new_frame.id = {0x052U, false};
    new_frame.size = 8U;
    // bit7(output=1) | bit6(new=1) | bits5..4(Charging=2) | bits3..2(CapCurrentLimit=3) | bits1..0(ManualRecover=2)
    new_frame.data[0] = 0xEEU;
    // chassisPower = 123.5 W -> 123.5 * 64 + 16384 = 24288
    core::encode_u16_le(&new_frame.data[1], 24288U);
    // refereePower = -12.25 W -> -12.25 * 64 + 16384 = 15600
    core::encode_u16_le(&new_frame.data[3], 15600U);
    core::encode_u16_le(&new_frame.data[5], 240U);
    new_frame.data[7] = 125U;    // 125 / 250 = 0.5f

    const core::TimePoint t1{core::ms{100}};
    CHECK(board.feed(new_frame, t1));
    const device::HKUSTPowerBoardState st1 = board.state();
    CHECK(st1.is_valid);
    CHECK(st1.is_output_enabled);
    CHECK(st1.is_new_feedback);
    CHECK(st1.has_referee_power);
    CHECK_EQ(static_cast<unsigned>(st1.wpt_status),
             static_cast<unsigned>(device::PowerBoardWPTStatus::Charging));
    CHECK_EQ(static_cast<unsigned>(st1.limit_factor),
             static_cast<unsigned>(device::PowerBoardLimitFactor::CapCurrentLimit));
    CHECK_EQ(static_cast<unsigned>(st1.error_level),
             static_cast<unsigned>(device::PowerBoardErrorLevel::ManualRecover));
    CHECK(std::fabs(st1.chassis_power_w - 123.5f) < 1.0e-4f);
    CHECK(std::fabs(st1.referee_power_w - (-12.25f)) < 1.0e-4f);
    CHECK_EQ(st1.chassis_power_limit_w, 240U);
    CHECK_EQ(static_cast<unsigned>(st1.cap_energy_raw), 125U);
    CHECK(std::fabs(st1.cap_energy_ratio - 0.5f) < 1.0e-5f);
    CHECK(board.is_online(core::TimePoint{core::ms{150}}));
    CHECK(!board.is_online(core::TimePoint{core::ms{250}}));
    CHECK_EQ(board.frame_count(), 1U);

    // capEnergy 略高于 250 时限幅到 1.0f
    new_frame.data[7] = 254U;
    CHECK(board.feed(new_frame, core::TimePoint{core::ms{160}}));
    CHECK_EQ(static_cast<unsigned>(board.state().cap_energy_raw), 254U);
    CHECK(std::fabs(board.state().cap_energy_ratio - 1.0f) < 1.0e-6f);

    // 3. 0x051 旧格式反馈解析: 未对齐 float + 无裁判系统功率
    pal::CANFrame legacy_frame{};
    legacy_frame.id = {0x051U, false};
    legacy_frame.size = 8U;
    legacy_frame.data[0] = 0x95U;    // output=1, new=0, wpt=Off(1), limit=CapVoltageMax(1), error=AutoRecover(1)
    core::encode_u32_le(&legacy_frame.data[1], std::bit_cast<std::uint32_t>(85.25f));
    core::encode_u16_le(&legacy_frame.data[5], 180U);
    legacy_frame.data[7] = 250U;
    CHECK(board.feed(legacy_frame, core::TimePoint{core::ms{170}}));
    const device::HKUSTPowerBoardState st2 = board.state();
    CHECK(st2.is_output_enabled);
    CHECK(!st2.is_new_feedback);
    CHECK(!st2.has_referee_power);
    CHECK_EQ(static_cast<unsigned>(st2.wpt_status),
             static_cast<unsigned>(device::PowerBoardWPTStatus::Off));
    CHECK_EQ(static_cast<unsigned>(st2.limit_factor),
             static_cast<unsigned>(device::PowerBoardLimitFactor::CapVoltageMax));
    CHECK_EQ(static_cast<unsigned>(st2.error_level),
             static_cast<unsigned>(device::PowerBoardErrorLevel::AutoRecover));
    CHECK(std::fabs(st2.chassis_power_w - 85.25f) < 1.0e-5f);
    CHECK(std::fabs(st2.referee_power_w) < 1.0e-6f);
    CHECK_EQ(st2.chassis_power_limit_w, 180U);
    CHECK(std::fabs(st2.cap_energy_ratio - 1.0f) < 1.0e-6f);

    // 旧帧 float 为 NaN 时拒绝更新并保留上一帧有效值
    pal::CANFrame nan_frame = legacy_frame;
    core::encode_u32_le(&nan_frame.data[1], 0x7FC00000U);
    CHECK(!board.feed(nan_frame, core::TimePoint{core::ms{180}}));
    CHECK(std::fabs(board.state().chassis_power_w - 85.25f) < 1.0e-5f);

    // 4. 非法帧拒绝: 扩展帧、错误 ID、短帧
    pal::CANFrame bad_frame = new_frame;
    bad_frame.id.is_extended = true;
    CHECK(!board.feed(bad_frame, core::TimePoint{core::ms{190}}));
    bad_frame.id = {0x053U, false};
    CHECK(!board.feed(bad_frame, core::TimePoint{core::ms{190}}));
    bad_frame.id = {0x052U, false};
    bad_frame.size = 7U;
    CHECK(!board.feed(bad_frame, core::TimePoint{core::ms{190}}));

    // 5. CANRouter 直接绑定设备 feed 回调
    core::TimePoint router_now{core::ms{210}};
    device::CANRouter router{
        core::Callback<core::TimePoint() noexcept>{
            []() noexcept { return core::TimePoint{core::ms{210}}; }}};
    CHECK(router.add({board.rx_id_new(), false}, board).is_ok());
    core::encode_u16_le(&new_frame.data[1], 16384U);    // 0.0 W
    CHECK(router.dispatch(new_frame));
    CHECK(std::fabs(board.state().chassis_power_w) < 1.0e-6f);
    CHECK(board.state().timestamp == router_now);
}

class TestDisplayClock final : public pal::Clock
{
public:
    bool is_ready() const noexcept override
    {
        return true;
    }
    core::TimePoint now() noexcept override
    {
        return current;
    }
    void delay(core::Duration duration) noexcept override
    {
        current += duration;
    }
    core::TimePoint current{};
};

class TestDisplayGPIO final : public pal::GPIO
{
public:
    core::Status set_input(pal::Pin, pal::PinPull) noexcept override
    {
        return core::Ok;
    }
    core::Status set_output(pal::Pin pin, pal::PinOutputType, bool initial_high,
                            pal::PinSpeed) noexcept override
    {
        write(pin, initial_high);
        return core::Ok;
    }
    void write(pal::Pin pin, bool high) noexcept override
    {
        if (pin.raw < states.size())
        {
            states[pin.raw] = high;
        }
        if (event_count < events.size())
        {
            events[event_count++] = Event{pin.raw, high};
        }
    }
    core::Result<bool> read(pal::Pin pin) const noexcept override
    {
        if (pin.raw < states.size())
        {
            return states[pin.raw];
        }
        return {core::StatusCode::InvalidArgument, core::Source::Pal};
    }

    struct Event
    {
        std::uint16_t pin{0xFFFFU};
        bool high{false};
    };

    std::array<bool, 16> states{};
    std::array<Event, 128> events{};
    std::size_t event_count{0U};
};

class TestI2C final : public pal::I2CPort
{
public:
    struct Transfer
    {
        std::uint8_t address{0U};
        bool is_async{false};
        std::array<std::uint8_t, 130> bytes{};
        std::size_t size{0U};
    };

    core::Status write(std::uint8_t address, const std::uint8_t *data,
                       std::size_t size, core::Duration) noexcept override
    {
        if (next_sync_status != core::Ok)
        {
            const core::Status err = next_sync_status;
            next_sync_status = core::Ok;
            return err;
        }
        record(address, false, data, size);
        return core::Ok;
    }
    core::Status read(std::uint8_t, std::uint8_t *, std::size_t, core::Duration) noexcept override
    {
        return {core::StatusCode::Unsupported, core::Source::Pal};
    }
    core::Status write_read(std::uint8_t, const std::uint8_t *, std::size_t,
                            std::uint8_t *, std::size_t, core::Duration) noexcept override
    {
        return {core::StatusCode::Unsupported, core::Source::Pal};
    }
    core::Status recover() noexcept override
    {
        return core::Ok;
    }
    core::Status submit(const pal::I2CRequest &request,
                        pal::I2CCompletion callback) noexcept override
    {
        if (!support_async)
        {
            return {core::StatusCode::Unsupported, core::Source::Pal};
        }
        if (busy)
        {
            return {core::StatusCode::Busy, core::Source::Pal};
        }
        if (request.tx == nullptr || request.tx_size == 0U)
        {
            return {core::StatusCode::InvalidArgument, core::Source::Pal};
        }
        busy = true;
        pending_req = request;
        pending_cb = callback;
        return core::Ok;
    }

    bool complete_one(bool in_isr = true, core::Status status = core::Ok) noexcept
    {
        if (!busy)
        {
            return false;
        }
        if (status.is_ok())
        {
            record(pending_req.address, true, pending_req.tx, pending_req.tx_size);
        }
        const pal::I2CCompletion cb = pending_cb;
        pending_req = {};
        pending_cb = {};
        busy = false;
        if (cb.is_valid())
        {
            cb(in_isr, status);
        }
        return true;
    }

    std::array<Transfer, 64> transfers{};
    std::size_t transfer_count{0U};
    bool support_async{true};
    bool busy{false};
    core::Status next_sync_status{core::Ok};
    pal::I2CRequest pending_req{};
    pal::I2CCompletion pending_cb{};

private:
    void record(std::uint8_t address, bool is_async,
                const std::uint8_t *data, std::size_t size) noexcept
    {
        if (transfer_count >= transfers.size())
        {
            return;
        }
        Transfer &entry = transfers[transfer_count++];
        entry.address = address;
        entry.is_async = is_async;
        entry.size = std::min(size, entry.bytes.size());
        std::copy_n(data, entry.size, entry.bytes.begin());
    }
};

class TestDisplaySPI final : public pal::SPIPort
{
public:
    struct Transfer
    {
        bool dc_high{false};
        bool had_cs{false};
        bool is_async{false};
        std::array<std::uint8_t, 128> bytes{};
        std::size_t size{0U};
    };

    explicit TestDisplaySPI(const TestDisplayGPIO &gpio, pal::Pin dc_pin) noexcept
        : gpio_{gpio}, dc_pin_{dc_pin}
    {
    }

    core::Status transfer(const pal::SPIRequest &request, core::Duration) noexcept override
    {
        if (request.segments.empty())
        {
            return {core::StatusCode::InvalidArgument, core::Source::Pal};
        }
        const pal::SPISegment &seg = request.segments.front();
        record(false, request.cs != nullptr, seg.tx, seg.tx_size);
        return core::Ok;
    }

    core::Status submit(const pal::SPIRequest &request,
                        pal::SPICompletion callback) noexcept override
    {
        if (busy || request.segments.empty())
        {
            return {core::StatusCode::Busy, core::Source::Pal};
        }
        busy = true;
        pending_seg = request.segments.front();
        pending_had_cs = request.cs != nullptr;
        pending_dc_high = gpio_.read(dc_pin_).value();
        pending_cb = callback;
        return core::Ok;
    }

    bool complete_one(bool in_isr = true, core::Status status = core::Ok) noexcept
    {
        if (!busy)
        {
            return false;
        }
        if (status.is_ok())
        {
            record_with_dc(pending_dc_high, true, pending_had_cs,
                           pending_seg.tx, pending_seg.tx_size);
        }
        const pal::SPICompletion cb = pending_cb;
        pending_seg = {};
        pending_cb = {};
        busy = false;
        if (cb.is_valid())
        {
            cb(in_isr, status);
        }
        return true;
    }

    std::array<Transfer, 64> transfers{};
    std::size_t transfer_count{0U};
    bool busy{false};

private:
    void record(bool is_async, bool had_cs, const std::uint8_t *data, std::size_t size) noexcept
    {
        record_with_dc(gpio_.read(dc_pin_).value(), is_async, had_cs, data, size);
    }

    void record_with_dc(bool dc_high, bool is_async, bool had_cs,
                        const std::uint8_t *data, std::size_t size) noexcept
    {
        if (transfer_count >= transfers.size())
        {
            return;
        }
        Transfer &entry = transfers[transfer_count++];
        entry.dc_high = dc_high;
        entry.had_cs = had_cs;
        entry.is_async = is_async;
        entry.size = std::min(size, entry.bytes.size());
        std::copy_n(data, entry.size, entry.bytes.begin());
    }

    const TestDisplayGPIO &gpio_;
    pal::Pin dc_pin_;
    pal::SPISegment pending_seg{};
    bool pending_had_cs{false};
    bool pending_dc_high{false};
    pal::SPICompletion pending_cb{};
};

void test_mono_oled()
{
    // 1. SSD1306 128x64 I2C 初始化与控制命令
    {
        TestI2C i2c;
        device::MonoOLEDI2C oled{i2c, {device::MONO_OLED_SSD1306_128X64, 0x3CU, pal::NO_PIN}};

        CHECK(!oled.is_initialized());
        CHECK_EQ(static_cast<unsigned>(oled.flush().code),
                 static_cast<unsigned>(core::StatusCode::NotInitialized));
        CHECK(oled.init().is_ok());
        CHECK(oled.is_initialized());
        CHECK_EQ(static_cast<unsigned>(oled.width()), 128U);
        CHECK_EQ(static_cast<unsigned>(oled.height()), 64U);
        CHECK_EQ(static_cast<unsigned>(oled.page_count()), 8U);
        CHECK_EQ(static_cast<unsigned>(oled.dirty_mask()), 0U);

        // 1 次初始化命令序列 + 8 页(页地址命令 + 128 字节页数据) = 17 次 I2C 写
        CHECK_EQ(i2c.transfer_count, 17U);
        CHECK_EQ(static_cast<unsigned>(i2c.transfers[0].address), 0x3CU);
        CHECK_EQ(static_cast<unsigned>(i2c.transfers[0].bytes[0]), 0x00U);    // 命令流前缀
        CHECK_EQ(static_cast<unsigned>(i2c.transfers[0].bytes[1]), 0xAEU);
        // 检查电荷泵 0x8D 0x14、页寻址 0x20 0x02、开启 0xAF
        CHECK_EQ(static_cast<unsigned>(i2c.transfers[0].bytes[9]), 0x8DU);
        CHECK_EQ(static_cast<unsigned>(i2c.transfers[0].bytes[10]), 0x14U);
        CHECK_EQ(static_cast<unsigned>(i2c.transfers[0].bytes[11]), 0x20U);
        CHECK_EQ(static_cast<unsigned>(i2c.transfers[0].bytes[12]), 0x02U);
        CHECK_EQ(static_cast<unsigned>(i2c.transfers[0].bytes[25]), 0xAFU);

        // 第一页清屏传输: 页地址 [0x00, 0xB0, 0x00, 0x10], 页数据 [0x40, 0x00...]
        CHECK_EQ(static_cast<unsigned>(i2c.transfers[1].bytes[1]), 0xB0U);
        CHECK_EQ(static_cast<unsigned>(i2c.transfers[1].bytes[2]), 0x00U);
        CHECK_EQ(static_cast<unsigned>(i2c.transfers[1].bytes[3]), 0x10U);
        CHECK_EQ(static_cast<unsigned>(i2c.transfers[2].size), 129U);
        CHECK_EQ(static_cast<unsigned>(i2c.transfers[2].bytes[0]), 0x40U);

        // 显示控制命令: 息屏 / 对比度 / 反色
        i2c.transfer_count = 0U;
        CHECK(oled.display_on(false).is_ok());
        CHECK(oled.set_contrast(0x7FU).is_ok());
        CHECK(oled.set_inverted(true).is_ok());
        CHECK_EQ(i2c.transfer_count, 3U);
        CHECK_EQ(static_cast<unsigned>(i2c.transfers[0].bytes[1]), 0xAEU);
        CHECK_EQ(static_cast<unsigned>(i2c.transfers[1].bytes[1]), 0x81U);
        CHECK_EQ(static_cast<unsigned>(i2c.transfers[1].bytes[2]), 0x7FU);
        CHECK_EQ(static_cast<unsigned>(i2c.transfers[2].bytes[1]), 0xA7U);

        // 局部脏页刷新: 仅修改 page 0 和 page 3
        i2c.transfer_count = 0U;
        oled.set_pixel(10, 2, true);     // page 0
        oled.set_pixel(20, 27, true);    // page 3
        CHECK_EQ(static_cast<unsigned>(oled.dirty_mask()), 0x09U);
        CHECK(oled.flush().is_ok());
        CHECK_EQ(static_cast<unsigned>(oled.dirty_mask()), 0U);
        CHECK_EQ(i2c.transfer_count, 4U);    // 2 页 * (页地址 + 页数据)
        CHECK_EQ(static_cast<unsigned>(i2c.transfers[0].bytes[1]), 0xB0U);
        CHECK_EQ(static_cast<unsigned>(i2c.transfers[1].bytes[1 + 10]), 0x04U);
        CHECK_EQ(static_cast<unsigned>(i2c.transfers[2].bytes[1]), 0xB3U);
        CHECK_EQ(static_cast<unsigned>(i2c.transfers[3].bytes[1 + 20]), 0x08U);
    }

    // 2. SH1106 128x64 预设: DC-DC 初始化与列偏移 2
    {
        TestI2C i2c;
        device::MonoOLEDI2C oled{i2c, {device::MONO_OLED_SH1106_128X64, 0x3DU, pal::NO_PIN}};
        CHECK(oled.init().is_ok());
        CHECK_EQ(static_cast<unsigned>(i2c.transfers[0].address), 0x3DU);
        CHECK_EQ(static_cast<unsigned>(i2c.transfers[0].bytes[9]), 0xADU);
        CHECK_EQ(static_cast<unsigned>(i2c.transfers[0].bytes[10]), 0x8BU);
        CHECK_EQ(static_cast<unsigned>(i2c.transfers[0].bytes[11]), 0x32U);
        // SH1106 第 0 页列偏移 2 -> 0xB0, 0x02, 0x10
        CHECK_EQ(static_cast<unsigned>(i2c.transfers[1].bytes[1]), 0xB0U);
        CHECK_EQ(static_cast<unsigned>(i2c.transfers[1].bytes[2]), 0x02U);
        CHECK_EQ(static_cast<unsigned>(i2c.transfers[1].bytes[3]), 0x10U);
    }

    // 3. SSD1306 128x32 预设与边界裁剪
    {
        TestI2C i2c;
        device::MonoOLEDI2C oled{i2c, {device::MONO_OLED_SSD1306_128X32, 0x3CU, pal::NO_PIN}};
        CHECK(oled.init().is_ok());
        CHECK_EQ(static_cast<unsigned>(oled.height()), 32U);
        CHECK_EQ(static_cast<unsigned>(oled.page_count()), 4U);
        CHECK_EQ(static_cast<unsigned>(i2c.transfers[0].bytes[5]), 0x1FU);     // MUX = 31
        CHECK_EQ(static_cast<unsigned>(i2c.transfers[0].bytes[16]), 0x02U);    // COM pins = 0x02
        CHECK_EQ(i2c.transfer_count, 9U);                                      // 1 + 4 * 2

        oled.set_pixel(5, 31, true);
        oled.set_pixel(5, 32, true);    // 越界裁剪
        CHECK(oled.get_pixel(5, 31));
        CHECK(!oled.get_pixel(5, 32));
        CHECK_EQ(static_cast<unsigned>(oled.dirty_mask()), 0x08U);
    }

    // 4. 双缓冲异步 DMA 刷屏: 发送期间重绘不撕裂 + 回调通知 + 错误回退
    {
        TestI2C i2c;
        device::MonoOLEDI2C oled{i2c, {device::MONO_OLED_SSD1306_128X64, 0x3CU, pal::NO_PIN}};
        CHECK(oled.init().is_ok());
        i2c.transfer_count = 0U;

        oled.set_pixel(0, 0, true);    // page 0 bit0 = 0x01
        oled.set_pixel(1, 8, true);    // page 1 bit0 = 0x01

        bool cb_called = false;
        bool cb_in_isr = false;
        core::Status cb_status{core::StatusCode::Unknown, core::Source::Device};
        struct AsyncState
        {
            bool *called;
            bool *in_isr;
            core::Status *status;
        } async_ctx{&cb_called, &cb_in_isr, &cb_status};

        CHECK(oled.flush_async(device::MonoOLEDFlushCompletion{
            [&async_ctx](bool in_isr, core::Status st) noexcept
            {
                *async_ctx.called = true;
                *async_ctx.in_isr = in_isr;
                *async_ctx.status = st;
            }}).is_ok());

        CHECK(oled.is_flushing());
        CHECK_EQ(static_cast<unsigned>(oled.dirty_mask()), 0U);
        CHECK_EQ(static_cast<unsigned>(oled.flush().code),
                 static_cast<unsigned>(core::StatusCode::Busy));
        CHECK_EQ(static_cast<unsigned>(oled.flush_async().code),
                 static_cast<unsigned>(core::StatusCode::Busy));

        // DMA 在途期间立刻清屏并绘制新内容(不应污染本次正在发送的快照)
        oled.clear();
        oled.set_pixel(0, 0, false);
        oled.set_pixel(2, 0, true);
        CHECK_EQ(static_cast<unsigned>(oled.dirty_mask()), 0xFFU);

        // 逐拍推进 4 次完成回调: p0 addr -> p0 data -> p1 addr -> p1 data
        CHECK(i2c.complete_one());
        CHECK(oled.is_flushing());
        CHECK(i2c.complete_one());
        CHECK(oled.is_flushing());
        CHECK(i2c.complete_one());
        CHECK(oled.is_flushing());
        CHECK(i2c.complete_one());
        CHECK(!oled.is_flushing());
        CHECK(!i2c.busy);
        CHECK(cb_called);
        CHECK(cb_in_isr);
        CHECK(cb_status.is_ok());
        CHECK(oled.last_async_status().is_ok());

        // 校验实际发到总线上的还是快照旧帧，而非在途修改的新帧
        CHECK_EQ(i2c.transfer_count, 4U);
        CHECK_EQ(static_cast<unsigned>(i2c.transfers[1].bytes[1 + 0]), 0x01U);
        CHECK_EQ(static_cast<unsigned>(i2c.transfers[1].bytes[1 + 2]), 0x00U);
        CHECK_EQ(static_cast<unsigned>(i2c.transfers[3].bytes[1 + 1]), 0x01U);
        // 主循环新改的内容依然保留待刷状态
        CHECK_EQ(static_cast<unsigned>(oled.dirty_mask()), 0xFFU);

        // 不支持异步的总线返回 Unsupported 并恢复脏页掩码
        i2c.support_async = false;
        CHECK_EQ(static_cast<unsigned>(oled.flush_async().code),
                 static_cast<unsigned>(core::StatusCode::Unsupported));
        CHECK(!oled.is_flushing());
        CHECK_EQ(static_cast<unsigned>(oled.dirty_mask()), 0xFFU);
    }

    // 5. 4 线 SPI 接口: DC 引脚高低切换、CS 片选、RST 复位脉冲与 SPI 异步链式完成
    {
        TestDisplayClock clock;
        TestDisplayGPIO gpio;
        constexpr pal::Pin PIN_CS{0U};
        constexpr pal::Pin PIN_DC{1U};
        constexpr pal::Pin PIN_RST{2U};
        TestDisplaySPI spi{gpio, PIN_DC};

        // 缺少 DC 引脚返回 InvalidArgument
        device::MonoOLEDSPI invalid_spi{spi, gpio, {device::MONO_OLED_SSD1306_128X64, PIN_CS, pal::NO_PIN, PIN_RST}};
        CHECK_EQ(static_cast<unsigned>(invalid_spi.init().code),
                 static_cast<unsigned>(core::StatusCode::InvalidArgument));

        device::MonoOLEDSPI oled{spi, gpio, {device::MONO_OLED_SH1106_128X64, PIN_CS, PIN_DC, PIN_RST}, &clock};
        CHECK(oled.init().is_ok());
        // 复位消耗了 2ms + 2ms = 4ms
        CHECK(clock.current == core::TimePoint{core::ms{4}});
        CHECK(gpio.states[PIN_RST.raw]);
        // 初始化发了 1 次命令(dc_high=false) + 8 页 * (命令 + 数据)
        CHECK_EQ(spi.transfer_count, 17U);
        CHECK(!spi.transfers[0].dc_high);
        CHECK(spi.transfers[0].had_cs);
        CHECK(!spi.transfers[1].dc_high);
        CHECK(spi.transfers[2].dc_high);
        CHECK_EQ(spi.transfers[2].size, 128U);

        spi.transfer_count = 0U;
        oled.set_pixel(127, 63, true);
        CHECK(oled.flush_async().is_ok());
        CHECK(spi.complete_one());    // page 7 addr (DC=0)
        CHECK(spi.complete_one());    // page 7 data (DC=1)
        CHECK(!oled.is_flushing());
        CHECK_EQ(spi.transfer_count, 2U);
        CHECK(!spi.transfers[0].dc_high);
        CHECK(spi.transfers[1].dc_high);
        CHECK_EQ(static_cast<unsigned>(spi.transfers[1].bytes[127]), 0x80U);
    }

    // 6. 绘图原语、位图布局、公用 BitmapFont (FONT_6X8) 与原始页接口
    {
        TestI2C i2c;
        device::MonoOLEDI2C oled{i2c, {device::MONO_OLED_SSD1306_128X64, 0x3CU, pal::NO_PIN}};
        CHECK(oled.init().is_ok());

        // 直线与矩形
        oled.draw_line(0, 0, 7, 7, true);
        for (std::int16_t k = 0; k < 8; ++k)
        {
            CHECK(oled.get_pixel(k, k));
        }
        oled.clear();
        oled.draw_rect(10, 10, 6, 5, true);
        CHECK(oled.get_pixel(10, 10));
        CHECK(oled.get_pixel(15, 14));
        CHECK(!oled.get_pixel(12, 12));
        oled.fill_rect(11, 11, 4, 3, true);
        CHECK(oled.get_pixel(12, 12));

        // 进度条 50%
        oled.clear();
        oled.draw_progress_bar(0, 0, 24, 6, 0.5f);
        CHECK(oled.get_pixel(0, 0));
        CHECK(oled.get_pixel(2, 2));     // 内部已填充区域
        CHECK(!oled.get_pixel(20, 2));   // 内部未填充区域

        // 圆
        oled.clear();
        oled.draw_circle(30, 30, 5, true);
        CHECK(oled.get_pixel(35, 30));
        CHECK(oled.get_pixel(30, 25));
        CHECK(!oled.get_pixel(30, 30));

        // 位图 RowMajorMSB
        oled.clear();
        const std::array<std::uint8_t, 2> row_bmp{0x80U, 0x40U};    // (0,0) 与 (1,1)
        oled.draw_bitmap(40, 20, 2, 2, row_bmp, device::BitmapFontLayout::RowMajorMSB, true);
        CHECK(oled.get_pixel(40, 20));
        CHECK(!oled.get_pixel(41, 20));
        CHECK(!oled.get_pixel(40, 21));
        CHECK(oled.get_pixel(41, 21));

        // 公用 BitmapFont 解耦渲染 + 换行
        oled.clear();
        CHECK(device::FONT_6X8.is_valid());
        oled.draw_text(0, 0, "A\n!", device::FONT_6X8);
        // 'A' 第一列字模为 0x7E -> y=1..6 亮, y=0/7 灭
        CHECK(!oled.get_pixel(0, 0));
        CHECK(oled.get_pixel(0, 1));
        CHECK(oled.get_pixel(0, 6));
        CHECK(!oled.get_pixel(0, 7));
        // 换行后 '!' 在 y=8..15, 第 2 列字模为 0x5F
        CHECK(oled.get_pixel(2, 8));
        CHECK(!oled.get_pixel(2, 13));
        CHECK(oled.get_pixel(2, 14));

        // 原始页读写接口
        const std::array<std::uint8_t, 3> raw_cols{0xAAU, 0x55U, 0xF0U};
        oled.write_page(5U, raw_cols, 10U);
        const std::span<const std::uint8_t> page5 = oled.page_data(5U);
        CHECK_EQ(page5.size(), 128U);
        CHECK_EQ(static_cast<unsigned>(page5[10]), 0xAAU);
        CHECK_EQ(static_cast<unsigned>(page5[11]), 0x55U);
        CHECK_EQ(static_cast<unsigned>(page5[12]), 0xF0U);
    }
}

class TestINA226I2C final : public pal::I2CPort
{
public:
    struct WriteOp
    {
        std::uint8_t address{0U};
        std::uint8_t reg{0U};
        std::uint16_t value{0U};
    };

    TestINA226I2C() noexcept
    {
        regs[0x00] = 0x4127U;    // POR 默认配置
        regs[0xFE] = 0x5449U;    // TI
        regs[0xFF] = 0x2260U;    // INA226
    }

    core::Status write(std::uint8_t address, const std::uint8_t *data,
                       std::size_t size, core::Duration) noexcept override
    {
        if (next_write_status != core::Ok)
        {
            const core::Status err = next_write_status;
            next_write_status = core::Ok;
            return err;
        }
        if (address != device_address)
        {
            return {core::StatusCode::NotReady, core::Source::Pal};
        }
        if (data == nullptr || size != 3U)
        {
            return {core::StatusCode::InvalidArgument, core::Source::Pal};
        }

        const std::uint8_t reg = data[0];
        const std::uint16_t val = core::decode_u16_be(&data[1]);
        if (write_count < write_ops.size())
        {
            write_ops[write_count++] = WriteOp{address, reg, val};
        }

        if (reg == 0x00U && (val & 0x8000U) != 0U)
        {
            regs[0x00] = 0x4127U;
            regs[0x05] = 0U;
            regs[0x06] = 0U;
            regs[0x07] = 0U;
        }
        else
        {
            regs[reg] = val;
        }
        return core::Ok;
    }

    core::Status read(std::uint8_t, std::uint8_t *, std::size_t, core::Duration) noexcept override
    {
        return {core::StatusCode::Unsupported, core::Source::Pal};
    }

    core::Status write_read(std::uint8_t address, const std::uint8_t *tx,
                            std::size_t tx_size, std::uint8_t *rx,
                            std::size_t rx_size, core::Duration) noexcept override
    {
        if (next_read_status != core::Ok)
        {
            const core::Status err = next_read_status;
            next_read_status = core::Ok;
            return err;
        }
        if (address != device_address)
        {
            return {core::StatusCode::NotReady, core::Source::Pal};
        }
        if (tx == nullptr || tx_size != 1U || rx == nullptr || rx_size != 2U)
        {
            return {core::StatusCode::InvalidArgument, core::Source::Pal};
        }
        const std::uint8_t reg = tx[0];
        core::encode_u16_be(rx, regs[reg]);
        if (reg == 0x06U)
        {
            // AFF (bit 4) 与 CVRF (bit 3) 读后清零
            regs[0x06] = static_cast<std::uint16_t>(regs[0x06] & ~0x0018U);
        }
        return core::Ok;
    }

    core::Status recover() noexcept override
    {
        return core::Ok;
    }

    core::Status submit(const pal::I2CRequest &request,
                        pal::I2CCompletion callback) noexcept override
    {
        if (!support_async)
        {
            return {core::StatusCode::Unsupported, core::Source::Pal};
        }
        if (fail_submit_after >= 0)
        {
            if (fail_submit_after == 0)
            {
                fail_submit_after = -1;
                return {core::StatusCode::Busy, core::Source::Pal};
            }
            --fail_submit_after;
        }
        if (busy)
        {
            return {core::StatusCode::Busy, core::Source::Pal};
        }
        if (request.tx == nullptr || request.tx_size != 1U ||
            request.rx == nullptr || request.rx_size != 2U)
        {
            return {core::StatusCode::InvalidArgument, core::Source::Pal};
        }
        busy = true;
        pending_req = request;
        pending_cb = callback;
        return core::Ok;
    }

    bool complete_one(bool in_isr = true, core::Status status = core::Ok) noexcept
    {
        if (!busy)
        {
            return false;
        }
        core::Status effective_status = status;
        if (effective_status.is_ok())
        {
            if (pending_req.address != device_address)
            {
                effective_status = {core::StatusCode::NotReady, core::Source::Pal};
            }
            else
            {
                core::encode_u16_be(pending_req.rx, regs[pending_req.tx[0]]);
            }
        }
        const pal::I2CCompletion cb = pending_cb;
        pending_req = {};
        pending_cb = {};
        busy = false;
        if (cb.is_valid())
        {
            cb(in_isr, effective_status);
        }
        return true;
    }

    std::uint8_t device_address{0x40U};
    std::array<std::uint16_t, 256> regs{};
    std::array<WriteOp, 64> write_ops{};
    std::size_t write_count{0U};
    core::Status next_write_status{core::Ok};
    core::Status next_read_status{core::Ok};
    bool support_async{true};
    int fail_submit_after{-1};
    bool busy{false};
    pal::I2CRequest pending_req{};
    pal::I2CCompletion pending_cb{};
};

void test_ina226()
{
    // 1. 非法配置与未初始化保护、芯片 ID 校验
    {
        TestINA226I2C i2c;
        device::INA226 bad_addr_low{i2c, {0x3FU, 0.01f}};
        CHECK_EQ(static_cast<unsigned>(bad_addr_low.init().code),
                 static_cast<unsigned>(core::StatusCode::InvalidArgument));

        device::INA226 bad_addr_high{i2c, {0x50U, 0.01f}};
        CHECK_EQ(static_cast<unsigned>(bad_addr_high.init().code),
                 static_cast<unsigned>(core::StatusCode::InvalidArgument));

        device::INA226 bad_shunt{i2c, {0x40U, 0.0f}};
        CHECK_EQ(static_cast<unsigned>(bad_shunt.init().code),
                 static_cast<unsigned>(core::StatusCode::InvalidArgument));

        device::INA226 not_ready{i2c, {0x40U, 0.01f}};
        CHECK(!not_ready.is_initialized());
        CHECK_EQ(static_cast<unsigned>(not_ready.sample(core::TimePoint{core::ms{1}}).status().code),
                 static_cast<unsigned>(core::StatusCode::NotInitialized));

        i2c.regs[0xFF] = 0x2190U;    // 非 INA226 芯片 ID
        CHECK_EQ(static_cast<unsigned>(not_ready.init().code),
                 static_cast<unsigned>(core::StatusCode::PlatformError));
        CHECK(!not_ready.is_initialized());
    }

    // 2. 初始化序列、默认不写 CAL、以及显式配置 max_expected_current_a 时写 CAL
    {
        TestINA226I2C i2c;
        device::INA226Config cfg{};
        cfg.address = 0x40U;
        cfg.shunt_ohms = 0.005f;    // 5 mOhm
        cfg.average = device::INA226Average::Samples16;
        cfg.bus_conversion_time = device::INA226ConversionTime::Us588;
        cfg.shunt_conversion_time = device::INA226ConversionTime::Us332;
        cfg.mode = device::INA226Mode::ShuntAndBusContinuous;

        device::INA226 ina{i2c, cfg};
        CHECK(ina.init().is_ok());
        CHECK(ina.is_initialized());
        CHECK_EQ(ina.calibration_value(), 0U);
        // 第 1 次写 0x00=0x8000 复位, 第 2 次写 0x00 配置字, 不写 0x05
        CHECK_EQ(i2c.write_count, 2U);
        CHECK_EQ(static_cast<unsigned>(i2c.write_ops[0].reg), 0x00U);
        CHECK_EQ(static_cast<unsigned>(i2c.write_ops[0].value), 0x8000U);
        // 0x4000 | (2 << 9) | (3 << 6) | (2 << 3) | 7 = 0x44D7
        CHECK_EQ(static_cast<unsigned>(i2c.write_ops[1].reg), 0x00U);
        CHECK_EQ(static_cast<unsigned>(i2c.write_ops[1].value), 0x44D7U);

        // 显式配置 max_expected_current_a = 20A, R = 0.005:
        // Current_LSB = 20 / 32768 = 0.00061035156 A -> CAL = trunc(0.00512 / (Current_LSB * 0.005)) = 1677
        i2c.write_count = 0U;
        cfg.max_expected_current_a = 20.0f;
        device::INA226 ina_cal{i2c, cfg};
        CHECK(ina_cal.init().is_ok());
        CHECK_EQ(i2c.write_count, 3U);
        CHECK_EQ(static_cast<unsigned>(i2c.write_ops[2].reg), 0x05U);
        CHECK_EQ(static_cast<unsigned>(i2c.write_ops[2].value), 1677U);
        CHECK_EQ(static_cast<unsigned>(ina_cal.calibration_value()), 1677U);
    }

    // 3. 同步采样: 正向电流、负向回馈电流、功率计算、样本计数与在线超时
    {
        TestINA226I2C i2c;
        device::INA226Config cfg{};
        cfg.address = 0x40U;
        cfg.shunt_ohms = 0.01f;    // 10 mOhm
        cfg.online_timeout = core::ms{50};
        device::INA226 ina{i2c, cfg};
        CHECK(ina.init().is_ok());

        // Shunt = +10000 LSB * 2.5uV = +25 mV -> I = +2.5 A; Bus = 19200 LSB * 1.25mV = 24.0 V -> P = +60.0 W
        i2c.regs[0x01] = 10000U;
        i2c.regs[0x02] = 19200U;
        const core::TimePoint t1{core::ms{100}};
        const auto s1 = ina.sample(t1);
        CHECK(s1.is_ok());
        CHECK(s1.value().is_valid);
        CHECK(std::fabs(s1.value().shunt_voltage_v - 0.025f) < 1.0e-5f);
        CHECK(std::fabs(s1.value().bus_voltage_v - 24.0f) < 1.0e-4f);
        CHECK(std::fabs(s1.value().current_a - 2.5f) < 1.0e-4f);
        CHECK(std::fabs(s1.value().power_w - 60.0f) < 1.0e-3f);
        CHECK(s1.value().timestamp == t1);
        CHECK_EQ(ina.sample_count(), 1U);
        CHECK(ina.is_online(core::TimePoint{core::ms{149}}));
        CHECK(!ina.is_online(core::TimePoint{core::ms{151}}));

        // 负向电流(补码 -4000 LSB = 0xF060 -> -10 mV -> -1.0 A), Vbus = 12.0 V (9600) -> P = -12.0 W
        i2c.regs[0x01] = static_cast<std::uint16_t>(static_cast<std::int16_t>(-4000));
        i2c.regs[0x02] = 9600U;
        const core::TimePoint t2{core::ms{200}};
        const auto s2 = ina.sample(t2);
        CHECK(s2.is_ok());
        CHECK(std::fabs(s2.value().shunt_voltage_v - (-0.01f)) < 1.0e-5f);
        CHECK(std::fabs(s2.value().bus_voltage_v - 12.0f) < 1.0e-4f);
        CHECK(std::fabs(s2.value().current_a - (-1.0f)) < 1.0e-4f);
        CHECK(std::fabs(s2.value().power_w - (-12.0f)) < 1.0e-3f);
        CHECK_EQ(ina.sample_count(), 2U);
    }

    // 4. 异步 DMA 链式采样: 2 步完成、Busy 互斥、失败不破坏旧状态、Unsupported 回退
    {
        TestINA226I2C i2c;
        device::INA226 ina{i2c, {0x40U, 0.01f}};
        CHECK(ina.init().is_ok());

        i2c.regs[0x01] = 2000U;    // +5 mV -> +0.5 A
        i2c.regs[0x02] = 8000U;    // 10.0 V -> 5.0 W
        CHECK(ina.sample(core::TimePoint{core::ms{10}}).is_ok());

        // 更新寄存器准备异步采样: +8000 LSB (20 mV -> +2.0 A), 16000 LSB (20.0 V) -> 40.0 W
        i2c.regs[0x01] = 8000U;
        i2c.regs[0x02] = 16000U;

        bool cb_called = false;
        bool cb_in_isr = false;
        core::Status cb_status{core::StatusCode::Unknown, core::Source::Device};
        struct AsyncCtx
        {
            bool *called;
            bool *in_isr;
            core::Status *status;
        } ctx{&cb_called, &cb_in_isr, &cb_status};

        const core::TimePoint t_async{core::ms{250}};
        CHECK(ina.sample_async(t_async, device::INA226SampleCompletion{
            [&ctx](bool in_isr, core::Status st) noexcept
            {
                *ctx.called = true;
                *ctx.in_isr = in_isr;
                *ctx.status = st;
            }}).is_ok());
        CHECK(ina.is_sampling());

        // 异步期间所有互斥操作返回 Busy
        CHECK_EQ(static_cast<unsigned>(ina.sample(t_async).status().code),
                 static_cast<unsigned>(core::StatusCode::Busy));
        CHECK_EQ(static_cast<unsigned>(ina.sample_async(t_async).code),
                 static_cast<unsigned>(core::StatusCode::Busy));
        CHECK_EQ(static_cast<unsigned>(ina.set_power_down(true).code),
                 static_cast<unsigned>(core::StatusCode::Busy));
        CHECK_EQ(static_cast<unsigned>(ina.configure_alert({}).code),
                 static_cast<unsigned>(core::StatusCode::Busy));

        // 第一拍完成 Shunt(0x01) 后自动提交 Bus(0x02)
        CHECK(i2c.complete_one(true, core::Ok));
        CHECK(ina.is_sampling());
        CHECK(!cb_called);

        // 第二拍完成 Bus(0x02) 后发布状态并回调
        CHECK(i2c.complete_one(true, core::Ok));
        CHECK(!ina.is_sampling());
        CHECK(cb_called);
        CHECK(cb_in_isr);
        CHECK(cb_status.is_ok());
        CHECK(ina.last_async_status().is_ok());
        CHECK_EQ(ina.sample_count(), 2U);

        const device::INA226State st = ina.state();
        CHECK(st.timestamp == t_async);
        CHECK(std::fabs(st.current_a - 2.0f) < 1.0e-4f);
        CHECK(std::fabs(st.bus_voltage_v - 20.0f) < 1.0e-4f);
        CHECK(std::fabs(st.power_w - 40.0f) < 1.0e-3f);

        // 第二步传输失败时不能覆盖上次有效状态
        cb_called = false;
        CHECK(ina.sample_async(core::TimePoint{core::ms{300}}, device::INA226SampleCompletion{
            [&ctx](bool in_isr, core::Status st_err) noexcept
            {
                *ctx.called = true;
                *ctx.in_isr = in_isr;
                *ctx.status = st_err;
            }}).is_ok());
        CHECK(i2c.complete_one(true, core::Ok));
        CHECK(i2c.complete_one(true, {core::StatusCode::NotReady, core::Source::Pal}));
        CHECK(!ina.is_sampling());
        CHECK(cb_called);
        CHECK(!cb_status.is_ok());
        CHECK(ina.state().timestamp == t_async);
        CHECK_EQ(ina.sample_count(), 2U);

        // 总线不支持异步返回 Unsupported
        i2c.support_async = false;
        CHECK_EQ(static_cast<unsigned>(ina.sample_async(core::TimePoint{core::ms{400}}).code),
                 static_cast<unsigned>(core::StatusCode::Unsupported));
        CHECK(!ina.is_sampling());
    }

    // 5. 模式控制、单次触发与掉电恢复
    {
        TestINA226I2C i2c;
        device::INA226Config cfg{};
        cfg.address = 0x41U;
        cfg.shunt_ohms = 0.01f;
        cfg.mode = device::INA226Mode::BusContinuous;
        i2c.device_address = 0x41U;

        device::INA226 ina{i2c, cfg};
        CHECK(ina.init().is_ok());
        CHECK_EQ(static_cast<unsigned>(i2c.regs[0x00] & 0x07U), 6U);

        CHECK(ina.set_power_down(true).is_ok());
        CHECK_EQ(static_cast<unsigned>(i2c.regs[0x00] & 0x07U), 0U);
        CHECK(ina.set_power_down(false).is_ok());
        CHECK_EQ(static_cast<unsigned>(i2c.regs[0x00] & 0x07U), 6U);

        CHECK(ina.trigger_single().is_ok());
        CHECK_EQ(static_cast<unsigned>(i2c.regs[0x00] & 0x07U), 3U);

        CHECK(ina.set_mode(device::INA226Mode::ShuntContinuous).is_ok());
        CHECK_EQ(static_cast<unsigned>(i2c.regs[0x00] & 0x07U), 5U);
    }

    // 6. Alert 告警配置(过流/欠流/过压/欠压/过功率 POL/CNVR)与标志读清
    {
        TestINA226I2C i2c;
        device::INA226 ina{i2c, {0x40U, 0.01f}};
        CHECK(ina.init().is_ok());
        i2c.write_count = 0U;

        // ShuntOverCurrent: +5.0 A * 0.01 Ohm = 50 mV -> 50mV / 2.5uV = 20000; 必须先写 0x07 再写 0x06
        device::INA226AlertConfig sol{};
        sol.type = device::INA226AlertType::ShuntOverCurrent;
        sol.limit = 5.0f;
        sol.active_high = true;
        sol.latch = true;
        CHECK(ina.configure_alert(sol).is_ok());
        CHECK_EQ(i2c.write_count, 2U);
        CHECK_EQ(static_cast<unsigned>(i2c.write_ops[0].reg), 0x07U);
        CHECK_EQ(static_cast<unsigned>(i2c.write_ops[0].value), 20000U);
        CHECK_EQ(static_cast<unsigned>(i2c.write_ops[1].reg), 0x06U);
        CHECK_EQ(static_cast<unsigned>(i2c.write_ops[1].value), 0x8003U);    // SOL | APOL | LEN

        // ShuntUnderCurrent 支持负向电流: -2.0 A -> -20 mV -> -8000 (0xE0C0)
        device::INA226AlertConfig sul{};
        sul.type = device::INA226AlertType::ShuntUnderCurrent;
        sul.limit = -2.0f;
        CHECK(ina.configure_alert(sul).is_ok());
        CHECK_EQ(static_cast<unsigned>(i2c.regs[0x07]),
                 static_cast<unsigned>(static_cast<std::uint16_t>(static_cast<std::int16_t>(-8000))));
        CHECK_EQ(static_cast<unsigned>(i2c.regs[0x06]), 0x4000U);

        // BusOverVoltage 28.0 V -> 28.0 / 0.00125 = 22400
        device::INA226AlertConfig bol{};
        bol.type = device::INA226AlertType::BusOverVoltage;
        bol.limit = 28.0f;
        CHECK(ina.configure_alert(bol).is_ok());
        CHECK_EQ(static_cast<unsigned>(i2c.regs[0x07]), 22400U);
        CHECK_EQ(static_cast<unsigned>(i2c.regs[0x06]), 0x2000U);

        // BusUnderVoltage 18.0 V -> 14400
        device::INA226AlertConfig bul{};
        bul.type = device::INA226AlertType::BusUnderVoltage;
        bul.limit = 18.0f;
        CHECK(ina.configure_alert(bul).is_ok());
        CHECK_EQ(static_cast<unsigned>(i2c.regs[0x07]), 14400U);
        CHECK_EQ(static_cast<unsigned>(i2c.regs[0x06]), 0x1000U);

        // PowerOverLimit 125.0 W(未配 max_expected_current_a 时自动写 CAL=2048 -> Power_LSB=0.00625 W -> 20000)
        i2c.write_count = 0U;
        device::INA226AlertConfig pol{};
        pol.type = device::INA226AlertType::PowerOverLimit;
        pol.limit = 125.0f;
        pol.conversion_ready = true;
        CHECK(ina.configure_alert(pol).is_ok());
        CHECK_EQ(static_cast<unsigned>(ina.calibration_value()), 2048U);
        CHECK_EQ(i2c.write_count, 3U);
        CHECK_EQ(static_cast<unsigned>(i2c.write_ops[0].reg), 0x05U);
        CHECK_EQ(static_cast<unsigned>(i2c.write_ops[0].value), 2048U);
        CHECK_EQ(static_cast<unsigned>(i2c.write_ops[1].reg), 0x07U);
        CHECK_EQ(static_cast<unsigned>(i2c.write_ops[1].value), 20000U);
        CHECK_EQ(static_cast<unsigned>(i2c.write_ops[2].reg), 0x06U);
        CHECK_EQ(static_cast<unsigned>(i2c.write_ops[2].value), 0x0C00U);    // POL | CNVR

        // 越界阈值拒收
        CHECK_EQ(static_cast<unsigned>(ina.configure_alert({device::INA226AlertType::ShuntOverCurrent, 10.0f}).code),
                 static_cast<unsigned>(core::StatusCode::InvalidArgument));
        CHECK_EQ(static_cast<unsigned>(ina.configure_alert({device::INA226AlertType::BusOverVoltage, 50.0f}).code),
                 static_cast<unsigned>(core::StatusCode::InvalidArgument));

        // 读清告警标志
        i2c.regs[0x06] = static_cast<std::uint16_t>(0x0800U | 0x001CU);    // AFF | CVRF | OVF
        const auto f1 = ina.read_alert_flags();
        CHECK(f1.is_ok());
        CHECK(f1.value().alert_triggered);
        CHECK(f1.value().conversion_ready);
        CHECK(f1.value().math_overflow);
        const auto f2 = ina.read_alert_flags();
        CHECK(f2.is_ok());
        CHECK(!f2.value().alert_triggered);
        CHECK(!f2.value().conversion_ready);
        CHECK(f2.value().math_overflow);
    }
}

void test_fonts_and_utf8()
{
    auto has_lit_pixel = [](const device::MonoOLED &oled,
                            std::int16_t x0, std::int16_t y0,
                            std::int16_t w, std::int16_t h) noexcept -> bool
    {
        for (std::int16_t y = y0; y < static_cast<std::int16_t>(y0 + h); ++y)
        {
            for (std::int16_t x = x0; x < static_cast<std::int16_t>(x0 + w); ++x)
            {
                if (oled.get_pixel(x, y))
                {
                    return true;
                }
            }
        }
        return false;
    };

    auto has_nonzero = [](std::span<const std::uint8_t> bytes) noexcept -> bool
    {
        for (const std::uint8_t b : bytes)
        {
            if (b != 0U)
            {
                return true;
            }
        }
        return false;
    };

    // 1. UTF-8 解码器: 1/2/3/4 字节合法序列及非法/过长/代理/截断容错
    {
        const std::string_view valid{"A\xC2\xB0\xCE\xA9\xE7\x94\xB5\xE2\x84\x83\xF0\x9F\x98\x80"};
        std::size_t idx = 0U;
        CHECK_EQ(static_cast<std::uint32_t>(device::decode_utf8_next(valid, idx)), 0x41U);
        CHECK_EQ(idx, 1U);
        CHECK_EQ(static_cast<std::uint32_t>(device::decode_utf8_next(valid, idx)), 0x00B0U);    // °
        CHECK_EQ(static_cast<std::uint32_t>(device::decode_utf8_next(valid, idx)), 0x03A9U);    // Ω
        CHECK_EQ(static_cast<std::uint32_t>(device::decode_utf8_next(valid, idx)), 0x7535U);    // 电
        CHECK_EQ(static_cast<std::uint32_t>(device::decode_utf8_next(valid, idx)), 0x2103U);    // ℃
        CHECK_EQ(static_cast<std::uint32_t>(device::decode_utf8_next(valid, idx)), 0x1F600U);   // U+1F600
        CHECK_EQ(idx, valid.size());
        CHECK_EQ(static_cast<std::uint32_t>(device::decode_utf8_next(valid, idx)), 0U);

        // 非法首字节 0x80、过长编码 0xC0 0xAF、截断 0xE7 0x94 后面跟 'Z'
        const std::string_view invalid{"\x80\xC0\xAF\xE7\x94Z"};
        idx = 0U;
        CHECK_EQ(static_cast<std::uint32_t>(device::decode_utf8_next(invalid, idx)),
                 static_cast<std::uint32_t>(device::UTF8_REPLACEMENT_CHAR));
        CHECK_EQ(idx, 1U);
        CHECK_EQ(static_cast<std::uint32_t>(device::decode_utf8_next(invalid, idx)),
                 static_cast<std::uint32_t>(device::UTF8_REPLACEMENT_CHAR));
        CHECK_EQ(static_cast<std::uint32_t>(device::decode_utf8_next(invalid, idx)),
                 static_cast<std::uint32_t>(device::UTF8_REPLACEMENT_CHAR));
        CHECK_EQ(static_cast<std::uint32_t>(device::decode_utf8_next(invalid, idx)),
                 static_cast<std::uint32_t>(device::UTF8_REPLACEMENT_CHAR));
        CHECK_EQ(static_cast<std::uint32_t>(device::decode_utf8_next(invalid, idx)),
                 static_cast<std::uint32_t>(device::UTF8_REPLACEMENT_CHAR));
        CHECK_EQ(static_cast<std::uint32_t>(device::decode_utf8_next(invalid, idx)), 0x5AU);    // 'Z'
    }

    // 2. 全尺寸英文字库校验 (4x6[3x5] / 6x8 / 6x12 / 8x16 / 12x24 / 16x32)
    {
        const device::BitmapFont *ascii_fonts[] = {
            &device::FONT_4X6,
            &device::FONT_6X8,
            &device::FONT_6X12,
            &device::FONT_8X16,
            &device::FONT_12X24,
            &device::FONT_16X32,
        };
        const std::uint8_t expected_w[] = {4U, 6U, 6U, 8U, 12U, 16U};
        const std::uint8_t expected_h[] = {6U, 8U, 12U, 16U, 24U, 32U};
        for (std::size_t i = 0U; i < 6U; ++i)
        {
            const device::BitmapFont &f = *ascii_fonts[i];
            CHECK(f.is_valid());
            CHECK_EQ(static_cast<unsigned>(f.width), static_cast<unsigned>(expected_w[i]));
            CHECK_EQ(static_cast<unsigned>(f.height), static_cast<unsigned>(expected_h[i]));
            CHECK(has_nonzero(f.glyph('A')));
            CHECK(has_nonzero(f.glyph('0')));
            CHECK(!has_nonzero(f.glyph(' ')));
            CHECK(f.glyph('\x01').empty());
        }

        // 3x5 (4x6 单元) 字模规范校验: 全可打印字符非空, 第 4 列恒为 0 间距, 仅占用 0..4 行
        for (std::uint8_t code = 0x21U; code <= 0x7EU; ++code)
        {
            const auto g = device::FONT_4X6.glyph(static_cast<char>(code));
            CHECK_EQ(g.size(), 4U);
            CHECK(has_nonzero(g));
            CHECK_EQ(static_cast<unsigned>(g[3]), 0x00U);
            CHECK_EQ(static_cast<unsigned>(g[0] & 0xE0U), 0U);
            CHECK_EQ(static_cast<unsigned>(g[1] & 0xE0U), 0U);
            CHECK_EQ(static_cast<unsigned>(g[2] & 0xE0U), 0U);
        }
    }

    // 3. 内置 GB2312 一级汉字字库校验 (12x12 与 16x16)
    {
        CHECK(device::FONT_CN_12X12.is_valid());
        CHECK(device::FONT_CN_16X16.is_valid());
        CHECK_EQ(static_cast<unsigned>(device::FONT_CN_12X12.width), 12U);
        CHECK_EQ(static_cast<unsigned>(device::FONT_CN_12X12.height), 12U);
        CHECK_EQ(static_cast<unsigned>(device::FONT_CN_12X12.bytes_per_glyph), 24U);
        CHECK(device::FONT_CN_12X12.ascii_fallback == &device::FONT_6X12);
        CHECK(device::FONT_CN_12X12.glyph_count >= 3755U);

        CHECK_EQ(static_cast<unsigned>(device::FONT_CN_16X16.width), 16U);
        CHECK_EQ(static_cast<unsigned>(device::FONT_CN_16X16.height), 16U);
        CHECK_EQ(static_cast<unsigned>(device::FONT_CN_16X16.bytes_per_glyph), 32U);
        CHECK(device::FONT_CN_16X16.ascii_fallback == &device::FONT_8X16);
        CHECK(device::FONT_CN_16X16.glyph_count == device::FONT_CN_12X12.glyph_count);

        for (std::size_t i = 1U; i < device::FONT_CN_12X12.glyph_count; ++i)
        {
            CHECK(device::FONT_CN_12X12.codepoints[i - 1U] < device::FONT_CN_12X12.codepoints[i]);
        }

        const char32_t sample_cps[] = {0x7535U, 0x538BU, 0x529FU, 0x7387U, 0x2103U, 0xFF0CU};
        for (const char32_t cp : sample_cps)
        {
            CHECK(has_nonzero(device::FONT_CN_12X12.glyph(cp)));
            CHECK(has_nonzero(device::FONT_CN_16X16.glyph(cp)));
        }
        CHECK(device::FONT_CN_12X12.glyph(0x1F600U).empty());
        CHECK(device::FONT_CN_16X16.glyph(0x2603U).empty());
    }

    // 4. MonoOLED 中英文混排渲染、换行、背景擦除与缺字占位框
    {
        TestI2C i2c;
        device::MonoOLEDI2C oled{i2c, {device::MONO_OLED_SSD1306_128X64, 0x3CU, pal::NO_PIN}};
        CHECK(oled.init().is_ok());

        // "电压:24V\n功率" -> 第一行: 电(0..11) 压(12..23) :(24..29) 2(30..35) 4(36..41) V(42..47)
        //                   第二行 y=12..23: 功(0..11) 率(12..23)
        oled.draw_text(0, 0, "\xE7\x94\xB5\xE5\x8E\x8B:24V\n\xE5\x8A\x9F\xE7\x8E\x87",
                       device::FONT_CN_12X12);
        CHECK(has_lit_pixel(oled, 0, 0, 12, 12));     // 电
        CHECK(has_lit_pixel(oled, 12, 0, 12, 12));    // 压
        CHECK(has_lit_pixel(oled, 24, 0, 6, 12));     // :
        CHECK(has_lit_pixel(oled, 30, 0, 6, 12));     // 2
        CHECK(has_lit_pixel(oled, 42, 0, 6, 12));     // V
        CHECK(!has_lit_pixel(oled, 48, 0, 12, 12));   // 右侧空白
        CHECK(has_lit_pixel(oled, 0, 12, 12, 12));    // 功
        CHECK(has_lit_pixel(oled, 12, 12, 12, 12));   // 率

        // draw_bg = true 覆盖重绘
        oled.fill(true);
        oled.draw_text(0, 0, " ", device::FONT_CN_16X16, true, true);
        CHECK(!has_lit_pixel(oled, 0, 0, 8, 16));
        CHECK(has_lit_pixel(oled, 8, 0, 8, 16));

        // 缺字(U+2603)画空心占位框 (x=1..14, y=1..14)
        oled.clear();
        const std::uint8_t adv = oled.draw_codepoint(0, 0, 0x2603U, device::FONT_CN_16X16);
        CHECK_EQ(static_cast<unsigned>(adv), 16U);
        CHECK(oled.get_pixel(1, 1));
        CHECK(oled.get_pixel(14, 14));
        CHECK(!oled.get_pixel(8, 8));
    }
}

class TestBacklightPWM final : public pal::PWMPort
{
public:
    core::Status set_duty_ratio(float ratio) noexcept override
    {
        duty = ratio;
        return core::Ok;
    }
    [[nodiscard]] float duty_ratio() const noexcept override
    {
        return duty;
    }
    core::Status start() noexcept override
    {
        running = true;
        return core::Ok;
    }
    core::Status stop() noexcept override
    {
        running = false;
        return core::Ok;
    }
    [[nodiscard]] bool is_running() const noexcept override
    {
        return running;
    }

    float duty{0.0f};
    bool running{false};
};

class TestST7789SPI final : public pal::SPIPort
{
public:
    explicit TestST7789SPI(const TestDisplayGPIO &gpio, pal::Pin dc_pin) noexcept
        : gpio_{gpio}, dc_pin_{dc_pin}
    {
    }

    void reset_capture() noexcept
    {
        cmd_count = 0U;
        transfer_count = 0U;
        async_chunks = 0U;
        data_bytes = 0U;
    }

    void clear_gram() noexcept
    {
        gram_.fill(0U);
    }

    [[nodiscard]] device::Color565 gram_pixel(std::uint16_t x, std::uint16_t y) const noexcept
    {
        return gram_[static_cast<std::size_t>(y) * 240U + x];
    }

    core::Status transfer(const pal::SPIRequest &request, core::Duration) noexcept override
    {
        if (request.segments.empty())
        {
            return {core::StatusCode::InvalidArgument, core::Source::Pal};
        }
        const pal::SPISegment &seg = request.segments.front();
        had_cs_seen = had_cs_seen || (request.cs != nullptr);
        process_bytes(gpio_.read(dc_pin_).value(), false, seg.tx, seg.tx_size);
        return core::Ok;
    }

    core::Status submit(const pal::SPIRequest &request,
                        pal::SPICompletion callback) noexcept override
    {
        if (!support_async)
        {
            return {core::StatusCode::Unsupported, core::Source::Pal};
        }
        if (busy || request.segments.empty())
        {
            return {core::StatusCode::Busy, core::Source::Pal};
        }
        busy = true;
        pending_seg = request.segments.front();
        pending_dc_high = gpio_.read(dc_pin_).value();
        pending_cb = callback;
        had_cs_seen = had_cs_seen || (request.cs != nullptr);
        return core::Ok;
    }

    bool complete_one(bool in_isr = true, core::Status status = core::Ok) noexcept
    {
        if (!busy)
        {
            return false;
        }
        if (status.is_ok())
        {
            process_bytes(pending_dc_high, true, pending_seg.tx, pending_seg.tx_size);
        }
        const pal::SPICompletion cb = pending_cb;
        pending_seg = {};
        pending_cb = {};
        busy = false;
        if (cb.is_valid())
        {
            cb(in_isr, status);
        }
        return true;
    }

    std::array<std::uint8_t, 64> cmds{};
    std::size_t cmd_count{0U};
    std::size_t transfer_count{0U};
    std::size_t async_chunks{0U};
    std::size_t data_bytes{0U};
    std::uint8_t last_cmd{0U};
    std::array<std::uint8_t, 4> last_caset{};
    std::array<std::uint8_t, 4> last_raset{};
    std::uint8_t last_madctl{0U};
    std::uint8_t last_colmod{0U};
    bool had_cs_seen{false};
    bool support_async{true};
    bool busy{false};

private:
    void process_bytes(bool dc_high, bool is_async,
                       const std::uint8_t *data, std::size_t size) noexcept
    {
        ++transfer_count;
        if (is_async && dc_high && last_cmd == 0x2CU)
        {
            ++async_chunks;
        }
        if (!dc_high && size >= 1U)
        {
            last_cmd = data[0];
            if (cmd_count < cmds.size())
            {
                cmds[cmd_count++] = data[0];
            }
            if (last_cmd == 0x2CU)
            {
                cursor_x = cur_x0;
                cursor_y = cur_y0;
                pixel_hi_pending = false;
            }
            return;
        }

        if (last_cmd == 0x2AU && size == 4U)
        {
            std::copy_n(data, 4U, last_caset.begin());
            cur_x0 = core::decode_u16_be(&data[0]);
            cur_x1 = core::decode_u16_be(&data[2]);
        }
        else if (last_cmd == 0x2BU && size == 4U)
        {
            std::copy_n(data, 4U, last_raset.begin());
            cur_y0 = core::decode_u16_be(&data[0]);
            cur_y1 = core::decode_u16_be(&data[2]);
        }
        else if (last_cmd == 0x36U && size == 1U)
        {
            last_madctl = data[0];
        }
        else if (last_cmd == 0x3AU && size == 1U)
        {
            last_colmod = data[0];
        }
        else if (last_cmd == 0x2CU)
        {
            data_bytes += size;
            for (std::size_t i = 0U; i < size; ++i)
            {
                if (!pixel_hi_pending)
                {
                    pixel_hi = data[i];
                    pixel_hi_pending = true;
                }
                else
                {
                    const auto color = static_cast<device::Color565>(
                        (static_cast<std::uint16_t>(pixel_hi) << 8U) | data[i]);
                    pixel_hi_pending = false;
                    if (cursor_x < 240U && cursor_y < 320U)
                    {
                        gram_[static_cast<std::size_t>(cursor_y) * 240U + cursor_x] = color;
                    }
                    if (cursor_x < cur_x1)
                    {
                        ++cursor_x;
                    }
                    else
                    {
                        cursor_x = cur_x0;
                        if (cursor_y < cur_y1)
                        {
                            ++cursor_y;
                        }
                    }
                }
            }
        }
    }

    const TestDisplayGPIO &gpio_;
    pal::Pin dc_pin_;
    pal::SPISegment pending_seg{};
    bool pending_dc_high{false};
    pal::SPICompletion pending_cb{};
    std::uint16_t cur_x0{0U};
    std::uint16_t cur_x1{0U};
    std::uint16_t cur_y0{0U};
    std::uint16_t cur_y1{0U};
    std::uint16_t cursor_x{0U};
    std::uint16_t cursor_y{0U};
    std::uint8_t pixel_hi{0U};
    bool pixel_hi_pending{false};
    static inline std::array<device::Color565, 240U * 320U> gram_{};
};

void test_st7789()
{
    constexpr pal::Pin PIN_CS{0U};
    constexpr pal::Pin PIN_DC{1U};
    constexpr pal::Pin PIN_RST{2U};
    constexpr pal::Pin PIN_BL{3U};

    // 1. color565 工具与调色板
    CHECK_EQ(static_cast<unsigned>(device::color565::BLACK), 0x0000U);
    CHECK_EQ(static_cast<unsigned>(device::color565::WHITE), 0xFFFFU);
    CHECK_EQ(static_cast<unsigned>(device::color565::RED), 0xF800U);
    CHECK_EQ(static_cast<unsigned>(device::color565::GREEN), 0x07E0U);
    CHECK_EQ(static_cast<unsigned>(device::color565::BLUE), 0x001FU);
    CHECK_EQ(static_cast<unsigned>(device::swap_bytes_565(0x1234U)), 0x3412U);

    // 2. 配置校验与未初始化拦截
    {
        TestDisplayGPIO gpio;
        TestST7789SPI spi{gpio, PIN_DC};
        device::ST7789 missing_dc{spi, gpio, {device::ST7789_240X240, device::ST7789Rotation::Deg0, PIN_CS, pal::NO_PIN}};
        CHECK_EQ(static_cast<unsigned>(missing_dc.init().code),
                 static_cast<unsigned>(core::StatusCode::InvalidArgument));

        device::ST7789Config bad_panel_cfg{};
        bad_panel_cfg.dc = PIN_DC;
        bad_panel_cfg.panel = {240U, 240U, 10U, 0U, true, false};
        device::ST7789 bad_panel{spi, gpio, bad_panel_cfg};
        CHECK_EQ(static_cast<unsigned>(bad_panel.init().code),
                 static_cast<unsigned>(core::StatusCode::InvalidArgument));

        device::ST7789Config bad_chunk_cfg{};
        bad_chunk_cfg.dc = PIN_DC;
        bad_chunk_cfg.max_dma_chunk = 255U;    // 非偶数
        device::ST7789 bad_chunk{spi, gpio, bad_chunk_cfg};
        CHECK_EQ(static_cast<unsigned>(bad_chunk.init().code),
                 static_cast<unsigned>(core::StatusCode::InvalidArgument));

        device::ST7789 uninit{spi, gpio, {device::ST7789_240X240, device::ST7789Rotation::Deg0, PIN_CS, PIN_DC}};
        CHECK(!uninit.is_initialized());
        CHECK_EQ(static_cast<unsigned>(uninit.fill_screen(device::color565::BLACK).code),
                 static_cast<unsigned>(core::StatusCode::NotInitialized));
        CHECK_EQ(static_cast<unsigned>(uninit.set_backlight(true).code),
                 static_cast<unsigned>(core::StatusCode::Unsupported));
    }

    // 3. 初始化序列、RST 延时、无 CS 模式与 GPIO 背光(含低有效)
    {
        TestDisplayClock clock;
        TestDisplayGPIO gpio;
        TestST7789SPI spi{gpio, PIN_DC};

        device::ST7789Config cfg{};
        cfg.panel = device::ST7789_240X240;
        cfg.cs = pal::NO_PIN;
        cfg.dc = PIN_DC;
        cfg.rst = PIN_RST;
        cfg.bl = PIN_BL;
        cfg.bl_active_high = false;

        device::ST7789 lcd{spi, gpio, cfg, &clock};
        CHECK(lcd.init().is_ok());
        CHECK(lcd.is_initialized());
        CHECK(!spi.had_cs_seen);
        // RST(10+120) + SWRESET(150) + SLPOUT(120) = 400 ms
        CHECK(clock.current == core::TimePoint{core::ms{400}});
        CHECK(gpio.states[PIN_RST.raw]);
        // 低有效背光初始化完成后点亮 -> false
        CHECK(!gpio.states[PIN_BL.raw]);
        CHECK(lcd.set_backlight(false).is_ok());
        CHECK(gpio.states[PIN_BL.raw]);

        CHECK_EQ(static_cast<unsigned>(spi.cmds[0]), 0x01U);    // SWRESET
        CHECK_EQ(static_cast<unsigned>(spi.cmds[1]), 0x11U);    // SLPOUT
        CHECK_EQ(static_cast<unsigned>(spi.cmds[2]), 0x3AU);    // COLMOD
        CHECK_EQ(static_cast<unsigned>(spi.last_colmod), 0x55U);
        CHECK_EQ(static_cast<unsigned>(spi.cmds[3]), 0x36U);    // MADCTL
        CHECK_EQ(static_cast<unsigned>(spi.last_madctl), 0x00U);
        CHECK_EQ(static_cast<unsigned>(spi.cmds[4]), 0x21U);    // INVON
        CHECK_EQ(static_cast<unsigned>(spi.cmds[5]), 0x13U);    // NORON
        CHECK_EQ(static_cast<unsigned>(spi.cmds[6]), 0x29U);    // DISPON
    }

    // 4. 旋转与硬件偏移换算 (240x240 与 135x240) + PWM 背光
    {
        TestDisplayGPIO gpio;
        TestBacklightPWM pwm;
        TestST7789SPI spi{gpio, PIN_DC};

        device::ST7789Config cfg{};
        cfg.panel = device::ST7789_240X240;
        cfg.cs = PIN_CS;
        cfg.dc = PIN_DC;
        device::ST7789 lcd240{spi, gpio, cfg, nullptr, &pwm};
        CHECK(lcd240.init().is_ok());
        CHECK(pwm.running);
        CHECK(std::fabs(pwm.duty - 1.0f) < 1.0e-5f);
        CHECK(lcd240.set_brightness(0.4f).is_ok());
        CHECK(std::fabs(pwm.duty - 0.4f) < 1.0e-5f);
        CHECK(lcd240.set_brightness(0.0f).is_ok());
        CHECK(!pwm.running);

        CHECK(lcd240.set_rotation(device::ST7789Rotation::Deg180).is_ok());
        CHECK_EQ(static_cast<unsigned>(lcd240.offset_x()), 0U);
        CHECK_EQ(static_cast<unsigned>(lcd240.offset_y()), 80U);
        CHECK_EQ(static_cast<unsigned>(spi.last_madctl), 0xC0U);

        CHECK(lcd240.set_rotation(device::ST7789Rotation::Deg270).is_ok());
        CHECK_EQ(static_cast<unsigned>(lcd240.offset_x()), 80U);
        CHECK_EQ(static_cast<unsigned>(lcd240.offset_y()), 0U);
        CHECK_EQ(static_cast<unsigned>(spi.last_madctl), 0xA0U);

        // 135x240 四向偏移
        cfg.panel = device::ST7789_135X240;
        device::ST7789 lcd135{spi, gpio, cfg};
        CHECK(lcd135.init().is_ok());
        CHECK_EQ(static_cast<unsigned>(lcd135.width()), 135U);
        CHECK_EQ(static_cast<unsigned>(lcd135.height()), 240U);
        CHECK_EQ(static_cast<unsigned>(lcd135.offset_x()), 52U);
        CHECK_EQ(static_cast<unsigned>(lcd135.offset_y()), 40U);

        CHECK(lcd135.set_rotation(device::ST7789Rotation::Deg90).is_ok());
        CHECK_EQ(static_cast<unsigned>(lcd135.width()), 240U);
        CHECK_EQ(static_cast<unsigned>(lcd135.height()), 135U);
        CHECK_EQ(static_cast<unsigned>(lcd135.offset_x()), 40U);
        CHECK_EQ(static_cast<unsigned>(lcd135.offset_y()), 53U);
        CHECK(lcd135.set_window(0U, 0U, 9U, 4U).is_ok());
        CHECK_EQ(static_cast<unsigned>(core::decode_u16_be(&spi.last_caset[0])), 40U);
        CHECK_EQ(static_cast<unsigned>(core::decode_u16_be(&spi.last_caset[2])), 49U);
        CHECK_EQ(static_cast<unsigned>(core::decode_u16_be(&spi.last_raset[0])), 53U);
        CHECK_EQ(static_cast<unsigned>(core::decode_u16_be(&spi.last_raset[2])), 57U);

        CHECK(lcd135.set_rotation(device::ST7789Rotation::Deg180).is_ok());
        CHECK_EQ(static_cast<unsigned>(lcd135.offset_x()), 53U);
        CHECK_EQ(static_cast<unsigned>(lcd135.offset_y()), 40U);

        CHECK(lcd135.set_rotation(device::ST7789Rotation::Deg270).is_ok());
        CHECK_EQ(static_cast<unsigned>(lcd135.offset_x()), 40U);
        CHECK_EQ(static_cast<unsigned>(lcd135.offset_y()), 52U);
    }

    // 5. 同步像素推送、几何绘图与中英文彩字渲染
    {
        TestDisplayGPIO gpio;
        TestST7789SPI spi{gpio, PIN_DC};
        spi.clear_gram();

        device::ST7789 lcd{spi, gpio, {device::ST7789_240X240, device::ST7789Rotation::Deg0, PIN_CS, PIN_DC}};
        CHECK(lcd.init().is_ok());

        // push_pixels 主机小端 -> SPI 大端校验
        const std::array<device::Color565, 4> patch{
            device::color565::RED, device::color565::GREEN,
            device::color565::BLUE, device::color565::YELLOW};
        CHECK(lcd.push_pixels(10U, 20U, 2U, 2U, patch).is_ok());
        CHECK_EQ(static_cast<unsigned>(spi.gram_pixel(10U, 20U)), static_cast<unsigned>(device::color565::RED));
        CHECK_EQ(static_cast<unsigned>(spi.gram_pixel(11U, 20U)), static_cast<unsigned>(device::color565::GREEN));
        CHECK_EQ(static_cast<unsigned>(spi.gram_pixel(10U, 21U)), static_cast<unsigned>(device::color565::BLUE));
        CHECK_EQ(static_cast<unsigned>(spi.gram_pixel(11U, 21U)), static_cast<unsigned>(device::color565::YELLOW));

        // 几何绘图: fill_rect / draw_rect / draw_circle / fill_circle / progress_bar
        CHECK(lcd.fill_rect(0, 0, 20, 10, device::color565::CYAN).is_ok());
        CHECK_EQ(static_cast<unsigned>(spi.gram_pixel(5U, 5U)), static_cast<unsigned>(device::color565::CYAN));
        CHECK(lcd.draw_rect(30, 30, 10, 8, device::color565::WHITE).is_ok());
        CHECK_EQ(static_cast<unsigned>(spi.gram_pixel(30U, 30U)), static_cast<unsigned>(device::color565::WHITE));
        CHECK_EQ(static_cast<unsigned>(spi.gram_pixel(39U, 37U)), static_cast<unsigned>(device::color565::WHITE));
        CHECK_EQ(static_cast<unsigned>(spi.gram_pixel(35U, 34U)), 0U);

        CHECK(lcd.draw_circle(60, 60, 5, device::color565::ORANGE).is_ok());
        CHECK_EQ(static_cast<unsigned>(spi.gram_pixel(65U, 60U)), static_cast<unsigned>(device::color565::ORANGE));
        CHECK_EQ(static_cast<unsigned>(spi.gram_pixel(60U, 60U)), 0U);

        CHECK(lcd.fill_circle(80, 60, 4, device::color565::MAGENTA).is_ok());
        CHECK_EQ(static_cast<unsigned>(spi.gram_pixel(80U, 60U)), static_cast<unsigned>(device::color565::MAGENTA));
        CHECK_EQ(static_cast<unsigned>(spi.gram_pixel(84U, 60U)), static_cast<unsigned>(device::color565::MAGENTA));

        CHECK(lcd.draw_progress_bar(0, 80, 22, 6, 0.5f,
                                    device::color565::GREEN, device::color565::DARK_GRAY,
                                    device::color565::WHITE).is_ok());
        CHECK_EQ(static_cast<unsigned>(spi.gram_pixel(0U, 80U)), static_cast<unsigned>(device::color565::WHITE));
        CHECK_EQ(static_cast<unsigned>(spi.gram_pixel(2U, 82U)), static_cast<unsigned>(device::color565::GREEN));
        CHECK_EQ(static_cast<unsigned>(spi.gram_pixel(19U, 82U)), static_cast<unsigned>(device::color565::DARK_GRAY));

        // 英文 FONT_6X8 与中文 UTF-8 FONT_CN_12X12 混排
        spi.clear_gram();
        CHECK(lcd.draw_text(0, 100, "A", device::FONT_6X8,
                            device::color565::WHITE, device::color565::NAVY, true).is_ok());
        CHECK_EQ(static_cast<unsigned>(spi.gram_pixel(0U, 100U)), static_cast<unsigned>(device::color565::NAVY));
        CHECK_EQ(static_cast<unsigned>(spi.gram_pixel(0U, 101U)), static_cast<unsigned>(device::color565::WHITE));

        // "电:5"
        CHECK(lcd.draw_text(0, 120, "\xE7\x94\xB5:5", device::FONT_CN_12X12,
                            device::color565::YELLOW, device::color565::BLACK, true).is_ok());
        bool found_yellow = false;
        for (std::uint16_t y = 120U; y < 132U; ++y)
        {
            for (std::uint16_t x = 0U; x < 12U; ++x)
            {
                if (spi.gram_pixel(x, y) == device::color565::YELLOW)
                {
                    found_yellow = true;
                }
            }
        }
        CHECK(found_yellow);

        // 缺字 U+2603 空心框
        spi.clear_gram();
        std::uint8_t adv = 0U;
        CHECK(lcd.draw_codepoint(0, 0, 0x2603U, device::FONT_CN_12X12,
                                 device::color565::RED, device::color565::BLACK, true, &adv).is_ok());
        CHECK_EQ(static_cast<unsigned>(adv), 12U);
        CHECK_EQ(static_cast<unsigned>(spi.gram_pixel(1U, 1U)), static_cast<unsigned>(device::color565::RED));
        CHECK_EQ(static_cast<unsigned>(spi.gram_pixel(6U, 6U)), static_cast<unsigned>(device::color565::BLACK));
    }

    // 6. 异步分片链式 DMA (push_pixels_be_async 与 push_pixels_async)
    {
        TestDisplayGPIO gpio;
        TestST7789SPI spi{gpio, PIN_DC};
        spi.clear_gram();

        device::ST7789Config cfg{};
        cfg.panel = device::ST7789_240X240;
        cfg.cs = PIN_CS;
        cfg.dc = PIN_DC;
        cfg.max_dma_chunk = 16U;    // 强制分成多片验证链式 DMA
        device::ST7789 lcd{spi, gpio, cfg};
        CHECK(lcd.init().is_ok());
        spi.reset_capture();

        std::array<std::uint8_t, 40U> be_buf{};    // 20 像素 = 40 字节 -> 16 + 16 + 8 三片
        for (std::size_t i = 0U; i < 20U; ++i)
        {
            const device::Color565 c = (i & 1U) == 0U ? device::color565::RED : device::color565::BLUE;
            core::encode_u16_be(&be_buf[i * 2U], c);
        }

        bool done = false;
        bool in_isr_seen = false;
        core::Status done_status{core::StatusCode::Unknown, core::Source::Device};
        struct AsyncCtx
        {
            bool *done;
            bool *in_isr;
            core::Status *st;
        } ctx{&done, &in_isr_seen, &done_status};

        CHECK(lcd.push_pixels_be_async(
            0U, 0U, 10U, 2U, be_buf,
            device::ST7789Completion{[&ctx](bool in_isr, core::Status st) noexcept
                                     {
                                         *ctx.done = true;
                                         *ctx.in_isr = in_isr;
                                         *ctx.st = st;
                                     }}).is_ok());
        CHECK(lcd.is_busy());
        // 在途期间拒绝并发同步/异步
        CHECK_EQ(static_cast<unsigned>(lcd.fill_screen(device::color565::BLACK).code),
                 static_cast<unsigned>(core::StatusCode::Busy));

        // 5 拍窗口命令(CASET cmd/data, RASET cmd/data, RAMWR cmd) + 3 片像素数据 = 8 次完成
        for (int step = 0; step < 8; ++step)
        {
            CHECK(lcd.is_busy());
            CHECK(spi.complete_one(true, core::Ok));
        }
        CHECK(!lcd.is_busy());
        CHECK(done);
        CHECK(in_isr_seen);
        CHECK(done_status.is_ok());
        CHECK_EQ(spi.async_chunks, 3U);
        CHECK_EQ(spi.data_bytes, 40U);
        CHECK_EQ(static_cast<unsigned>(spi.gram_pixel(0U, 0U)), static_cast<unsigned>(device::color565::RED));
        CHECK_EQ(static_cast<unsigned>(spi.gram_pixel(1U, 0U)), static_cast<unsigned>(device::color565::BLUE));
        CHECK_EQ(static_cast<unsigned>(spi.gram_pixel(9U, 1U)), static_cast<unsigned>(device::color565::BLUE));

        // push_pixels_async (主机序交换 + 错误中止)
        std::array<device::Color565, 10U> host_pixels{};
        host_pixels.fill(device::color565::GREEN);
        done = false;
        CHECK(lcd.push_pixels_async(
            0U, 2U, 10U, 1U, host_pixels,
            device::ST7789Completion{[&ctx](bool in_isr, core::Status st) noexcept
                                     {
                                         *ctx.done = true;
                                         *ctx.in_isr = in_isr;
                                         *ctx.st = st;
                                     }}).is_ok());
        // 第 1 拍失败立即结束回调并清 busy
        CHECK(spi.complete_one(true, {core::StatusCode::PlatformError, core::Source::Pal}));
        CHECK(!lcd.is_busy());
        CHECK(done);
        CHECK(!done_status.is_ok());
    }
}

void test_examen_ahrs()
{
    auto near = [](float a, float b, float eps) noexcept -> bool
    {
        return std::fabs(a - b) <= eps;
    };

    auto make_uart_frame = [](std::uint8_t type,
                              std::span<const std::uint8_t> payload) noexcept
    {
        std::array<std::uint8_t, 32> frame{};
        frame[0] = 0x36U;
        frame[1] = 0xAFU;
        frame[2] = type;
        std::copy(payload.begin(), payload.end(), frame.begin() + 3U);
        const std::size_t body_len = 3U + payload.size();
        frame[body_len] = device::ExamenAHRS::compute_crc8({frame.data(), body_len});
        return std::pair<std::array<std::uint8_t, 32>, std::size_t>{frame, body_len + 1U};
    };

    struct ExamenTestUART final : public pal::UARTPort
    {
        core::Status write(const std::uint8_t *bytes, std::size_t size) noexcept override
        {
            if (tx_count < tx.size())
            {
                tx_size[tx_count] = std::min(size, tx[tx_count].size());
                std::copy_n(bytes, tx_size[tx_count], tx[tx_count].begin());
            }
            ++tx_count;
            return core::Ok;
        }

        core::Status write_blocking(const std::uint8_t *bytes, std::size_t size,
                                    core::Duration) noexcept override
        {
            return write(bytes, size);
        }

        std::size_t tx_pending() const noexcept override { return 0U; }

        core::Result<std::size_t> read(std::uint8_t *out, std::size_t capacity) noexcept override
        {
            const std::size_t avail = read_available();
            if (avail == 0U)
            {
                return core::Status{core::StatusCode::NotReady, core::Source::Pal};
            }
            const std::size_t count = std::min(capacity, avail);
            std::copy_n(rx.begin() + rx_pos, count, out);
            rx_pos += count;
            return count;
        }

        core::Result<std::size_t> peek(std::uint8_t *out, std::size_t capacity) const noexcept override
        {
            const std::size_t count = std::min(capacity, read_available());
            std::copy_n(rx.begin() + rx_pos, count, out);
            return count;
        }

        void consume(std::size_t count) noexcept override
        {
            rx_pos = std::min(rx_len, rx_pos + count);
        }

        std::size_t read_available() const noexcept override { return rx_len - rx_pos; }

        void push_rx(std::span<const std::uint8_t> bytes) noexcept
        {
            const std::size_t copy_n = std::min(bytes.size(), rx.size() - rx_len);
            std::copy_n(bytes.data(), copy_n, rx.begin() + rx_len);
            rx_len += copy_n;
        }

        void clear_tx() noexcept { tx_count = 0U; }

        std::array<std::uint8_t, 256> rx{};
        std::size_t rx_pos{0U};
        std::size_t rx_len{0U};
        std::array<std::array<std::uint8_t, 16>, 16> tx{};
        std::array<std::size_t, 16> tx_size{};
        std::size_t tx_count{0U};
    };

    struct ExamenTestCAN final : public pal::CANPort
    {
        core::Status send(const pal::CANFrame &frame, core::Duration) noexcept override
        {
            if (tx_count < tx.size())
            {
                tx[tx_count] = frame;
            }
            ++tx_count;
            return core::Ok;
        }

        core::Result<pal::CANFrame> receive() noexcept override
        {
            return core::Status{core::StatusCode::NotReady, core::Source::Pal};
        }

        bool is_bus_ok() const noexcept override { return true; }

        void clear_tx() noexcept { tx_count = 0U; }

        std::array<pal::CANFrame, 16> tx{};
        std::size_t tx_count{0U};
    };

    auto check_bytes = [](const std::uint8_t *actual, std::size_t actual_len,
                          std::span<const std::uint8_t> expected) noexcept
    {
        CHECK_EQ(actual_len, expected.size());
        for (std::size_t i = 0U; i < std::min(actual_len, expected.size()); ++i)
        {
            CHECK_EQ(static_cast<unsigned>(actual[i]), static_cast<unsigned>(expected[i]));
        }
    };

    // 1. PDF 官方 9 条 CRC8 黄金命令向量
    {
        const std::array<std::uint8_t, 8> g1{0x36, 0xAF, 0x90, 0xA2, 0x80, 0x0C, 0x01, 0x8C};
        const std::array<std::uint8_t, 5> g2{0x36, 0xAF, 0x91, 0x00, 0x04};
        const std::array<std::uint8_t, 5> g3{0x36, 0xAF, 0x91, 0x01, 0x5A};
        const std::array<std::uint8_t, 5> g4{0x36, 0xAF, 0x91, 0x02, 0xB8};
        const std::array<std::uint8_t, 5> g5{0x36, 0xAF, 0x92, 0x01, 0x0F};
        const std::array<std::uint8_t, 6> g6{0x36, 0xAF, 0x94, 0x00, 0x00, 0x54};
        const std::array<std::uint8_t, 5> g7{0x36, 0xAF, 0x96, 0x00, 0x6A};
        const std::array<std::uint8_t, 8> g8{0x36, 0xAF, 0x90, 0xA9, 0x01, 0x00, 0x01, 0x9C};
        const std::array<std::uint8_t, 5> g9{0x36, 0xAF, 0x96, 0xA9, 0x59};

        CHECK_EQ(static_cast<unsigned>(device::ExamenAHRS::compute_crc8({g1.data(), 7U})), 0x8CU);
        CHECK_EQ(static_cast<unsigned>(device::ExamenAHRS::compute_crc8({g2.data(), 4U})), 0x04U);
        CHECK_EQ(static_cast<unsigned>(device::ExamenAHRS::compute_crc8({g3.data(), 4U})), 0x5AU);
        CHECK_EQ(static_cast<unsigned>(device::ExamenAHRS::compute_crc8({g4.data(), 4U})), 0xB8U);
        CHECK_EQ(static_cast<unsigned>(device::ExamenAHRS::compute_crc8({g5.data(), 4U})), 0x0FU);
        CHECK_EQ(static_cast<unsigned>(device::ExamenAHRS::compute_crc8({g6.data(), 5U})), 0x54U);
        CHECK_EQ(static_cast<unsigned>(device::ExamenAHRS::compute_crc8({g7.data(), 4U})), 0x6AU);
        CHECK_EQ(static_cast<unsigned>(device::ExamenAHRS::compute_crc8({g8.data(), 7U})), 0x9CU);
        CHECK_EQ(static_cast<unsigned>(device::ExamenAHRS::compute_crc8({g9.data(), 4U})), 0x59U);

        ExamenTestUART uart;
        device::ExamenAHRSConfig cfg{};
        cfg.subscribe.gyro = true;
        cfg.subscribe.gyro_hz = 3200U;
        cfg.subscribe.accel = false;
        cfg.subscribe.euler = false;
        cfg.subscribe.quaternion = false;
        cfg.subscribe.temperature = false;
        cfg.subscribe.cpu = false;
        cfg.subscribe.diagnostics = true;
        cfg.subscribe.clear_before_subscribe = true;

        device::ExamenAHRS imu{uart, cfg};
        CHECK(!imu.is_initialized());
        CHECK(imu.init().is_ok());
        CHECK(imu.is_initialized());
        // clear -> Gyro -> Diagnostics -> Start
        CHECK_EQ(uart.tx_count, 4U);
        check_bytes(uart.tx[0].data(), uart.tx_size[0], g4);
        check_bytes(uart.tx[1].data(), uart.tx_size[1], g1);
        check_bytes(uart.tx[2].data(), uart.tx_size[2], g8);
        check_bytes(uart.tx[3].data(), uart.tx_size[3], g3);

        uart.clear_tx();
        CHECK(imu.set_stream_mode(device::ExamenAHRSStreamMode::StopKeep).is_ok());
        CHECK(imu.request_reset().is_ok());
        CHECK(imu.set_yaw(0.0f).is_ok());
        CHECK(imu.query_allocation(device::ExamenAHRSDataType::All).is_ok());
        CHECK(imu.query_allocation(device::ExamenAHRSDataType::Diagnostics).is_ok());
        CHECK_EQ(uart.tx_count, 5U);
        check_bytes(uart.tx[0].data(), uart.tx_size[0], g2);
        check_bytes(uart.tx[1].data(), uart.tx_size[1], g5);
        check_bytes(uart.tx[2].data(), uart.tx_size[2], g6);
        check_bytes(uart.tx[3].data(), uart.tx_size[3], g7);
        check_bytes(uart.tx[4].data(), uart.tx_size[4], g9);
    }

    // 2. UART 全帧解析、连续 0x36 重同步、CRC 拒绝与诊断/确认帧
    {
        ExamenTestUART uart;
        device::ExamenAHRSConfig cfg{};
        cfg.subscribe.accel = true;
        cfg.subscribe.accel_hz = 500U;
        cfg.subscribe.gyro = true;
        cfg.subscribe.gyro_hz = 1000U;
        cfg.subscribe.quaternion = false;
        device::ExamenAHRS imu{uart, cfg};
        CHECK(imu.init().is_ok());
        // 严格顺序: Gyro 必须先于 Accel,最后 Start
        CHECK_EQ(uart.tx_count, 3U);
        CHECK_EQ(static_cast<unsigned>(uart.tx[0][2]), 0x90U);
        CHECK_EQ(static_cast<unsigned>(uart.tx[0][3]), 0xA2U);
        CHECK_EQ(static_cast<unsigned>(uart.tx[1][2]), 0x90U);
        CHECK_EQ(static_cast<unsigned>(uart.tx[1][3]), 0xA1U);
        CHECK_EQ(static_cast<unsigned>(uart.tx[2][2]), 0x91U);
        CHECK_EQ(static_cast<unsigned>(uart.tx[2][3]), 0x01U);

        const core::TimePoint t0{core::ms{100}};
        CHECK(!imu.is_online(t0));

        // 0xA1 Accel + 前置 0x36 干扰(验证 0x36 0x36 0xAF 重同步)
        const std::array<std::uint8_t, 6> accel_payload{0x64, 0x00, 0xCE, 0xFF, 0xD5, 0x03};    // 1.00, -0.50, 9.81 m/s^2
        const auto [a1_buf, a1_len] = make_uart_frame(0xA1U, accel_payload);
        const std::uint8_t noise = 0x36U;
        uart.push_rx({&noise, 1U});
        uart.push_rx({a1_buf.data(), a1_len});
        CHECK(imu.poll(t0));
        CHECK(imu.is_online(t0));
        CHECK(near(imu.state().accel_mps2[0], 1.00f, 1e-4f));
        CHECK(near(imu.state().accel_mps2[1], -0.50f, 1e-4f));
        CHECK(near(imu.state().accel_mps2[2], 9.81f, 1e-4f));

        // 错 CRC 拒收并计 bad_frame_count
        auto bad_a1 = a1_buf;
        bad_a1[a1_len - 1U] ^= 0xFFU;
        CHECK(!imu.feed_bytes({bad_a1.data(), a1_len}, t0));
        CHECK_EQ(imu.bad_frame_count(), 1U);

        // 0xA2 Gyro: 使用 PDF 示例 D2 04 00 00 = 1234 -> 1.234 deg/s
        const std::array<std::uint8_t, 12> gyro_payload{
            0xD2, 0x04, 0x00, 0x00,
            0x00, 0xFC, 0xFF, 0xFF,    // -1024 -> -1.024 deg/s
            0x20, 0x4E, 0x00, 0x00};   // 20000 -> 20.000 deg/s
        const auto [a2_buf, a2_len] = make_uart_frame(0xA2U, gyro_payload);
        CHECK(imu.feed_bytes({a2_buf.data(), a2_len}, core::TimePoint{core::ms{110}}));
        CHECK(near(imu.state().gyro_dps[0], 1.234f, 1e-4f));
        CHECK(near(imu.state().gyro_dps[1], -1.024f, 1e-4f));
        CHECK(near(imu.state().gyro_dps[2], 20.0f, 1e-4f));
        CHECK(near(imu.state().gyro_radps[0], 1.234f * (core::PI / 180.0f), 1e-5f));

        // 0xA3 Euler: 12.34, -5.67, 179.99 deg
        const std::array<std::uint8_t, 6> euler_payload{0xD2, 0x04, 0xC9, 0xFD, 0x4F, 0x46};
        const auto [a3_buf, a3_len] = make_uart_frame(0xA3U, euler_payload);
        CHECK(imu.feed_bytes({a3_buf.data(), a3_len}, core::TimePoint{core::ms{120}}));
        CHECK(near(imu.state().roll_deg, 12.34f, 1e-3f));
        CHECK(near(imu.state().pitch_deg, -5.67f, 1e-3f));
        CHECK(near(imu.state().yaw_deg, 179.99f, 1e-3f));
        CHECK(near(imu.state().yaw_rad, 179.99f * (core::PI / 180.0f), 1e-4f));

        // 0xA4 Quaternion (非单位长度测试归一化): w=10000, x=0, y=10000, z=0 -> (sqrt(0.5), 0, sqrt(0.5), 0)
        std::array<std::uint8_t, 8> quat_payload{};
        core::encode_i16_le(&quat_payload[0], 10000);
        core::encode_i16_le(&quat_payload[2], 0);
        core::encode_i16_le(&quat_payload[4], 10000);
        core::encode_i16_le(&quat_payload[6], 0);
        const auto [a4_buf, a4_len] = make_uart_frame(0xA4U, quat_payload);
        CHECK(imu.feed_bytes({a4_buf.data(), a4_len}, core::TimePoint{core::ms{130}}));
        const float expected_q = std::sqrt(0.5f);
        CHECK(near(imu.state().quaternion[0], expected_q, 1e-4f));
        CHECK(near(imu.state().quaternion[1], 0.0f, 1e-4f));
        CHECK(near(imu.state().quaternion[2], expected_q, 1e-4f));
        CHECK(near(imu.state().quaternion[3], 0.0f, 1e-4f));

        // 0xA5 Temp: 有效 ICM/XV 以及 XV=-32768 (无效)
        std::array<std::uint8_t, 4> temp_payload{};
        core::encode_i16_le(&temp_payload[0], 3525);
        core::encode_i16_le(&temp_payload[2], 2810);
        const auto [a5_ok_buf, a5_ok_len] = make_uart_frame(0xA5U, temp_payload);
        CHECK(imu.feed_bytes({a5_ok_buf.data(), a5_ok_len}, core::TimePoint{core::ms{140}}));
        CHECK(imu.state().xv_temp_valid);
        CHECK(near(imu.state().temperature_icm_c, 35.25f, 1e-3f));
        CHECK(near(imu.state().temperature_xv_c, 28.10f, 1e-3f));

        core::encode_i16_le(&temp_payload[2], static_cast<std::int16_t>(-32768));
        const auto [a5_inv_buf, a5_inv_len] = make_uart_frame(0xA5U, temp_payload);
        CHECK(imu.feed_bytes({a5_inv_buf.data(), a5_inv_len}, core::TimePoint{core::ms{145}}));
        CHECK(!imu.state().xv_temp_valid);

        // 0xA8 CPU: 42.3%
        std::array<std::uint8_t, 2> cpu_payload{};
        core::encode_u16_le(&cpu_payload[0], 423U);
        const auto [a8_buf, a8_len] = make_uart_frame(0xA8U, cpu_payload);
        CHECK(imu.feed_bytes({a8_buf.data(), a8_len}, core::TimePoint{core::ms{150}}));
        CHECK(near(imu.state().cpu_usage_pct, 42.3f, 1e-3f));

        // 0xA9 Diagnostics
        std::array<std::uint8_t, 24> diag_payload{};
        diag_payload[0] = 1U;
        diag_payload[1] = 0x03U;    // rate_valid | xv_disabled
        core::encode_u16_le(&diag_payload[2], 3200U);
        core::encode_u16_le(&diag_payload[4], 3198U);
        core::encode_u16_le(&diag_payload[6], 0U);
        core::encode_u32_le(&diag_payload[8], 12U);
        core::encode_u32_le(&diag_payload[12], 3U);
        core::encode_u32_le(&diag_payload[16], 4U);
        core::encode_u32_le(&diag_payload[20], 5U);
        const auto [a9_buf, a9_len] = make_uart_frame(0xA9U, diag_payload);
        CHECK(imu.feed_bytes({a9_buf.data(), a9_len}, core::TimePoint{core::ms{160}}));
        const auto diag = imu.diagnostics();
        CHECK_EQ(static_cast<unsigned>(diag.version), 1U);
        CHECK(diag.rate_valid);
        CHECK(diag.xv_disabled);
        CHECK_EQ(static_cast<unsigned>(diag.icm_rate_hz), 3200U);
        CHECK_EQ(static_cast<unsigned>(diag.processed_rate_hz), 3198U);
        CHECK_EQ(diag.dropped_frames, 12U);
        CHECK_EQ(diag.icm_queue_overflow_count, 3U);
        CHECK_EQ(diag.xv_queue_overflow_count, 4U);
        CHECK_EQ(diag.usb_sample_drop_count, 5U);

        // 0x93 Reset ack, 0x95 Yaw ack, 0x97 Alloc ack
        const std::array<std::uint8_t, 1> rst_payload{0x01U};
        const auto [r93_buf, r93_len] = make_uart_frame(0x93U, rst_payload);
        CHECK(imu.feed_bytes({r93_buf.data(), r93_len}, core::TimePoint{core::ms{165}}));
        CHECK_EQ(imu.reset_ack_count(), 1U);

        std::array<std::uint8_t, 2> yaw_ack_payload{};
        core::encode_i16_le(&yaw_ack_payload[0], -4550);
        const auto [r95_buf, r95_len] = make_uart_frame(0x95U, yaw_ack_payload);
        CHECK(imu.feed_bytes({r95_buf.data(), r95_len}, core::TimePoint{core::ms{170}}));
        CHECK(near(imu.last_yaw_ack().yaw_deg, -45.50f, 1e-3f));

        std::array<std::uint8_t, 7> alloc_payload{};
        alloc_payload[0] = 0xA2U;
        core::encode_u16_le(&alloc_payload[1], 3200U);
        core::encode_u16_le(&alloc_payload[3], 1000U);
        alloc_payload[5] = static_cast<std::uint8_t>(0x01U | 0x02U | 0x04U | (2U << 5U));
        alloc_payload[6] = 1U;
        const auto [r97_buf, r97_len] = make_uart_frame(0x97U, alloc_payload);
        CHECK(imu.feed_bytes({r97_buf.data(), r97_len}, core::TimePoint{core::ms{175}}));
        const auto alloc = imu.last_allocation();
        CHECK_EQ(static_cast<unsigned>(alloc.type), 0xA2U);
        CHECK_EQ(static_cast<unsigned>(alloc.requested_hz), 3200U);
        CHECK_EQ(static_cast<unsigned>(alloc.allocated_hz), 1000U);
        CHECK(alloc.enabled);
        CHECK(alloc.primary);
        CHECK(alloc.downshifted);
        CHECK_EQ(static_cast<unsigned>(alloc.reject_reason),
                 static_cast<unsigned>(device::ExamenAHRSRejectReason::BandwidthExceeded));
        CHECK_EQ(static_cast<unsigned>(alloc.order), 1U);
    }

    // 3. CAN 模式:初始化命令、CANRouter 分发、56 位位域解码、MotionSample 与超时
    {
        ExamenTestCAN can;
        device::ExamenAHRSConfig cfg{};
        cfg.subscribe.gyro = true;
        cfg.subscribe.gyro_hz = 3200U;
        cfg.subscribe.accel = false;
        cfg.subscribe.euler = false;
        cfg.subscribe.quaternion = false;
        cfg.online_timeout = core::ms{50};
        device::ExamenAHRS imu{can, cfg};
        CHECK(imu.init().is_ok());
        CHECK_EQ(can.tx_count, 2U);
        CHECK_EQ(can.tx[0].id.value, 0x360U);
        CHECK_EQ(static_cast<unsigned>(can.tx[0].size), 5U);
        CHECK_EQ(static_cast<unsigned>(can.tx[0].data[0]), 0x90U);
        CHECK_EQ(static_cast<unsigned>(can.tx[0].data[1]), 0xA2U);
        CHECK_EQ(static_cast<unsigned>(can.tx[0].data[2]), 0x80U);
        CHECK_EQ(static_cast<unsigned>(can.tx[0].data[3]), 0x0CU);
        CHECK_EQ(static_cast<unsigned>(can.tx[0].data[4]), 0x01U);
        CHECK_EQ(can.tx[1].id.value, 0x360U);
        CHECK_EQ(static_cast<unsigned>(can.tx[1].size), 2U);
        CHECK_EQ(static_cast<unsigned>(can.tx[1].data[0]), 0x91U);
        CHECK_EQ(static_cast<unsigned>(can.tx[1].data[1]), 0x01U);

        core::TimePoint now{core::ms{200}};
        device::CANRouter router{core::Callback<core::TimePoint() noexcept>{
            [&now]() noexcept { return now; }}};
        CHECK(router.add(pal::CANId{0x361U, false}, imu).is_ok());

        // CAN A1 Accel
        pal::CANFrame f_a1{};
        f_a1.id = {0x361U, false};
        f_a1.size = 7U;
        f_a1.data[0] = 0xA1U;
        core::encode_i16_le(&f_a1.data[1], -123);
        core::encode_i16_le(&f_a1.data[3], 456);
        core::encode_i16_le(&f_a1.data[5], 981);
        CHECK(router.dispatch(f_a1));

        // CAN A2 Gyro: 18/19/19 位有符号 (X=-10.0 dps -> -320, Y=20.5 dps -> 1312, Z=-30.25 dps -> -1936)
        const std::uint64_t gx = static_cast<std::uint64_t>(static_cast<std::int64_t>(-320)) & 0x3FFFFULL;
        const std::uint64_t gy = static_cast<std::uint64_t>(static_cast<std::int64_t>(1312)) & 0x7FFFFULL;
        const std::uint64_t gz = static_cast<std::uint64_t>(static_cast<std::int64_t>(-1936)) & 0x7FFFFULL;
        const std::uint64_t packed_gyro = gx | (gy << 18U) | (gz << 37U);
        pal::CANFrame f_a2{};
        f_a2.id = {0x361U, false};
        f_a2.size = 8U;
        f_a2.data[0] = 0xA2U;
        for (std::size_t i = 0U; i < 7U; ++i)
        {
            f_a2.data[1U + i] = static_cast<std::uint8_t>((packed_gyro >> (8U * i)) & 0xFFU);
        }
        now = core::TimePoint{core::ms{205}};
        CHECK(router.dispatch(f_a2));
        CHECK(near(imu.state().gyro_dps[0], -10.0f, 1e-4f));
        CHECK(near(imu.state().gyro_dps[1], 20.5f, 1e-4f));
        CHECK(near(imu.state().gyro_dps[2], -30.25f, 1e-4f));

        // CAN A4 Quaternion: 4 x 14-bit signed (w=4096, x=-4096, y=0, z=0 -> 1/sqrt(2), -1/sqrt(2), 0, 0)
        const std::uint64_t qw = static_cast<std::uint64_t>(static_cast<std::int64_t>(4096)) & 0x3FFFULL;
        const std::uint64_t qx = static_cast<std::uint64_t>(static_cast<std::int64_t>(-4096)) & 0x3FFFULL;
        const std::uint64_t packed_quat = qw | (qx << 14U);
        pal::CANFrame f_a4{};
        f_a4.id = {0x361U, false};
        f_a4.size = 8U;
        f_a4.data[0] = 0xA4U;
        for (std::size_t i = 0U; i < 7U; ++i)
        {
            f_a4.data[1U + i] = static_cast<std::uint8_t>((packed_quat >> (8U * i)) & 0xFFU);
        }
        CHECK(router.dispatch(f_a4));
        CHECK(near(imu.state().quaternion[0], std::sqrt(0.5f), 1e-4f));
        CHECK(near(imu.state().quaternion[1], -std::sqrt(0.5f), 1e-4f));

        // CAN A5 Temp with XV invalid (-32768)
        pal::CANFrame f_a5{};
        f_a5.id = {0x361U, false};
        f_a5.size = 5U;
        f_a5.data[0] = 0xA5U;
        core::encode_i16_le(&f_a5.data[1], 4000);
        core::encode_i16_le(&f_a5.data[3], static_cast<std::int16_t>(-32768));
        CHECK(router.dispatch(f_a5));
        CHECK(!imu.state().xv_temp_valid);
        CHECK(near(imu.state().temperature_icm_c, 40.0f, 1e-3f));

        // CAN A9 必须被拒收并计数
        pal::CANFrame f_a9{};
        f_a9.id = {0x361U, false};
        f_a9.size = 8U;
        f_a9.data[0] = 0xA9U;
        CHECK(!imu.feed(f_a9, now));
        CHECK_EQ(imu.bad_frame_count(), 1U);

        // CAN A3, A8, 0x93, 0x95, 0x97
        pal::CANFrame f_a3{};
        f_a3.id = {0x361U, false};
        f_a3.size = 7U;
        f_a3.data[0] = 0xA3U;
        core::encode_i16_le(&f_a3.data[1], 100);
        core::encode_i16_le(&f_a3.data[3], -200);
        core::encode_i16_le(&f_a3.data[5], 300);
        CHECK(imu.feed(f_a3, now));
        CHECK(near(imu.state().yaw_deg, 3.0f, 1e-3f));

        pal::CANFrame f_a8{};
        f_a8.id = {0x361U, false};
        f_a8.size = 3U;
        f_a8.data[0] = 0xA8U;
        core::encode_u16_le(&f_a8.data[1], 155U);
        CHECK(imu.feed(f_a8, now));
        CHECK(near(imu.state().cpu_usage_pct, 15.5f, 1e-3f));

        pal::CANFrame f_93{};
        f_93.id = {0x361U, false};
        f_93.size = 2U;
        f_93.data[0] = 0x93U;
        f_93.data[1] = 0x01U;
        CHECK(imu.feed(f_93, now));
        CHECK_EQ(imu.reset_ack_count(), 1U);

        pal::CANFrame f_95{};
        f_95.id = {0x361U, false};
        f_95.size = 3U;
        f_95.data[0] = 0x95U;
        core::encode_i16_le(&f_95.data[1], 9000);
        CHECK(imu.feed(f_95, now));
        CHECK(near(imu.last_yaw_ack().yaw_deg, 90.0f, 1e-3f));

        pal::CANFrame f_97{};
        f_97.id = {0x361U, false};
        f_97.size = 8U;
        f_97.data[0] = 0x97U;
        f_97.data[1] = 0xA1U;
        core::encode_u16_le(&f_97.data[2], 500U);
        core::encode_u16_le(&f_97.data[4], 500U);
        f_97.data[6] = 0x01U;
        f_97.data[7] = 2U;
        CHECK(imu.feed(f_97, now));
        CHECK_EQ(static_cast<unsigned>(imu.last_allocation().allocated_hz), 500U);

        // MotionSample 与离线超时
        const auto ms = imu.to_motion_sample();
        CHECK(ms.is_valid);
        CHECK(device::has(ms.fresh, device::MotionChannels::Accel));
        CHECK(device::has(ms.fresh, device::MotionChannels::Gyro));
        CHECK(near(ms.accel[0].mps2, -1.23f, 1e-3f));
        CHECK(near(ms.gyro[1].radps, 20.5f * (core::PI / 180.0f), 1e-4f));
        CHECK(near(ms.temperature.cel, 40.0f, 1e-3f));
        CHECK(imu.is_online(core::TimePoint{core::ms{250}}));
        CHECK(!imu.is_online(core::TimePoint{core::ms{260}}));
    }

    // 4. 配置与命令参数校验
    {
        ExamenTestCAN can;
        device::ExamenAHRSConfig bad_diag{};
        bad_diag.subscribe.diagnostics = true;
        device::ExamenAHRS imu_diag{can, bad_diag};
        CHECK_EQ(imu_diag.init().code, core::StatusCode::Unsupported);
        CHECK_EQ(can.tx_count, 0U);

        device::ExamenAHRS imu{can};
        CHECK_EQ(imu.subscribe(device::ExamenAHRSDataType::Gyro, 0U, true).code,
                 core::StatusCode::OutOfRange);
        CHECK_EQ(imu.subscribe(device::ExamenAHRSDataType::Gyro, 3201U, true).code,
                 core::StatusCode::OutOfRange);
        CHECK_EQ(imu.subscribe(device::ExamenAHRSDataType::Temperature, 1001U, true).code,
                 core::StatusCode::OutOfRange);
        CHECK_EQ(imu.subscribe(device::ExamenAHRSDataType::Diagnostics, 1U, true).code,
                 core::StatusCode::Unsupported);
        CHECK_EQ(imu.query_allocation(device::ExamenAHRSDataType::Diagnostics).code,
                 core::StatusCode::Unsupported);
        CHECK_EQ(imu.set_yaw(std::numeric_limits<float>::quiet_NaN()).code,
                 core::StatusCode::InvalidArgument);

        // set_yaw(-PI) 应当回绕至 +180.00 deg (18000)
        CHECK(imu.set_yaw(-core::PI).is_ok());
        CHECK_EQ(can.tx_count, 1U);
        CHECK_EQ(static_cast<unsigned>(can.tx[0].data[0]), 0x94U);
        CHECK_EQ(static_cast<int>(core::decode_i16_le(&can.tx[0].data[1])), 18000);
    }
}

int main()
{
    TEST_SECTION("DBUS");
    test_dbus();
    TEST_SECTION("CAN router");
    test_can_router();
    TEST_SECTION("CAN event model");
    test_can_event_model();
    TEST_SECTION("port lifecycle");
    test_port_lifecycle();
    TEST_SECTION("IMU collector");
    test_motion_collector();
    TEST_SECTION("ICM45686 async");
    test_icm45686_async();
    TEST_SECTION("BMI088 async");
    test_bmi088_async();
    TEST_SECTION("MCP25625");
    test_mcp25625();
    TEST_SECTION("WS2812");
    test_ws2812_spi();
    test_ws2812_pwm();
    TEST_SECTION("TOFSense CAN");
    test_tof_can();
    TEST_SECTION("TOFSense UART");
    test_tof_uart();
    TEST_SECTION("DJI torque / MIT");
    test_dji_torque();
    TEST_SECTION("RoboStride / EL05 frame");
    test_robostride_layout();
    TEST_SECTION("Motor enable contract");
    test_motor_enable_contract();
    TEST_SECTION("Unitree timeout protection");
    test_unitree_protection();
    TEST_SECTION("HKUSTPowerBoard");
    test_hkust_power_board();
    TEST_SECTION("MonoOLED");
    test_mono_oled();
    TEST_SECTION("INA226");
    test_ina226();
    TEST_SECTION("Fonts & UTF-8");
    test_fonts_and_utf8();
    TEST_SECTION("ST7789");
    test_st7789();
    TEST_SECTION("ExamenAHRS");
    test_examen_ahrs();
    return thmtest::summary();
}
