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
#include "Actuator/ws2812.hpp"
#include "Comm/can_router.hpp"
#include "Comm/mcp25625.hpp"
#include "Input/rc.hpp"
#include "Motor/dji_motor.hpp"
#include "Motor/robostride_motor.hpp"
#include "Motor/unitree_servo.hpp"
#include "Ports/flash.hpp"
#include "Range/tof_sense.hpp"
#include "event_hook.hpp"
#include "test_check.hpp"
#include <algorithm>
#include <array>
#include <chrono>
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
    void delay_us(std::uint32_t us) noexcept override
    {
        current += core::Duration{us};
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
                segment.rx[1] = static_cast<std::uint8_t>((regs[0x2C] & 3U) | (tx_busy ? 4U : 0U));
                return core::Ok;
            case 0x81:    // RTS TXB0
                tx_busy = true;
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
    bool tx_busy{};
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
    CHECK_EQ(can.send(frame, core::Duration{-1}).code, InvalidArgument);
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
    std::array<std::uint8_t, 352> bytes{};
    std::size_t length{};
};

void test_ws2812_spi()
{
    LedSPI spi;
    device::WS2812SPI strip{spi, 6'000'000U, 8U};
    CHECK_EQ(strip.init().code, core::StatusCode::Ok);
    strip.set_pixel(7U, 0U, 0x80U, 0U);
    CHECK_EQ(strip.show().code, core::StatusCode::Ok);
    CHECK_EQ(spi.length, 286U);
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
    std::array<float, 352> values{};
    std::size_t length{};
};

void test_ws2812_pwm()
{
    LedPWM pwm;
    device::WS2812PWM strip{pwm, 8U};
    CHECK_EQ(strip.init().code, core::StatusCode::Ok);
    strip.set_pixel(7U, 0U, 0x80U, 0U);
    CHECK_EQ(strip.show().code, core::StatusCode::Ok);
    CHECK_EQ(pwm.length, 272U);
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

    core::Status send(const pal::CANFrame &frame, core::Duration) noexcept override
    {
        last = frame;
        has_last = true;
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

    std::array<std::uint8_t, 16> frame{};
    frame[0] = 0x57U;
    frame[1] = 0x00U;
    frame[2] = 0x01U;
    frame[8] = 0xD0U;    // 2000 mm
    frame[9] = 0x07U;
    frame[13] = 0x10U;    // 信号 16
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

    // 校验错:拒绝,并计入坏帧
    uart.position_reset();
    uart.data[15] = static_cast<std::uint8_t>(sum + 1U);
    uart.length = 16U;
    CHECK(!tof.poll(now));
    CHECK_EQ(tof.bad_frame_count(), 1U);
    CHECK_EQ(tof.sample_version(), 1U);

    // 超出量程:收到帧但数据无效
    uart.position_reset();
    uart.data[15] = sum;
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

    // RS04 量程不同:120 Nm 与 15 rad/s。60 Nm → (60+120)/240*65535 = 49151
    device::RoboStrideMotorConfig rs04{};
    rs04.torque_max_nm = 120.0f;
    rs04.velocity_max_radps = 15.0f;
    rs04.kp_max = 5000.0f;
    rs04.kd_max = 100.0f;
    device::RoboStrideMotor rs{can, rs04};
    CHECK(rs.set_torque(core::Nm{60.0f}));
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
    TEST_SECTION("Unitree timeout protection");
    test_unitree_protection();
    return thmtest::summary();
}
