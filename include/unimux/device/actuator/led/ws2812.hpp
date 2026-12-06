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
 * @brief unimux 库文件:include/unimux/device/actuator/led/ws2812.hpp
================================================================================
 */
#pragma once
#include "unimux/core/status.hpp"
#include "unimux/core/time.hpp"
#include "unimux/pal/ports/pwm.hpp"
#include "unimux/pal/ports/spi.hpp"
#include <cstdint>
#include <span>

namespace unimux::device
{
// WS2812 像素缓存与 GRB 位序,SPI 和 PWM 两个后端共用。
// 只负责"存了什么颜色、按什么顺序展开",不涉及传输细节。
class WS2812Pattern
{
public:
    static constexpr std::uint8_t LED_MAX = 8U;
    static constexpr std::uint8_t BITS_PER_LED = 24U;

    explicit constexpr WS2812Pattern(std::uint8_t led_count) noexcept
        : led_count_{led_count}
    {
    }

    [[nodiscard]] constexpr bool is_valid() const noexcept
    {
        return led_count_ > 0U && led_count_ <= LED_MAX;
    }

    [[nodiscard]] constexpr std::uint8_t led_count() const noexcept
    {
        return led_count_;
    }

    [[nodiscard]] constexpr std::uint16_t bit_count() const noexcept
    {
        return static_cast<std::uint16_t>(led_count_) * BITS_PER_LED;
    }

    void set_pixel(std::uint8_t index, std::uint8_t r, std::uint8_t g, std::uint8_t b) noexcept
    {
        if (index >= LED_MAX || index >= led_count_)
        {
            return;
        }
        colors_[index][0] = r;
        colors_[index][1] = g;
        colors_[index][2] = b;
    }

    void set_all(std::uint8_t r, std::uint8_t g, std::uint8_t b) noexcept
    {
        for (std::uint8_t led = 0U; led < LED_MAX && led < led_count_; ++led)
        {
            set_pixel(led, r, g, b);
        }
    }

    void clear() noexcept
    {
        set_all(0U, 0U, 0U);
    }

    // 按 GRB 顺序逐位回调,true 表示 1 码。
    template <typename Emit>
    void visit_bits(Emit emit) const noexcept
    {
        for (std::uint8_t led = 0U; led < led_count_; ++led)
        {
            const std::uint8_t grb[3] = {colors_[led][1], colors_[led][0], colors_[led][2]};
            for (std::uint8_t byte = 0U; byte < 3U; ++byte)
            {
                for (std::uint8_t bit = 0U; bit < 8U; ++bit)
                {
                    emit((grb[byte] & static_cast<std::uint8_t>(0x80U >> bit)) != 0U);
                }
            }
        }
    }

private:
    std::uint8_t led_count_{0U};
    std::uint8_t colors_[LED_MAX][3]{};
};

// WS2812/WS2812B,SPI 编码后端。每个 WS 位占一个 SPI 字节。
// 要求 SPI 时钟 6 MHz、8 bit、MSB first,数据线接 MOSI,不使用片选。
class WS2812SPI
{
public:
    static constexpr std::uint8_t LED_MAX = WS2812Pattern::LED_MAX;
    static constexpr std::uint8_t BITS_PER_LED = WS2812Pattern::BITS_PER_LED;
    static constexpr std::uint16_t RESET_SLOTS = 160U;

    WS2812SPI(pal::SPIPort &spi, std::uint32_t spi_baud_hz, std::uint8_t led_count) noexcept
        : spi_{spi}, spi_baud_hz_{spi_baud_hz}, pattern_{led_count}
    {
    }

    WS2812SPI(const WS2812SPI &) = delete;
    WS2812SPI &operator=(const WS2812SPI &) = delete;

    // 按 SPI 波特率计算 0/1 码模板。
    // 灯数或波特率非法、波特率凑不出合规时序返回 InvalidArgument;
    // 复位槽位或发送缓冲放不下返回 Overflow。
    [[nodiscard]] core::Status init() noexcept
    {
        using core::Source;
        using core::StatusCode;

        if (!pattern_.is_valid() || spi_baud_hz_ == 0U)
        {
            return {StatusCode::InvalidArgument, Source::Device};
        }

        const float bit_seconds = 1.0f / static_cast<float>(spi_baud_hz_);
        const auto zero_bits = static_cast<std::uint32_t>(T0H_SECONDS / bit_seconds + 0.5f);
        const auto one_bits = static_cast<std::uint32_t>(T1H_SECONDS / bit_seconds + 0.5f);
        constexpr float MIN_BIT_PERIOD_SECONDS = 1.10e-6f;
        constexpr float MAX_BIT_PERIOD_SECONDS = 1.40e-6f;
        const float period_seconds = 8.0f * bit_seconds;
        if (zero_bits == 0U || one_bits <= zero_bits || one_bits > 7U ||
            period_seconds < MIN_BIT_PERIOD_SECONDS || period_seconds > MAX_BIT_PERIOD_SECONDS)
        {
            return {StatusCode::InvalidArgument, Source::Device};
        }

        const auto reset_bytes = static_cast<std::uint32_t>(RESET_SECONDS / period_seconds) + 1U;
        if (reset_bytes > RESET_SLOTS)
        {
            return {StatusCode::Overflow, Source::Device};
        }

        // 每个 SPI 字节的首位保持为低电平。
        zero_frame_ = encode_high_bits(zero_bits);
        one_frame_ = encode_high_bits(one_bits);

        spi_length_ = static_cast<std::uint16_t>(pattern_.bit_count() + reset_bytes);
        if (spi_length_ > sizeof(buffer_))
        {
            return {StatusCode::Overflow, Source::Device};
        }
        for (std::uint16_t index = 0U; index < spi_length_; ++index)
        {
            buffer_[index] = 0U;
        }
        clear();
        return core::Ok;
    }

    // 编码并阻塞发送一帧,包含帧尾复位低电平。
    // init 未成功返回 NotInitialized;否则原样返回 SPI 发送状态。
    [[nodiscard]] core::Status show(core::Duration timeout = core::ms{5}) noexcept
    {
        if (spi_length_ == 0U)
        {
            return {core::StatusCode::NotInitialized, core::Source::Device};
        }

        encode();
        return spi_.write(nullptr, {buffer_, spi_length_}, timeout);
    }

    void set_pixel(std::uint8_t index, std::uint8_t r, std::uint8_t g, std::uint8_t b) noexcept
    {
        pattern_.set_pixel(index, r, g, b);
    }

    void set_all(std::uint8_t r, std::uint8_t g, std::uint8_t b) noexcept
    {
        pattern_.set_all(r, g, b);
    }

    void clear() noexcept
    {
        pattern_.clear();
    }

private:
    static constexpr float T0H_SECONDS = 0.4e-6f;
    static constexpr float T1H_SECONDS = 0.8e-6f;
    static constexpr float RESET_SECONDS = 125.0e-6f;

    // 高电平占前 bits 位的字节模板。
    static constexpr std::uint8_t encode_high_bits(std::uint32_t bits) noexcept
    {
        return static_cast<std::uint8_t>(static_cast<std::uint8_t>(0xFFU << (8U - bits)) >> 1U);
    }

    void encode() noexcept
    {
        std::uint16_t index = 0U;
        pattern_.visit_bits(
            [&](bool is_one)
            {
                buffer_[index] = is_one ? one_frame_ : zero_frame_;
                ++index;
            });
        while (index < spi_length_)
        {
            buffer_[index] = 0U;
            ++index;
        }
    }

    pal::SPIPort &spi_;
    std::uint32_t spi_baud_hz_;
    WS2812Pattern pattern_;
    std::uint8_t zero_frame_{0U};
    std::uint8_t one_frame_{0U};
    std::uint16_t spi_length_{0U};
    std::uint8_t buffer_[LED_MAX * BITS_PER_LED + RESET_SLOTS]{};
};

// WS2812/WS2812B,PWM + DMA 后端。
// 定时器须配置为 800 kHz(周期 1.25 us),0 码占空比取 30%、1 码取 60%,
// 每位对应一个 PWM 周期,帧尾补 80 个 0 码作为复位低电平。
class WS2812PWM
{
public:
    static constexpr std::uint8_t LED_MAX = WS2812Pattern::LED_MAX;
    static constexpr std::uint8_t BITS_PER_LED = WS2812Pattern::BITS_PER_LED;
    static constexpr std::uint16_t RESET_PULSES = 80U;

    WS2812PWM(pal::PWMStream &pwm, std::uint8_t led_count) noexcept
        : pwm_{pwm}, pattern_{led_count}
    {
    }

    WS2812PWM(const WS2812PWM &) = delete;
    WS2812PWM &operator=(const WS2812PWM &) = delete;

    // 检查灯数并初始化序列长度。定时器的频率由板级决定,这里不探测。
    // 灯数非法返回 InvalidArgument。
    [[nodiscard]] core::Status init() noexcept
    {
        if (!pattern_.is_valid())
        {
            return {core::StatusCode::InvalidArgument, core::Source::Device};
        }

        sequence_length_ = static_cast<std::uint16_t>(pattern_.bit_count() + RESET_PULSES);
        clear();
        return core::Ok;
    }

    // 编码并阻塞发送一帧,包含帧尾复位低电平。
    // init 未成功返回 NotInitialized;否则原样返回 PWM 发送状态。
    [[nodiscard]] core::Status show(core::Duration timeout = core::ms{5}) noexcept
    {
        if (sequence_length_ == 0U)
        {
            return {core::StatusCode::NotInitialized, core::Source::Device};
        }

        encode();
        return pwm_.write_stream(std::span<const float>{ratios_, sequence_length_}, timeout);
    }

    void set_pixel(std::uint8_t index, std::uint8_t r, std::uint8_t g, std::uint8_t b) noexcept
    {
        pattern_.set_pixel(index, r, g, b);
    }

    void set_all(std::uint8_t r, std::uint8_t g, std::uint8_t b) noexcept
    {
        pattern_.set_all(r, g, b);
    }

    void clear() noexcept
    {
        pattern_.clear();
    }

private:
    static constexpr float ZERO_RATIO = 0.30f;
    static constexpr float ONE_RATIO = 0.60f;

    void encode() noexcept
    {
        std::uint16_t index = 0U;
        pattern_.visit_bits(
            [&](bool is_one)
            {
                ratios_[index] = is_one ? ONE_RATIO : ZERO_RATIO;
                ++index;
            });
        while (index < sequence_length_)
        {
            ratios_[index] = 0.0f;
            ++index;
        }
    }

    pal::PWMStream &pwm_;
    WS2812Pattern pattern_;
    std::uint16_t sequence_length_{0U};
    float ratios_[LED_MAX * BITS_PER_LED + RESET_PULSES]{};
};
}    // namespace unimux::device
