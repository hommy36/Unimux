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
 * @brief unimux 库文件:device/display/st7789.cpp
================================================================================
 */
#include "unimux/device/display/st7789.hpp"
#include "unimux/core/codec.hpp"

#include <algorithm>
#include <cstdlib>

namespace unimux::device
{
namespace
{
constexpr std::uint8_t CMD_SWRESET = 0x01U;
constexpr std::uint8_t CMD_SLPIN = 0x10U;
constexpr std::uint8_t CMD_SLPOUT = 0x11U;
constexpr std::uint8_t CMD_NORON = 0x13U;
constexpr std::uint8_t CMD_INVOFF = 0x20U;
constexpr std::uint8_t CMD_INVON = 0x21U;
constexpr std::uint8_t CMD_DISPOFF = 0x28U;
constexpr std::uint8_t CMD_DISPON = 0x29U;
constexpr std::uint8_t CMD_CASET = 0x2AU;
constexpr std::uint8_t CMD_RASET = 0x2BU;
constexpr std::uint8_t CMD_RAMWR = 0x2CU;
constexpr std::uint8_t CMD_MADCTL = 0x36U;
constexpr std::uint8_t CMD_COLMOD = 0x3AU;

constexpr std::uint8_t COLMOD_RGB565 = 0x55U;
constexpr std::uint8_t MADCTL_BGR = 0x08U;
constexpr std::uint8_t MADCTL_MY = 0x80U;
constexpr std::uint8_t MADCTL_MX = 0x40U;
constexpr std::uint8_t MADCTL_MV = 0x20U;

constexpr std::size_t MAX_TX_CHUNK_BYTES = 65534U;

constexpr bool glyph_bit_is_set(std::span<const std::uint8_t> bits,
                                std::uint8_t w, std::uint8_t h,
                                std::uint8_t col, std::uint8_t row,
                                BitmapFontLayout layout) noexcept
{
    if (layout == BitmapFontLayout::ColumnMajorLSB)
    {
        const std::size_t pages_per_col = (static_cast<std::size_t>(h) + 7U) / 8U;
        const std::size_t idx = static_cast<std::size_t>(col) * pages_per_col +
                                static_cast<std::size_t>(row / 8U);
        return (bits[idx] & (1U << (row & 0x07U))) != 0U;
    }
    const std::size_t bytes_per_row = (static_cast<std::size_t>(w) + 7U) / 8U;
    const std::size_t idx = static_cast<std::size_t>(row) * bytes_per_row +
                            static_cast<std::size_t>(col / 8U);
    return (bits[idx] & static_cast<std::uint8_t>(0x80U >> (col & 0x07U))) != 0U;
}

constexpr bool has_enough_glyph_bytes(std::span<const std::uint8_t> bits,
                                      std::uint8_t w, std::uint8_t h,
                                      BitmapFontLayout layout) noexcept
{
    if (layout == BitmapFontLayout::ColumnMajorLSB)
    {
        const std::size_t pages_per_col = (static_cast<std::size_t>(h) + 7U) / 8U;
        return bits.size() >= static_cast<std::size_t>(w) * pages_per_col;
    }
    const std::size_t bytes_per_row = (static_cast<std::size_t>(w) + 7U) / 8U;
    return bits.size() >= static_cast<std::size_t>(h) * bytes_per_row;
}
}    // namespace

ST7789::ST7789(pal::SPIPort &spi, pal::GPIO &gpio,
               const ST7789Config &config,
               pal::Clock *clock,
               pal::PWMPort *backlight_pwm) noexcept
    : spi_{spi},
      gpio_{gpio},
      config_{config},
      clock_{clock},
      backlight_pwm_{backlight_pwm},
      cs_pin_{config.cs.is_valid() ? pal::CSPin{gpio, config.cs, true} : pal::CSPin{}}
{
    update_geometry_for_rotation(config_.rotation);
}

const pal::CSPin *ST7789::cs_ptr() const noexcept
{
    return cs_pin_.is_valid() ? &cs_pin_ : nullptr;
}

bool ST7789::is_config_valid() const noexcept
{
    const ST7789Panel &p = config_.panel;
    if (!config_.dc.is_valid())
    {
        return false;
    }
    if (p.width == 0U || p.width > GRAM_WIDTH ||
        p.height == 0U || p.height > GRAM_HEIGHT)
    {
        return false;
    }
    if (static_cast<std::uint32_t>(p.x_offset) + p.width > GRAM_WIDTH ||
        static_cast<std::uint32_t>(p.y_offset) + p.height > GRAM_HEIGHT)
    {
        return false;
    }
    if (config_.max_dma_chunk < 2U || (config_.max_dma_chunk & 1U) != 0U ||
        config_.max_dma_chunk > MAX_TX_CHUNK_BYTES)
    {
        return false;
    }
    if (static_cast<std::uint8_t>(config_.rotation) > 3U)
    {
        return false;
    }
    return true;
}

core::Status ST7789::check_ready() const noexcept
{
    if (!initialized_)
    {
        return {core::StatusCode::NotInitialized, core::Source::Device};
    }
    if (busy_.load(std::memory_order_acquire))
    {
        return {core::StatusCode::Busy, core::Source::Device};
    }
    return core::Ok;
}

void ST7789::delay_ms(std::uint32_t ms) noexcept
{
    if (clock_ != nullptr && clock_->is_ready())
    {
        clock_->delay(core::ms{ms});
    }
}

void ST7789::update_geometry_for_rotation(ST7789Rotation rotation) noexcept
{
    const ST7789Panel &p = config_.panel;
    const auto left = p.x_offset;
    const auto right = static_cast<std::uint16_t>(GRAM_WIDTH - p.width - p.x_offset);
    const auto top = p.y_offset;
    const auto bottom = static_cast<std::uint16_t>(GRAM_HEIGHT - p.height - p.y_offset);

    rotation_ = rotation;
    switch (rotation)
    {
    case ST7789Rotation::Deg0:
        width_ = p.width;
        height_ = p.height;
        offset_x_ = left;
        offset_y_ = top;
        break;
    case ST7789Rotation::Deg90:
        width_ = p.height;
        height_ = p.width;
        offset_x_ = top;
        offset_y_ = right;
        break;
    case ST7789Rotation::Deg180:
        width_ = p.width;
        height_ = p.height;
        offset_x_ = right;
        offset_y_ = bottom;
        break;
    case ST7789Rotation::Deg270:
        width_ = p.height;
        height_ = p.width;
        offset_x_ = bottom;
        offset_y_ = left;
        break;
    }
}

core::Status ST7789::send_cmd(std::uint8_t cmd) noexcept
{
    gpio_.write(config_.dc, false);
    return spi_.write(cs_ptr(), {&cmd, 1U}, config_.io_timeout);
}

core::Status ST7789::send_data(std::span<const std::uint8_t> data) noexcept
{
    if (data.empty())
    {
        return core::Ok;
    }
    gpio_.write(config_.dc, true);
    return spi_.write(cs_ptr(), data, config_.io_timeout);
}

core::Status ST7789::send_cmd_data(std::uint8_t cmd,
                                   std::span<const std::uint8_t> data) noexcept
{
    const core::Status st = send_cmd(cmd);
    if (!st.is_ok())
    {
        return st;
    }
    return send_data(data);
}

core::Status ST7789::apply_rotation(ST7789Rotation rotation) noexcept
{
    std::uint8_t madctl = 0U;
    switch (rotation)
    {
    case ST7789Rotation::Deg0:
        madctl = 0U;
        break;
    case ST7789Rotation::Deg90:
        madctl = static_cast<std::uint8_t>(MADCTL_MX | MADCTL_MV);
        break;
    case ST7789Rotation::Deg180:
        madctl = static_cast<std::uint8_t>(MADCTL_MY | MADCTL_MX);
        break;
    case ST7789Rotation::Deg270:
        madctl = static_cast<std::uint8_t>(MADCTL_MY | MADCTL_MV);
        break;
    default:
        return {core::StatusCode::InvalidArgument, core::Source::Device};
    }
    if (config_.panel.bgr)
    {
        madctl = static_cast<std::uint8_t>(madctl | MADCTL_BGR);
    }
    const core::Status st = send_cmd_data(CMD_MADCTL, {&madctl, 1U});
    if (st.is_ok())
    {
        update_geometry_for_rotation(rotation);
    }
    return st;
}

core::Status ST7789::init() noexcept
{
    if (busy_.load(std::memory_order_acquire))
    {
        return {core::StatusCode::Busy, core::Source::Device};
    }
    if (!is_config_valid())
    {
        return {core::StatusCode::InvalidArgument, core::Source::Device};
    }

    initialized_ = false;

    core::Status st = gpio_.set_output(config_.dc, pal::PinOutputType::PushPull,
                                       false, pal::PinSpeed::VeryHigh);
    if (!st.is_ok())
    {
        return st;
    }
    if (config_.cs.is_valid())
    {
        st = gpio_.set_output(config_.cs, pal::PinOutputType::PushPull,
                              true, pal::PinSpeed::VeryHigh);
        if (!st.is_ok())
        {
            return st;
        }
    }
    if (config_.rst.is_valid())
    {
        st = gpio_.set_output(config_.rst, pal::PinOutputType::PushPull,
                              true, pal::PinSpeed::Low);
        if (!st.is_ok())
        {
            return st;
        }
        gpio_.write(config_.rst, false);
        delay_ms(10U);
        gpio_.write(config_.rst, true);
        delay_ms(120U);
    }
    if (config_.bl.is_valid() && backlight_pwm_ == nullptr)
    {
        st = gpio_.set_output(config_.bl, pal::PinOutputType::PushPull,
                              !config_.bl_active_high, pal::PinSpeed::Low);
        if (!st.is_ok())
        {
            return st;
        }
    }

    st = send_cmd(CMD_SWRESET);
    if (!st.is_ok())
    {
        return st;
    }
    delay_ms(150U);

    st = send_cmd(CMD_SLPOUT);
    if (!st.is_ok())
    {
        return st;
    }
    delay_ms(120U);

    st = send_cmd_data(CMD_COLMOD, {&COLMOD_RGB565, 1U});
    if (!st.is_ok())
    {
        return st;
    }

    st = apply_rotation(config_.rotation);
    if (!st.is_ok())
    {
        return st;
    }

    st = send_cmd(config_.panel.invert ? CMD_INVON : CMD_INVOFF);
    if (!st.is_ok())
    {
        return st;
    }

    st = send_cmd(CMD_NORON);
    if (!st.is_ok())
    {
        return st;
    }

    st = send_cmd(CMD_DISPON);
    if (!st.is_ok())
    {
        return st;
    }

    initialized_ = true;
    if (backlight_pwm_ != nullptr || config_.bl.is_valid())
    {
        (void)set_brightness(1.0f);
    }
    return core::Ok;
}

core::Status ST7789::set_rotation(ST7789Rotation rotation) noexcept
{
    const core::Status ready = check_ready();
    if (!ready.is_ok())
    {
        return ready;
    }
    return apply_rotation(rotation);
}

core::Status ST7789::display_on(bool on) noexcept
{
    const core::Status ready = check_ready();
    if (!ready.is_ok())
    {
        return ready;
    }
    return send_cmd(on ? CMD_DISPON : CMD_DISPOFF);
}

core::Status ST7789::set_sleep(bool sleep) noexcept
{
    const core::Status ready = check_ready();
    if (!ready.is_ok())
    {
        return ready;
    }
    const core::Status st = send_cmd(sleep ? CMD_SLPIN : CMD_SLPOUT);
    if (st.is_ok() && !sleep)
    {
        delay_ms(120U);
    }
    return st;
}

core::Status ST7789::set_inverted(bool inverted) noexcept
{
    const core::Status ready = check_ready();
    if (!ready.is_ok())
    {
        return ready;
    }
    config_.panel.invert = inverted;
    return send_cmd(inverted ? CMD_INVON : CMD_INVOFF);
}

core::Status ST7789::set_backlight(bool on) noexcept
{
    return set_brightness(on ? 1.0f : 0.0f);
}

core::Status ST7789::set_brightness(float ratio) noexcept
{
    const float clamped = std::clamp(ratio, 0.0f, 1.0f);
    if (backlight_pwm_ != nullptr)
    {
        if (clamped <= 0.0f)
        {
            const core::Status duty_st = backlight_pwm_->set_duty_ratio(0.0f);
            if (!duty_st.is_ok())
            {
                return duty_st;
            }
            return backlight_pwm_->stop();
        }
        core::Status st = backlight_pwm_->set_duty_ratio(clamped);
        if (!st.is_ok())
        {
            return st;
        }
        if (!backlight_pwm_->is_running())
        {
            st = backlight_pwm_->start();
        }
        return st;
    }
    if (config_.bl.is_valid())
    {
        const bool on = clamped > 0.0f;
        const bool level = config_.bl_active_high ? on : !on;
        gpio_.write(config_.bl, level);
        return core::Ok;
    }
    return {core::StatusCode::Unsupported, core::Source::Device};
}

bool ST7789::is_initialized() const noexcept
{
    return initialized_;
}

bool ST7789::is_busy() const noexcept
{
    return busy_.load(std::memory_order_acquire);
}

core::Status ST7789::last_async_status() const noexcept
{
    (void)busy_.load(std::memory_order_acquire);
    return last_async_status_;
}

std::uint16_t ST7789::width() const noexcept
{
    return width_;
}

std::uint16_t ST7789::height() const noexcept
{
    return height_;
}

ST7789Rotation ST7789::rotation() const noexcept
{
    return rotation_;
}

std::uint16_t ST7789::offset_x() const noexcept
{
    return offset_x_;
}

std::uint16_t ST7789::offset_y() const noexcept
{
    return offset_y_;
}

core::Status ST7789::set_window(std::uint16_t x0, std::uint16_t y0,
                                std::uint16_t x1, std::uint16_t y1) noexcept
{
    const core::Status ready = check_ready();
    if (!ready.is_ok())
    {
        return ready;
    }
    if (x0 > x1 || y0 > y1 || x1 >= width_ || y1 >= height_)
    {
        return {core::StatusCode::InvalidArgument, core::Source::Device};
    }

    const auto col_start = static_cast<std::uint16_t>(x0 + offset_x_);
    const auto col_end = static_cast<std::uint16_t>(x1 + offset_x_);
    const auto row_start = static_cast<std::uint16_t>(y0 + offset_y_);
    const auto row_end = static_cast<std::uint16_t>(y1 + offset_y_);

    std::uint8_t caset[4]{};
    std::uint8_t raset[4]{};
    core::encode_u16_be(&caset[0], col_start);
    core::encode_u16_be(&caset[2], col_end);
    core::encode_u16_be(&raset[0], row_start);
    core::encode_u16_be(&raset[2], row_end);

    core::Status st = send_cmd_data(CMD_CASET, caset);
    if (!st.is_ok())
    {
        return st;
    }
    st = send_cmd_data(CMD_RASET, raset);
    if (!st.is_ok())
    {
        return st;
    }
    return send_cmd(CMD_RAMWR);
}

core::Status ST7789::flush_solid_pixels(std::size_t pixel_count, Color565 color) noexcept
{
    constexpr std::size_t SCRATCH_PIXELS = SCRATCH_BYTES / 2U;
    const std::size_t fill_pixels = std::min(pixel_count, SCRATCH_PIXELS);
    const auto hi = static_cast<std::uint8_t>(color >> 8U);
    const auto lo = static_cast<std::uint8_t>(color & 0xFFU);
    for (std::size_t i = 0U; i < fill_pixels; ++i)
    {
        scratch_[i * 2U] = hi;
        scratch_[i * 2U + 1U] = lo;
    }

    gpio_.write(config_.dc, true);
    std::size_t remaining = pixel_count;
    while (remaining > 0U)
    {
        const std::size_t batch = std::min(remaining, SCRATCH_PIXELS);
        const core::Status st =
            spi_.write(cs_ptr(), {scratch_, batch * 2U}, config_.io_timeout);
        if (!st.is_ok())
        {
            return st;
        }
        remaining -= batch;
    }
    return core::Ok;
}

core::Status ST7789::fill_screen(Color565 color) noexcept
{
    return fill_rect(0, 0, static_cast<std::int16_t>(width_),
                     static_cast<std::int16_t>(height_), color);
}

core::Status ST7789::fill_rect(std::int16_t x, std::int16_t y,
                               std::int16_t w, std::int16_t h,
                               Color565 color) noexcept
{
    const core::Status ready = check_ready();
    if (!ready.is_ok())
    {
        return ready;
    }
    if (w <= 0 || h <= 0)
    {
        return core::Ok;
    }

    const std::int32_t x0 = std::max<std::int32_t>(x, 0);
    const std::int32_t y0 = std::max<std::int32_t>(y, 0);
    const std::int32_t x1 = std::min<std::int32_t>(
        static_cast<std::int32_t>(x) + w, static_cast<std::int32_t>(width_));
    const std::int32_t y1 = std::min<std::int32_t>(
        static_cast<std::int32_t>(y) + h, static_cast<std::int32_t>(height_));
    if (x0 >= x1 || y0 >= y1)
    {
        return core::Ok;
    }

    const core::Status win_st = set_window(
        static_cast<std::uint16_t>(x0), static_cast<std::uint16_t>(y0),
        static_cast<std::uint16_t>(x1 - 1), static_cast<std::uint16_t>(y1 - 1));
    if (!win_st.is_ok())
    {
        return win_st;
    }

    const std::size_t count =
        static_cast<std::size_t>(x1 - x0) * static_cast<std::size_t>(y1 - y0);
    return flush_solid_pixels(count, color);
}

core::Status ST7789::push_pixels(std::uint16_t x, std::uint16_t y,
                                 std::uint16_t w, std::uint16_t h,
                                 std::span<const Color565> pixels) noexcept
{
    const core::Status ready = check_ready();
    if (!ready.is_ok())
    {
        return ready;
    }
    if (w == 0U || h == 0U)
    {
        return core::Ok;
    }
    const std::size_t total_pixels = static_cast<std::size_t>(w) * static_cast<std::size_t>(h);
    if (pixels.size() < total_pixels ||
        static_cast<std::uint32_t>(x) + w > width_ ||
        static_cast<std::uint32_t>(y) + h > height_)
    {
        return {core::StatusCode::InvalidArgument, core::Source::Device};
    }

    const core::Status win_st = set_window(
        x, y,
        static_cast<std::uint16_t>(x + w - 1U),
        static_cast<std::uint16_t>(y + h - 1U));
    if (!win_st.is_ok())
    {
        return win_st;
    }

    constexpr std::size_t SCRATCH_PIXELS = SCRATCH_BYTES / 2U;
    gpio_.write(config_.dc, true);
    std::size_t offset = 0U;
    while (offset < total_pixels)
    {
        const std::size_t batch = std::min(total_pixels - offset, SCRATCH_PIXELS);
        for (std::size_t i = 0U; i < batch; ++i)
        {
            const Color565 c = pixels[offset + i];
            scratch_[i * 2U] = static_cast<std::uint8_t>(c >> 8U);
            scratch_[i * 2U + 1U] = static_cast<std::uint8_t>(c & 0xFFU);
        }
        const core::Status st =
            spi_.write(cs_ptr(), {scratch_, batch * 2U}, config_.io_timeout);
        if (!st.is_ok())
        {
            return st;
        }
        offset += batch;
    }
    return core::Ok;
}

core::Status ST7789::push_pixels_be(std::uint16_t x, std::uint16_t y,
                                    std::uint16_t w, std::uint16_t h,
                                    std::span<const std::uint8_t> rgb565_be) noexcept
{
    const core::Status ready = check_ready();
    if (!ready.is_ok())
    {
        return ready;
    }
    if (w == 0U || h == 0U)
    {
        return core::Ok;
    }
    const std::size_t total_bytes =
        static_cast<std::size_t>(w) * static_cast<std::size_t>(h) * 2U;
    if (rgb565_be.size() < total_bytes ||
        static_cast<std::uint32_t>(x) + w > width_ ||
        static_cast<std::uint32_t>(y) + h > height_)
    {
        return {core::StatusCode::InvalidArgument, core::Source::Device};
    }

    const core::Status win_st = set_window(
        x, y,
        static_cast<std::uint16_t>(x + w - 1U),
        static_cast<std::uint16_t>(y + h - 1U));
    if (!win_st.is_ok())
    {
        return win_st;
    }
    return send_data(rgb565_be.first(total_bytes));
}

core::Status ST7789::submit_async_bytes(const std::uint8_t *data,
                                        std::size_t size, bool dc_high) noexcept
{
    gpio_.write(config_.dc, dc_high);
    async_segment_ = pal::SPISegment{data, size, nullptr, 0U};
    const pal::SPIRequest req{cs_ptr(), {&async_segment_, 1U}};
    return spi_.submit(
        req,
        pal::SPICompletion{
            [this](bool in_isr, core::Status status) noexcept
            {
                on_transport_done(in_isr, status);
            }});
}

core::Status ST7789::start_async_window(std::uint16_t x, std::uint16_t y,
                                        std::uint16_t w, std::uint16_t h,
                                        ST7789Completion on_done) noexcept
{
    const auto col_start = static_cast<std::uint16_t>(x + offset_x_);
    const auto col_end = static_cast<std::uint16_t>(x + w - 1U + offset_x_);
    const auto row_start = static_cast<std::uint16_t>(y + offset_y_);
    const auto row_end = static_cast<std::uint16_t>(y + h - 1U + offset_y_);

    core::encode_u16_be(&async_caset_[0], col_start);
    core::encode_u16_be(&async_caset_[2], col_end);
    core::encode_u16_be(&async_raset_[0], row_start);
    core::encode_u16_be(&async_raset_[2], row_end);

    completion_ = on_done;
    async_phase_ = AsyncPhase::CaseTCmd;
    async_cmd_ = CMD_CASET;
    busy_.store(true, std::memory_order_release);

    const core::Status st = submit_async_bytes(&async_cmd_, 1U, false);
    if (!st.is_ok())
    {
        async_be_ptr_ = nullptr;
        async_be_remaining_ = 0U;
        async_src_pixels_ = nullptr;
        async_pixels_remaining_ = 0U;
        async_phase_ = AsyncPhase::Idle;
        completion_ = {};
        busy_.store(false, std::memory_order_release);
    }
    return st;
}

core::Status ST7789::push_pixels_async(std::uint16_t x, std::uint16_t y,
                                       std::uint16_t w, std::uint16_t h,
                                       std::span<const Color565> pixels,
                                       ST7789Completion on_done) noexcept
{
    const core::Status ready = check_ready();
    if (!ready.is_ok())
    {
        return ready;
    }
    if (w == 0U || h == 0U)
    {
        last_async_status_ = core::Ok;
        if (on_done.is_valid())
        {
            on_done(false, core::Ok);
        }
        return core::Ok;
    }
    const std::size_t total_pixels = static_cast<std::size_t>(w) * static_cast<std::size_t>(h);
    if (pixels.size() < total_pixels ||
        static_cast<std::uint32_t>(x) + w > width_ ||
        static_cast<std::uint32_t>(y) + h > height_)
    {
        return {core::StatusCode::InvalidArgument, core::Source::Device};
    }

    async_be_ptr_ = nullptr;
    async_be_remaining_ = 0U;
    async_src_pixels_ = pixels.data();
    async_pixels_remaining_ = total_pixels;
    return start_async_window(x, y, w, h, on_done);
}

core::Status ST7789::push_pixels_be_async(std::uint16_t x, std::uint16_t y,
                                          std::uint16_t w, std::uint16_t h,
                                          std::span<const std::uint8_t> rgb565_be,
                                          ST7789Completion on_done) noexcept
{
    const core::Status ready = check_ready();
    if (!ready.is_ok())
    {
        return ready;
    }
    if (w == 0U || h == 0U)
    {
        last_async_status_ = core::Ok;
        if (on_done.is_valid())
        {
            on_done(false, core::Ok);
        }
        return core::Ok;
    }
    const std::size_t total_bytes =
        static_cast<std::size_t>(w) * static_cast<std::size_t>(h) * 2U;
    if (rgb565_be.size() < total_bytes ||
        static_cast<std::uint32_t>(x) + w > width_ ||
        static_cast<std::uint32_t>(y) + h > height_)
    {
        return {core::StatusCode::InvalidArgument, core::Source::Device};
    }

    async_be_ptr_ = rgb565_be.data();
    async_be_remaining_ = total_bytes;
    async_src_pixels_ = nullptr;
    async_pixels_remaining_ = 0U;
    return start_async_window(x, y, w, h, on_done);
}

core::Status ST7789::submit_next_pixel_chunk() noexcept
{
    if (async_be_ptr_ != nullptr)
    {
        const std::size_t chunk = std::min(async_be_remaining_, config_.max_dma_chunk);
        const std::uint8_t *ptr = async_be_ptr_;
        async_be_ptr_ += chunk;
        async_be_remaining_ -= chunk;
        return submit_async_bytes(ptr, chunk, true);
    }

    const std::size_t max_swap_bytes =
        std::min(config_.max_dma_chunk, SCRATCH_BYTES) & ~std::size_t{1U};
    const std::size_t batch = std::min(async_pixels_remaining_, max_swap_bytes / 2U);
    for (std::size_t i = 0U; i < batch; ++i)
    {
        const Color565 c = async_src_pixels_[i];
        scratch_[i * 2U] = static_cast<std::uint8_t>(c >> 8U);
        scratch_[i * 2U + 1U] = static_cast<std::uint8_t>(c & 0xFFU);
    }
    async_src_pixels_ += batch;
    async_pixels_remaining_ -= batch;
    return submit_async_bytes(scratch_, batch * 2U, true);
}

void ST7789::finish_async(bool in_isr, core::Status status) noexcept
{
    const ST7789Completion cb = completion_;
    completion_ = {};
    async_be_ptr_ = nullptr;
    async_be_remaining_ = 0U;
    async_src_pixels_ = nullptr;
    async_pixels_remaining_ = 0U;
    async_phase_ = AsyncPhase::Idle;
    last_async_status_ = status;
    busy_.store(false, std::memory_order_release);
    if (cb.is_valid())
    {
        cb(in_isr, status);
    }
}

void ST7789::on_transport_done(bool in_isr, core::Status status) noexcept
{
    if (!busy_.load(std::memory_order_acquire))
    {
        return;
    }
    if (!status.is_ok())
    {
        finish_async(in_isr, status);
        return;
    }

    core::Status next_st = core::Ok;
    switch (async_phase_)
    {
    case AsyncPhase::CaseTCmd:
        async_phase_ = AsyncPhase::CaseTData;
        next_st = submit_async_bytes(async_caset_, sizeof(async_caset_), true);
        break;
    case AsyncPhase::CaseTData:
        async_phase_ = AsyncPhase::RaseTCmd;
        async_cmd_ = CMD_RASET;
        next_st = submit_async_bytes(&async_cmd_, 1U, false);
        break;
    case AsyncPhase::RaseTCmd:
        async_phase_ = AsyncPhase::RaseTData;
        next_st = submit_async_bytes(async_raset_, sizeof(async_raset_), true);
        break;
    case AsyncPhase::RaseTData:
        async_phase_ = AsyncPhase::RamWrCmd;
        async_cmd_ = CMD_RAMWR;
        next_st = submit_async_bytes(&async_cmd_, 1U, false);
        break;
    case AsyncPhase::RamWrCmd:
        async_phase_ = AsyncPhase::PixelData;
        next_st = submit_next_pixel_chunk();
        break;
    case AsyncPhase::PixelData:
        if (async_be_remaining_ == 0U && async_pixels_remaining_ == 0U)
        {
            finish_async(in_isr, core::Ok);
            return;
        }
        next_st = submit_next_pixel_chunk();
        break;
    case AsyncPhase::Idle:
        return;
    }

    if (!next_st.is_ok())
    {
        finish_async(in_isr, next_st);
    }
}

// ---- 几何绘图原语 ----

core::Status ST7789::draw_pixel(std::int16_t x, std::int16_t y, Color565 color) noexcept
{
    const core::Status ready = check_ready();
    if (!ready.is_ok())
    {
        return ready;
    }
    if (x < 0 || y < 0 ||
        x >= static_cast<std::int16_t>(width_) ||
        y >= static_cast<std::int16_t>(height_))
    {
        return core::Ok;
    }
    const core::Status win_st = set_window(
        static_cast<std::uint16_t>(x), static_cast<std::uint16_t>(y),
        static_cast<std::uint16_t>(x), static_cast<std::uint16_t>(y));
    if (!win_st.is_ok())
    {
        return win_st;
    }
    const std::uint8_t px[2]{
        static_cast<std::uint8_t>(color >> 8U),
        static_cast<std::uint8_t>(color & 0xFFU)};
    return send_data(px);
}

core::Status ST7789::draw_hline(std::int16_t x, std::int16_t y,
                                std::int16_t w, Color565 color) noexcept
{
    return fill_rect(x, y, w, 1, color);
}

core::Status ST7789::draw_vline(std::int16_t x, std::int16_t y,
                                std::int16_t h, Color565 color) noexcept
{
    return fill_rect(x, y, 1, h, color);
}

core::Status ST7789::draw_line(std::int16_t x0, std::int16_t y0,
                               std::int16_t x1, std::int16_t y1,
                               Color565 color) noexcept
{
    const core::Status ready = check_ready();
    if (!ready.is_ok())
    {
        return ready;
    }
    if (y0 == y1)
    {
        const std::int16_t start = std::min(x0, x1);
        const std::int16_t len = static_cast<std::int16_t>(std::abs(x1 - x0) + 1);
        return draw_hline(start, y0, len, color);
    }
    if (x0 == x1)
    {
        const std::int16_t start = std::min(y0, y1);
        const std::int16_t len = static_cast<std::int16_t>(std::abs(y1 - y0) + 1);
        return draw_vline(x0, start, len, color);
    }

    const std::int16_t dx = static_cast<std::int16_t>(std::abs(x1 - x0));
    const std::int16_t sx = x0 < x1 ? 1 : -1;
    const std::int16_t dy = static_cast<std::int16_t>(-std::abs(y1 - y0));
    const std::int16_t sy = y0 < y1 ? 1 : -1;
    std::int32_t err = static_cast<std::int32_t>(dx) + static_cast<std::int32_t>(dy);

    for (;;)
    {
        const core::Status st = draw_pixel(x0, y0, color);
        if (!st.is_ok())
        {
            return st;
        }
        if (x0 == x1 && y0 == y1)
        {
            break;
        }
        const std::int32_t e2 = 2 * err;
        if (e2 >= dy)
        {
            err += dy;
            x0 = static_cast<std::int16_t>(x0 + sx);
        }
        if (e2 <= dx)
        {
            err += dx;
            y0 = static_cast<std::int16_t>(y0 + sy);
        }
    }
    return core::Ok;
}

core::Status ST7789::draw_rect(std::int16_t x, std::int16_t y,
                               std::int16_t w, std::int16_t h,
                               Color565 color) noexcept
{
    const core::Status ready = check_ready();
    if (!ready.is_ok())
    {
        return ready;
    }
    if (w <= 0 || h <= 0)
    {
        return core::Ok;
    }
    core::Status st = draw_hline(x, y, w, color);
    if (!st.is_ok())
    {
        return st;
    }
    if (h > 1)
    {
        st = draw_hline(x, static_cast<std::int16_t>(y + h - 1), w, color);
        if (!st.is_ok())
        {
            return st;
        }
    }
    if (h > 2)
    {
        st = draw_vline(x, static_cast<std::int16_t>(y + 1),
                        static_cast<std::int16_t>(h - 2), color);
        if (!st.is_ok())
        {
            return st;
        }
        if (w > 1)
        {
            st = draw_vline(static_cast<std::int16_t>(x + w - 1),
                            static_cast<std::int16_t>(y + 1),
                            static_cast<std::int16_t>(h - 2), color);
        }
    }
    return st;
}

core::Status ST7789::draw_circle(std::int16_t cx, std::int16_t cy,
                                 std::int16_t r, Color565 color) noexcept
{
    const core::Status ready = check_ready();
    if (!ready.is_ok())
    {
        return ready;
    }
    if (r < 0)
    {
        return core::Ok;
    }
    if (r == 0)
    {
        return draw_pixel(cx, cy, color);
    }

    std::int16_t x = r;
    std::int16_t y = 0;
    std::int32_t err = 1 - r;
    while (x >= y)
    {
        const std::int16_t pts[8][2]{
            {static_cast<std::int16_t>(cx + x), static_cast<std::int16_t>(cy + y)},
            {static_cast<std::int16_t>(cx + y), static_cast<std::int16_t>(cy + x)},
            {static_cast<std::int16_t>(cx - y), static_cast<std::int16_t>(cy + x)},
            {static_cast<std::int16_t>(cx - x), static_cast<std::int16_t>(cy + y)},
            {static_cast<std::int16_t>(cx - x), static_cast<std::int16_t>(cy - y)},
            {static_cast<std::int16_t>(cx - y), static_cast<std::int16_t>(cy - x)},
            {static_cast<std::int16_t>(cx + y), static_cast<std::int16_t>(cy - x)},
            {static_cast<std::int16_t>(cx + x), static_cast<std::int16_t>(cy - y)},
        };
        for (const auto &pt : pts)
        {
            const core::Status st = draw_pixel(pt[0], pt[1], color);
            if (!st.is_ok())
            {
                return st;
            }
        }
        ++y;
        if (err < 0)
        {
            err += 2 * y + 1;
        }
        else
        {
            --x;
            err += 2 * (y - x) + 1;
        }
    }
    return core::Ok;
}

core::Status ST7789::fill_circle(std::int16_t cx, std::int16_t cy,
                                 std::int16_t r, Color565 color) noexcept
{
    const core::Status ready = check_ready();
    if (!ready.is_ok())
    {
        return ready;
    }
    if (r < 0)
    {
        return core::Ok;
    }
    core::Status st = draw_hline(static_cast<std::int16_t>(cx - r), cy,
                                 static_cast<std::int16_t>(2 * r + 1), color);
    if (!st.is_ok() || r == 0)
    {
        return st;
    }

    std::int16_t x = r;
    std::int16_t y = 0;
    std::int32_t err = 1 - r;
    while (x >= y)
    {
        if (y > 0)
        {
            st = draw_hline(static_cast<std::int16_t>(cx - x), static_cast<std::int16_t>(cy + y),
                            static_cast<std::int16_t>(2 * x + 1), color);
            if (!st.is_ok())
            {
                return st;
            }
            st = draw_hline(static_cast<std::int16_t>(cx - x), static_cast<std::int16_t>(cy - y),
                            static_cast<std::int16_t>(2 * x + 1), color);
            if (!st.is_ok())
            {
                return st;
            }
        }
        if (x > y)
        {
            st = draw_hline(static_cast<std::int16_t>(cx - y), static_cast<std::int16_t>(cy + x),
                            static_cast<std::int16_t>(2 * y + 1), color);
            if (!st.is_ok())
            {
                return st;
            }
            st = draw_hline(static_cast<std::int16_t>(cx - y), static_cast<std::int16_t>(cy - x),
                            static_cast<std::int16_t>(2 * y + 1), color);
            if (!st.is_ok())
            {
                return st;
            }
        }
        ++y;
        if (err < 0)
        {
            err += 2 * y + 1;
        }
        else
        {
            --x;
            err += 2 * (y - x) + 1;
        }
    }
    return core::Ok;
}

core::Status ST7789::draw_progress_bar(std::int16_t x, std::int16_t y,
                                       std::int16_t w, std::int16_t h,
                                       float ratio, Color565 fg,
                                       Color565 bg, Color565 border) noexcept
{
    const core::Status ready = check_ready();
    if (!ready.is_ok())
    {
        return ready;
    }
    if (w < 4 || h < 4)
    {
        return core::Ok;
    }

    const float clamped = std::clamp(ratio, 0.0f, 1.0f);
    core::Status st = draw_rect(x, y, w, h, border);
    if (!st.is_ok())
    {
        return st;
    }

    const auto inner_w = static_cast<std::int16_t>(w - 2);
    const auto inner_h = static_cast<std::int16_t>(h - 2);
    const auto fill_w = static_cast<std::int16_t>(static_cast<float>(inner_w) * clamped + 0.5f);
    if (fill_w > 0)
    {
        st = fill_rect(static_cast<std::int16_t>(x + 1), static_cast<std::int16_t>(y + 1),
                       fill_w, inner_h, fg);
        if (!st.is_ok())
        {
            return st;
        }
    }
    if (fill_w < inner_w)
    {
        st = fill_rect(static_cast<std::int16_t>(x + 1 + fill_w), static_cast<std::int16_t>(y + 1),
                       static_cast<std::int16_t>(inner_w - fill_w), inner_h, bg);
    }
    return st;
}

// ---- 位图与双字库渲染 ----

core::Status ST7789::draw_glyph_bits(std::int16_t x, std::int16_t y,
                                     std::uint8_t w, std::uint8_t h,
                                     std::span<const std::uint8_t> glyph_bits,
                                     BitmapFontLayout layout,
                                     Color565 fg, Color565 bg,
                                     bool draw_bg) noexcept
{
    if (w == 0U || h == 0U || !has_enough_glyph_bytes(glyph_bits, w, h, layout))
    {
        return core::Ok;
    }

    if (!draw_bg)
    {
        for (std::uint8_t row = 0U; row < h; ++row)
        {
            for (std::uint8_t col = 0U; col < w; ++col)
            {
                if (glyph_bit_is_set(glyph_bits, w, h, col, row, layout))
                {
                    const core::Status st = draw_pixel(
                        static_cast<std::int16_t>(x + col),
                        static_cast<std::int16_t>(y + row), fg);
                    if (!st.is_ok())
                    {
                        return st;
                    }
                }
            }
        }
        return core::Ok;
    }

    const std::int32_t cx0 = std::max<std::int32_t>(x, 0);
    const std::int32_t cy0 = std::max<std::int32_t>(y, 0);
    const std::int32_t cx1 = std::min<std::int32_t>(
        static_cast<std::int32_t>(x) + w, static_cast<std::int32_t>(width_));
    const std::int32_t cy1 = std::min<std::int32_t>(
        static_cast<std::int32_t>(y) + h, static_cast<std::int32_t>(height_));
    if (cx0 >= cx1 || cy0 >= cy1)
    {
        return core::Ok;
    }

    const core::Status win_st = set_window(
        static_cast<std::uint16_t>(cx0), static_cast<std::uint16_t>(cy0),
        static_cast<std::uint16_t>(cx1 - 1), static_cast<std::uint16_t>(cy1 - 1));
    if (!win_st.is_ok())
    {
        return win_st;
    }

    const auto fg_hi = static_cast<std::uint8_t>(fg >> 8U);
    const auto fg_lo = static_cast<std::uint8_t>(fg & 0xFFU);
    const auto bg_hi = static_cast<std::uint8_t>(bg >> 8U);
    const auto bg_lo = static_cast<std::uint8_t>(bg & 0xFFU);

    gpio_.write(config_.dc, true);
    std::size_t buffered = 0U;
    for (std::int32_t py = cy0; py < cy1; ++py)
    {
        const auto row = static_cast<std::uint8_t>(py - y);
        for (std::int32_t px = cx0; px < cx1; ++px)
        {
            const auto col = static_cast<std::uint8_t>(px - x);
            const bool set = glyph_bit_is_set(glyph_bits, w, h, col, row, layout);
            scratch_[buffered++] = set ? fg_hi : bg_hi;
            scratch_[buffered++] = set ? fg_lo : bg_lo;
            if (buffered >= SCRATCH_BYTES)
            {
                const core::Status st =
                    spi_.write(cs_ptr(), {scratch_, buffered}, config_.io_timeout);
                if (!st.is_ok())
                {
                    return st;
                }
                buffered = 0U;
            }
        }
    }
    if (buffered > 0U)
    {
        return spi_.write(cs_ptr(), {scratch_, buffered}, config_.io_timeout);
    }
    return core::Ok;
}

core::Status ST7789::draw_bitmap(std::int16_t x, std::int16_t y,
                                 std::int16_t w, std::int16_t h,
                                 std::span<const std::uint8_t> bits,
                                 BitmapFontLayout layout,
                                 Color565 fg, Color565 bg,
                                 bool draw_bg) noexcept
{
    const core::Status ready = check_ready();
    if (!ready.is_ok())
    {
        return ready;
    }
    if (w <= 0 || h <= 0 || bits.empty())
    {
        return core::Ok;
    }
    if (w <= 255 && h <= 255)
    {
        return draw_glyph_bits(x, y, static_cast<std::uint8_t>(w), static_cast<std::uint8_t>(h),
                               bits, layout, fg, bg, draw_bg);
    }

    const std::size_t bytes_per_row = (static_cast<std::size_t>(w) + 7U) / 8U;
    const std::size_t pages_per_col = (static_cast<std::size_t>(h) + 7U) / 8U;
    const std::size_t required =
        layout == BitmapFontLayout::ColumnMajorLSB
            ? static_cast<std::size_t>(w) * pages_per_col
            : static_cast<std::size_t>(h) * bytes_per_row;
    if (bits.size() < required)
    {
        return {core::StatusCode::InvalidArgument, core::Source::Device};
    }

    for (std::int16_t row = 0; row < h; ++row)
    {
        for (std::int16_t col = 0; col < w; ++col)
        {
            bool set = false;
            if (layout == BitmapFontLayout::ColumnMajorLSB)
            {
                const std::size_t idx =
                    static_cast<std::size_t>(col) * pages_per_col +
                    static_cast<std::size_t>(row / 8);
                set = (bits[idx] & (1U << (row & 0x07))) != 0U;
            }
            else
            {
                const std::size_t idx =
                    static_cast<std::size_t>(row) * bytes_per_row +
                    static_cast<std::size_t>(col / 8);
                set = (bits[idx] & static_cast<std::uint8_t>(0x80U >> (col & 0x07))) != 0U;
            }
            if (set || draw_bg)
            {
                const core::Status st = draw_pixel(
                    static_cast<std::int16_t>(x + col),
                    static_cast<std::int16_t>(y + row), set ? fg : bg);
                if (!st.is_ok())
                {
                    return st;
                }
            }
        }
    }
    return core::Ok;
}

core::Status ST7789::draw_char(std::int16_t x, std::int16_t y, char ch,
                               const BitmapFont &font,
                               Color565 fg, Color565 bg,
                               bool draw_bg) noexcept
{
    const core::Status ready = check_ready();
    if (!ready.is_ok())
    {
        return ready;
    }
    if (!font.is_valid())
    {
        return {core::StatusCode::InvalidArgument, core::Source::Device};
    }

    const std::span<const std::uint8_t> bits = font.glyph(ch);
    if (bits.empty())
    {
        if (draw_bg)
        {
            return fill_rect(x, y, font.width, font.height, bg);
        }
        return core::Ok;
    }
    return draw_glyph_bits(x, y, font.width, font.height, bits, font.layout, fg, bg, draw_bg);
}

core::Status ST7789::draw_text(std::int16_t x, std::int16_t y,
                               std::string_view text,
                               const BitmapFont &font,
                               Color565 fg, Color565 bg,
                               bool draw_bg) noexcept
{
    const core::Status ready = check_ready();
    if (!ready.is_ok())
    {
        return ready;
    }
    if (!font.is_valid())
    {
        return {core::StatusCode::InvalidArgument, core::Source::Device};
    }

    std::int16_t cursor_x = x;
    std::int16_t cursor_y = y;
    for (const char ch : text)
    {
        if (ch == '\r')
        {
            continue;
        }
        if (ch == '\n')
        {
            cursor_x = x;
            cursor_y = static_cast<std::int16_t>(cursor_y + font.height);
            continue;
        }
        const core::Status st = draw_char(cursor_x, cursor_y, ch, font, fg, bg, draw_bg);
        if (!st.is_ok())
        {
            return st;
        }
        cursor_x = static_cast<std::int16_t>(cursor_x + font.width);
    }
    return core::Ok;
}

core::Status ST7789::draw_codepoint(std::int16_t x, std::int16_t y,
                                    char32_t codepoint,
                                    const UnicodeBitmapFont &font,
                                    Color565 fg, Color565 bg,
                                    bool draw_bg,
                                    std::uint8_t *out_advance) noexcept
{
    const core::Status ready = check_ready();
    if (!ready.is_ok())
    {
        return ready;
    }
    if (!font.is_valid())
    {
        return {core::StatusCode::InvalidArgument, core::Source::Device};
    }

    if (codepoint < 0x80U && font.ascii_fallback != nullptr && font.ascii_fallback->is_valid())
    {
        const BitmapFont &ascii = *font.ascii_fallback;
        const std::uint8_t line_h = std::max(font.height, ascii.height);
        const auto y_offset =
            static_cast<std::int16_t>((static_cast<int>(line_h) - static_cast<int>(ascii.height)) / 2);
        if (draw_bg && line_h > ascii.height)
        {
            const core::Status top_st = fill_rect(x, y, ascii.width, y_offset, bg);
            if (!top_st.is_ok())
            {
                return top_st;
            }
            const auto bottom_h = static_cast<std::int16_t>(line_h - ascii.height - y_offset);
            if (bottom_h > 0)
            {
                const core::Status bot_st = fill_rect(
                    x, static_cast<std::int16_t>(y + y_offset + ascii.height),
                    ascii.width, bottom_h, bg);
                if (!bot_st.is_ok())
                {
                    return bot_st;
                }
            }
        }
        const core::Status st = draw_char(
            x, static_cast<std::int16_t>(y + y_offset),
            static_cast<char>(codepoint), ascii, fg, bg, draw_bg);
        if (st.is_ok() && out_advance != nullptr)
        {
            *out_advance = ascii.width;
        }
        return st;
    }

    const std::span<const std::uint8_t> bits = font.glyph(codepoint);
    if (!bits.empty())
    {
        const core::Status st = draw_glyph_bits(
            x, y, font.width, font.height, bits, font.layout, fg, bg, draw_bg);
        if (st.is_ok() && out_advance != nullptr)
        {
            *out_advance = font.width;
        }
        return st;
    }

    // 缺字占位方框(tofu box)
    core::Status st = core::Ok;
    if (draw_bg)
    {
        st = fill_rect(x, y, font.width, font.height, bg);
        if (!st.is_ok())
        {
            return st;
        }
    }
    if (font.width >= 4U && font.height >= 4U)
    {
        st = draw_rect(static_cast<std::int16_t>(x + 1),
                       static_cast<std::int16_t>(y + 1),
                       static_cast<std::int16_t>(font.width - 2),
                       static_cast<std::int16_t>(font.height - 2), fg);
    }
    else
    {
        st = draw_rect(x, y, font.width, font.height, fg);
    }
    if (st.is_ok() && out_advance != nullptr)
    {
        *out_advance = font.width;
    }
    return st;
}

core::Status ST7789::draw_text(std::int16_t x, std::int16_t y,
                               std::string_view utf8_text,
                               const UnicodeBitmapFont &font,
                               Color565 fg, Color565 bg,
                               bool draw_bg) noexcept
{
    const core::Status ready = check_ready();
    if (!ready.is_ok())
    {
        return ready;
    }
    if (!font.is_valid())
    {
        return {core::StatusCode::InvalidArgument, core::Source::Device};
    }

    const std::uint8_t line_h =
        (font.ascii_fallback != nullptr && font.ascii_fallback->is_valid())
            ? std::max(font.height, font.ascii_fallback->height)
            : font.height;

    std::int16_t cursor_x = x;
    std::int16_t cursor_y = y;
    std::size_t index = 0U;
    while (index < utf8_text.size())
    {
        const char32_t codepoint = decode_utf8_next(utf8_text, index);
        if (codepoint == U'\r')
        {
            continue;
        }
        if (codepoint == U'\n')
        {
            cursor_x = x;
            cursor_y = static_cast<std::int16_t>(cursor_y + line_h);
            continue;
        }
        std::uint8_t advance = 0U;
        const core::Status st = draw_codepoint(
            cursor_x, cursor_y, codepoint, font, fg, bg, draw_bg, &advance);
        if (!st.is_ok())
        {
            return st;
        }
        cursor_x = static_cast<std::int16_t>(cursor_x + advance);
    }
    return core::Ok;
}
}    // namespace unimux::device
