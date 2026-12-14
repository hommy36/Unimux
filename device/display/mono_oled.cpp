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
 * @brief unimux 库文件:device/display/mono_oled.cpp
================================================================================
 */
#include "unimux/device/display/mono_oled.hpp"

#include <algorithm>
#include <array>
#include <cstdlib>
#include <cstring>

namespace unimux::device
{
namespace
{
constexpr std::uint8_t I2C_CONTROL_CMD = 0x00U;
constexpr std::uint8_t I2C_CONTROL_DATA = 0x40U;
constexpr core::Duration RESET_PULSE_DURATION{core::ms{2}};

core::Status pulse_reset(pal::GPIO *gpio, pal::Pin rst, pal::Clock *clock) noexcept
{
    if (!rst.is_valid())
    {
        return core::Ok;
    }
    if (gpio == nullptr)
    {
        return {core::StatusCode::InvalidArgument, core::Source::Device};
    }

    core::Status status =
        gpio->set_output(rst, pal::PinOutputType::PushPull, true, pal::PinSpeed::Low);
    if (!status.is_ok())
    {
        return status;
    }

    gpio->write(rst, false);
    if (clock != nullptr && clock->is_ready())
    {
        clock->delay(RESET_PULSE_DURATION);
    }
    gpio->write(rst, true);
    if (clock != nullptr && clock->is_ready())
    {
        clock->delay(RESET_PULSE_DURATION);
    }
    return core::Ok;
}
}    // namespace

MonoOLED::MonoOLED(const MonoOLEDConfig &config) noexcept
    : config_{config}
{
    for (std::uint8_t page = 0U; page < MAX_PAGES; ++page)
    {
        tx_pages_[page][0] = I2C_CONTROL_DATA;
    }
}

bool MonoOLED::is_config_valid() const noexcept
{
    if (config_.width == 0U || config_.width > MAX_WIDTH ||
        config_.height == 0U || config_.height > MAX_HEIGHT ||
        (config_.height % 8U) != 0U)
    {
        return false;
    }
    if (static_cast<std::uint16_t>(config_.column_offset) + config_.width > 132U)
    {
        return false;
    }
    return true;
}

std::uint8_t MonoOLED::active_page_mask() const noexcept
{
    const std::uint8_t pages = page_count();
    return pages >= 8U ? 0xFFU : static_cast<std::uint8_t>((1U << pages) - 1U);
}

void MonoOLED::build_page_addr_commands(std::uint8_t page,
                                        std::uint8_t (&out)[3]) const noexcept
{
    const std::uint8_t col = config_.column_offset;
    out[0] = static_cast<std::uint8_t>(0xB0U | (page & 0x07U));
    out[1] = static_cast<std::uint8_t>(col & 0x0FU);
    out[2] = static_cast<std::uint8_t>(0x10U | ((col >> 4U) & 0x0FU));
}

std::uint8_t MonoOLED::find_next_dirty_page(std::uint8_t mask,
                                            std::uint8_t start_page) const noexcept
{
    const std::uint8_t pages = page_count();
    for (std::uint8_t page = start_page; page < pages; ++page)
    {
        if ((mask & static_cast<std::uint8_t>(1U << page)) != 0U)
        {
            return page;
        }
    }
    return MAX_PAGES;
}

core::Status MonoOLED::init() noexcept
{
    if (flushing_.load(std::memory_order_acquire))
    {
        return {core::StatusCode::Busy, core::Source::Device};
    }
    if (!is_config_valid())
    {
        return {core::StatusCode::InvalidArgument, core::Source::Device};
    }

    core::Status status = init_transport();
    if (!status.is_ok())
    {
        return status;
    }

    const std::uint8_t mux_ratio = static_cast<std::uint8_t>(config_.height - 1U);
    const std::uint8_t seg_remap = config_.flip_horizontal ? 0xA0U : 0xA1U;
    const std::uint8_t com_scan = config_.flip_vertical ? 0xC0U : 0xC8U;
    const std::uint8_t invert_cmd = config_.invert ? 0xA7U : 0xA6U;

    if (config_.controller == MonoOLEDController::SSD1306)
    {
        const std::array<std::uint8_t, 25> init_cmds{
            0xAEU,              // 关闭显示
            0xD5U, 0x80U,       // 时钟分频与晶振频率
            0xA8U, mux_ratio,   // 复用率(高度 - 1)
            0xD3U, 0x00U,       // 显示偏移 0
            0x40U,              // 起始行 0
            0x8DU, 0x14U,       // 使能内部电荷泵
            0x20U, 0x02U,       // 页寻址模式(Page Addressing Mode)
            seg_remap,          // 段重映射
            com_scan,           // COM 扫描方向
            0xDAU, config_.com_pins,    // COM 引脚配置
            0x81U, config_.contrast,    // 对比度
            0xD9U, 0xF1U,       // 预充电周期
            0xDBU, 0x40U,       // VCOMH 电平
            0xA4U,              // 输出跟随 RAM 内容
            invert_cmd,         // 正常/反色显示
            0xAFU,              // 开启显示
        };
        status = send_commands(init_cmds);
    }
    else
    {
        const std::array<std::uint8_t, 25> init_cmds{
            0xAEU,              // 关闭显示
            0xD5U, 0x80U,       // 时钟分频与晶振频率
            0xA8U, mux_ratio,   // 复用率(高度 - 1)
            0xD3U, 0x00U,       // 显示偏移 0
            0x40U,              // 起始行 0
            0xADU, 0x8BU,       // SH1106 内部 DC-DC 使能
            0x32U,              // 电荷泵输出电压 8.0V
            seg_remap,          // 段重映射
            com_scan,           // COM 扫描方向
            0xDAU, config_.com_pins,    // COM 引脚配置
            0x81U, config_.contrast,    // 对比度
            0xD9U, 0x22U,       // 预充电周期
            0xDBU, 0x35U,       // VCOMH 电平
            0xA4U,              // 输出跟随 RAM 内容
            invert_cmd,         // 正常/反色显示
            0xAFU,              // 开启显示
        };
        status = send_commands(init_cmds);
    }

    if (!status.is_ok())
    {
        return status;
    }

    initialized_ = true;
    clear();
    invalidate();
    return flush();
}

core::Status MonoOLED::display_on(bool on) noexcept
{
    if (!initialized_)
    {
        return {core::StatusCode::NotInitialized, core::Source::Device};
    }
    if (flushing_.load(std::memory_order_acquire))
    {
        return {core::StatusCode::Busy, core::Source::Device};
    }
    const std::uint8_t cmd = on ? 0xAFU : 0xAEU;
    return send_commands({&cmd, 1U});
}

core::Status MonoOLED::set_contrast(std::uint8_t contrast) noexcept
{
    if (!initialized_)
    {
        return {core::StatusCode::NotInitialized, core::Source::Device};
    }
    if (flushing_.load(std::memory_order_acquire))
    {
        return {core::StatusCode::Busy, core::Source::Device};
    }
    config_.contrast = contrast;
    const std::array<std::uint8_t, 2> cmds{0x81U, contrast};
    return send_commands(cmds);
}

core::Status MonoOLED::set_inverted(bool inverted) noexcept
{
    if (!initialized_)
    {
        return {core::StatusCode::NotInitialized, core::Source::Device};
    }
    if (flushing_.load(std::memory_order_acquire))
    {
        return {core::StatusCode::Busy, core::Source::Device};
    }
    config_.invert = inverted;
    const std::uint8_t cmd = inverted ? 0xA7U : 0xA6U;
    return send_commands({&cmd, 1U});
}

void MonoOLED::invalidate() noexcept
{
    dirty_pages_ = active_page_mask();
}

core::Status MonoOLED::flush() noexcept
{
    if (!initialized_)
    {
        return {core::StatusCode::NotInitialized, core::Source::Device};
    }
    if (flushing_.load(std::memory_order_acquire))
    {
        return {core::StatusCode::Busy, core::Source::Device};
    }

    const std::uint8_t active_dirty =
        static_cast<std::uint8_t>(dirty_pages_ & active_page_mask());
    const std::uint8_t pages = page_count();
    for (std::uint8_t page = 0U; page < pages; ++page)
    {
        const std::uint8_t page_bit = static_cast<std::uint8_t>(1U << page);
        if ((active_dirty & page_bit) == 0U)
        {
            continue;
        }

        tx_pages_[page][0] = I2C_CONTROL_DATA;
        std::memcpy(&tx_pages_[page][1], draw_buffer_[page], config_.width);

        std::uint8_t addr_cmds[3]{};
        build_page_addr_commands(page, addr_cmds);
        core::Status status = send_commands(addr_cmds);
        if (!status.is_ok())
        {
            return status;
        }

        status = send_page_data(tx_pages_[page], config_.width);
        if (!status.is_ok())
        {
            return status;
        }

        dirty_pages_ = static_cast<std::uint8_t>(dirty_pages_ & ~page_bit);
    }
    return core::Ok;
}

core::Status MonoOLED::flush_async(MonoOLEDFlushCompletion on_done) noexcept
{
    if (!initialized_)
    {
        return {core::StatusCode::NotInitialized, core::Source::Device};
    }
    if (flushing_.load(std::memory_order_acquire))
    {
        return {core::StatusCode::Busy, core::Source::Device};
    }

    const std::uint8_t active_dirty =
        static_cast<std::uint8_t>(dirty_pages_ & active_page_mask());
    if (active_dirty == 0U)
    {
        last_async_status_ = core::Ok;
        if (on_done.is_valid())
        {
            on_done(false, core::Ok);
        }
        return core::Ok;
    }

    // 双缓冲快照:在启动总线 DMA 前把脏页复制到 tx_pages_,并清空前台脏标记。
    // 之后主循环可以立即重绘下一帧,不会撕裂当前在途传输的页面。
    const std::uint8_t pages = page_count();
    for (std::uint8_t page = 0U; page < pages; ++page)
    {
        if ((active_dirty & static_cast<std::uint8_t>(1U << page)) != 0U)
        {
            tx_pages_[page][0] = I2C_CONTROL_DATA;
            std::memcpy(&tx_pages_[page][1], draw_buffer_[page], config_.width);
        }
    }

    const std::uint8_t first_page = find_next_dirty_page(active_dirty, 0U);
    dirty_pages_ = 0U;
    tx_dirty_mask_ = active_dirty;
    async_page_ = first_page;
    async_phase_ = AsyncPhase::SendingPageAddr;
    flush_completion_ = on_done;
    flushing_.store(true, std::memory_order_release);

    build_page_addr_commands(first_page, async_page_addr_cmds_);
    const core::Status submit_status = submit_commands_async(async_page_addr_cmds_);
    if (!submit_status.is_ok())
    {
        // 起始提交被同步拒绝(如 Busy/Unsupported):还原状态并把未发送脏页合并回前台
        dirty_pages_ = static_cast<std::uint8_t>(dirty_pages_ | tx_dirty_mask_);
        tx_dirty_mask_ = 0U;
        async_phase_ = AsyncPhase::Idle;
        flush_completion_ = {};
        flushing_.store(false, std::memory_order_release);
        return submit_status;
    }
    return core::Ok;
}

void MonoOLED::finish_async(bool in_isr, core::Status status) noexcept
{
    const MonoOLEDFlushCompletion cb = flush_completion_;
    flush_completion_ = {};
    tx_dirty_mask_ = 0U;
    async_phase_ = AsyncPhase::Idle;
    last_async_status_ = status;
    flushing_.store(false, std::memory_order_release);
    if (cb.is_valid())
    {
        cb(in_isr, status);
    }
}

void MonoOLED::on_transport_done(bool in_isr, core::Status status) noexcept
{
    if (!flushing_.load(std::memory_order_acquire))
    {
        return;
    }
    if (!status.is_ok())
    {
        finish_async(in_isr, status);
        return;
    }

    if (async_phase_ == AsyncPhase::SendingPageAddr)
    {
        async_phase_ = AsyncPhase::SendingPageData;
        const core::Status data_status =
            submit_page_data_async(tx_pages_[async_page_], config_.width);
        if (!data_status.is_ok())
        {
            finish_async(in_isr, data_status);
        }
        return;
    }

    if (async_phase_ == AsyncPhase::SendingPageData)
    {
        const std::uint8_t next_page =
            find_next_dirty_page(tx_dirty_mask_, static_cast<std::uint8_t>(async_page_ + 1U));
        if (next_page >= page_count())
        {
            finish_async(in_isr, core::Ok);
            return;
        }

        async_page_ = next_page;
        async_phase_ = AsyncPhase::SendingPageAddr;
        build_page_addr_commands(next_page, async_page_addr_cmds_);
        const core::Status addr_status = submit_commands_async(async_page_addr_cmds_);
        if (!addr_status.is_ok())
        {
            finish_async(in_isr, addr_status);
        }
    }
}

bool MonoOLED::is_flushing() const noexcept
{
    return flushing_.load(std::memory_order_acquire);
}

core::Status MonoOLED::last_async_status() const noexcept
{
    (void)flushing_.load(std::memory_order_acquire);
    return last_async_status_;
}

bool MonoOLED::is_initialized() const noexcept
{
    return initialized_;
}

std::uint8_t MonoOLED::width() const noexcept
{
    return config_.width;
}

std::uint8_t MonoOLED::height() const noexcept
{
    return config_.height;
}

std::uint8_t MonoOLED::page_count() const noexcept
{
    return static_cast<std::uint8_t>(config_.height / 8U);
}

std::uint8_t MonoOLED::dirty_mask() const noexcept
{
    return static_cast<std::uint8_t>(dirty_pages_ & active_page_mask());
}

void MonoOLED::clear() noexcept
{
    fill(false);
}

void MonoOLED::fill(bool on) noexcept
{
    const std::uint8_t fill_byte = on ? 0xFFU : 0x00U;
    const std::uint8_t pages = page_count();
    for (std::uint8_t page = 0U; page < pages; ++page)
    {
        std::memset(draw_buffer_[page], fill_byte, config_.width);
    }
    dirty_pages_ = active_page_mask();
}

void MonoOLED::set_pixel(std::int16_t x, std::int16_t y, bool on) noexcept
{
    if (x < 0 || y < 0 ||
        x >= static_cast<std::int16_t>(config_.width) ||
        y >= static_cast<std::int16_t>(config_.height))
    {
        return;
    }

    const std::uint8_t page = static_cast<std::uint8_t>(y / 8);
    const std::uint8_t bit_mask = static_cast<std::uint8_t>(1U << (y & 0x07));
    const std::uint8_t col = static_cast<std::uint8_t>(x);
    if (on)
    {
        draw_buffer_[page][col] = static_cast<std::uint8_t>(draw_buffer_[page][col] | bit_mask);
    }
    else
    {
        draw_buffer_[page][col] = static_cast<std::uint8_t>(draw_buffer_[page][col] & ~bit_mask);
    }
    dirty_pages_ = static_cast<std::uint8_t>(dirty_pages_ | static_cast<std::uint8_t>(1U << page));
}

bool MonoOLED::get_pixel(std::int16_t x, std::int16_t y) const noexcept
{
    if (x < 0 || y < 0 ||
        x >= static_cast<std::int16_t>(config_.width) ||
        y >= static_cast<std::int16_t>(config_.height))
    {
        return false;
    }

    const std::uint8_t page = static_cast<std::uint8_t>(y / 8);
    const std::uint8_t bit_mask = static_cast<std::uint8_t>(1U << (y & 0x07));
    return (draw_buffer_[page][static_cast<std::uint8_t>(x)] & bit_mask) != 0U;
}

void MonoOLED::draw_hline(std::int16_t x, std::int16_t y, std::int16_t w, bool on) noexcept
{
    if (w <= 0 || y < 0 || y >= static_cast<std::int16_t>(config_.height))
    {
        return;
    }
    const std::int16_t x_start = std::max<std::int16_t>(x, 0);
    const std::int16_t x_end =
        std::min<std::int16_t>(static_cast<std::int16_t>(x + w), static_cast<std::int16_t>(config_.width));
    for (std::int16_t px = x_start; px < x_end; ++px)
    {
        set_pixel(px, y, on);
    }
}

void MonoOLED::draw_vline(std::int16_t x, std::int16_t y, std::int16_t h, bool on) noexcept
{
    if (h <= 0 || x < 0 || x >= static_cast<std::int16_t>(config_.width))
    {
        return;
    }
    const std::int16_t y_start = std::max<std::int16_t>(y, 0);
    const std::int16_t y_end =
        std::min<std::int16_t>(static_cast<std::int16_t>(y + h), static_cast<std::int16_t>(config_.height));
    for (std::int16_t py = y_start; py < y_end; ++py)
    {
        set_pixel(x, py, on);
    }
}

void MonoOLED::draw_line(std::int16_t x0, std::int16_t y0,
                         std::int16_t x1, std::int16_t y1, bool on) noexcept
{
    const std::int16_t dx = static_cast<std::int16_t>(std::abs(x1 - x0));
    const std::int16_t sx = x0 < x1 ? 1 : -1;
    const std::int16_t dy = static_cast<std::int16_t>(-std::abs(y1 - y0));
    const std::int16_t sy = y0 < y1 ? 1 : -1;
    std::int32_t err = static_cast<std::int32_t>(dx) + static_cast<std::int32_t>(dy);

    for (;;)
    {
        set_pixel(x0, y0, on);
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
}

void MonoOLED::draw_rect(std::int16_t x, std::int16_t y,
                         std::int16_t w, std::int16_t h, bool on) noexcept
{
    if (w <= 0 || h <= 0)
    {
        return;
    }
    draw_hline(x, y, w, on);
    if (h > 1)
    {
        draw_hline(x, static_cast<std::int16_t>(y + h - 1), w, on);
    }
    if (h > 2)
    {
        draw_vline(x, static_cast<std::int16_t>(y + 1), static_cast<std::int16_t>(h - 2), on);
        if (w > 1)
        {
            draw_vline(static_cast<std::int16_t>(x + w - 1),
                       static_cast<std::int16_t>(y + 1),
                       static_cast<std::int16_t>(h - 2), on);
        }
    }
}

void MonoOLED::fill_rect(std::int16_t x, std::int16_t y,
                         std::int16_t w, std::int16_t h, bool on) noexcept
{
    if (w <= 0 || h <= 0)
    {
        return;
    }
    for (std::int16_t row = 0; row < h; ++row)
    {
        draw_hline(x, static_cast<std::int16_t>(y + row), w, on);
    }
}

void MonoOLED::draw_circle(std::int16_t cx, std::int16_t cy, std::int16_t r, bool on) noexcept
{
    if (r < 0)
    {
        return;
    }
    if (r == 0)
    {
        set_pixel(cx, cy, on);
        return;
    }

    std::int16_t x = r;
    std::int16_t y = 0;
    std::int32_t err = 1 - r;
    while (x >= y)
    {
        set_pixel(static_cast<std::int16_t>(cx + x), static_cast<std::int16_t>(cy + y), on);
        set_pixel(static_cast<std::int16_t>(cx + y), static_cast<std::int16_t>(cy + x), on);
        set_pixel(static_cast<std::int16_t>(cx - y), static_cast<std::int16_t>(cy + x), on);
        set_pixel(static_cast<std::int16_t>(cx - x), static_cast<std::int16_t>(cy + y), on);
        set_pixel(static_cast<std::int16_t>(cx - x), static_cast<std::int16_t>(cy - y), on);
        set_pixel(static_cast<std::int16_t>(cx - y), static_cast<std::int16_t>(cy - x), on);
        set_pixel(static_cast<std::int16_t>(cx + y), static_cast<std::int16_t>(cy - x), on);
        set_pixel(static_cast<std::int16_t>(cx + x), static_cast<std::int16_t>(cy - y), on);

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
}

void MonoOLED::draw_progress_bar(std::int16_t x, std::int16_t y,
                                 std::int16_t w, std::int16_t h, float ratio) noexcept
{
    if (w < 4 || h < 4)
    {
        return;
    }
    const float clamped = std::clamp(ratio, 0.0f, 1.0f);
    draw_rect(x, y, w, h, true);
    fill_rect(static_cast<std::int16_t>(x + 1),
              static_cast<std::int16_t>(y + 1),
              static_cast<std::int16_t>(w - 2),
              static_cast<std::int16_t>(h - 2),
              false);

    const std::int16_t inner_w = static_cast<std::int16_t>(w - 4);
    const std::int16_t fill_w =
        static_cast<std::int16_t>(static_cast<float>(inner_w) * clamped + 0.5f);
    if (fill_w > 0)
    {
        fill_rect(static_cast<std::int16_t>(x + 2),
                  static_cast<std::int16_t>(y + 2),
                  fill_w,
                  static_cast<std::int16_t>(h - 4),
                  true);
    }
}

void MonoOLED::draw_bitmap(std::int16_t x, std::int16_t y, std::int16_t w, std::int16_t h,
                           std::span<const std::uint8_t> bits,
                           BitmapFontLayout layout, bool on) noexcept
{
    if (w <= 0 || h <= 0 || bits.empty())
    {
        return;
    }

    if (layout == BitmapFontLayout::ColumnMajorLSB)
    {
        const std::size_t pages_per_col = (static_cast<std::size_t>(h) + 7U) / 8U;
        if (bits.size() < static_cast<std::size_t>(w) * pages_per_col)
        {
            return;
        }
        for (std::int16_t col = 0; col < w; ++col)
        {
            for (std::int16_t row = 0; row < h; ++row)
            {
                const std::size_t byte_index =
                    static_cast<std::size_t>(col) * pages_per_col +
                    static_cast<std::size_t>(row / 8);
                const bool bit_set = (bits[byte_index] & (1U << (row & 0x07))) != 0U;
                if (bit_set)
                {
                    set_pixel(static_cast<std::int16_t>(x + col),
                              static_cast<std::int16_t>(y + row), on);
                }
            }
        }
    }
    else
    {
        const std::size_t bytes_per_row = (static_cast<std::size_t>(w) + 7U) / 8U;
        if (bits.size() < static_cast<std::size_t>(h) * bytes_per_row)
        {
            return;
        }
        for (std::int16_t row = 0; row < h; ++row)
        {
            for (std::int16_t col = 0; col < w; ++col)
            {
                const std::size_t byte_index =
                    static_cast<std::size_t>(row) * bytes_per_row +
                    static_cast<std::size_t>(col / 8);
                const std::uint8_t bit_mask = static_cast<std::uint8_t>(0x80U >> (col & 0x07));
                if ((bits[byte_index] & bit_mask) != 0U)
                {
                    set_pixel(static_cast<std::int16_t>(x + col),
                              static_cast<std::int16_t>(y + row), on);
                }
            }
        }
    }
}

void MonoOLED::draw_glyph_bits(std::int16_t x, std::int16_t y, std::uint8_t w, std::uint8_t h,
                               std::span<const std::uint8_t> glyph_bits,
                               BitmapFontLayout layout, bool on, bool draw_bg) noexcept
{
    if (layout == BitmapFontLayout::ColumnMajorLSB)
    {
        const std::size_t pages_per_col = (static_cast<std::size_t>(h) + 7U) / 8U;
        if (glyph_bits.size() < static_cast<std::size_t>(w) * pages_per_col)
        {
            return;
        }
        for (std::uint8_t col = 0U; col < w; ++col)
        {
            for (std::uint8_t row = 0U; row < h; ++row)
            {
                const std::size_t byte_index =
                    static_cast<std::size_t>(col) * pages_per_col +
                    static_cast<std::size_t>(row / 8U);
                const bool bit_set = (glyph_bits[byte_index] & (1U << (row & 0x07U))) != 0U;
                if (bit_set)
                {
                    set_pixel(static_cast<std::int16_t>(x + col),
                              static_cast<std::int16_t>(y + row), on);
                }
                else if (draw_bg)
                {
                    set_pixel(static_cast<std::int16_t>(x + col),
                              static_cast<std::int16_t>(y + row), !on);
                }
            }
        }
    }
    else
    {
        const std::size_t bytes_per_row = (static_cast<std::size_t>(w) + 7U) / 8U;
        if (glyph_bits.size() < static_cast<std::size_t>(h) * bytes_per_row)
        {
            return;
        }
        for (std::uint8_t row = 0U; row < h; ++row)
        {
            for (std::uint8_t col = 0U; col < w; ++col)
            {
                const std::size_t byte_index =
                    static_cast<std::size_t>(row) * bytes_per_row +
                    static_cast<std::size_t>(col / 8U);
                const std::uint8_t bit_mask = static_cast<std::uint8_t>(0x80U >> (col & 0x07U));
                if ((glyph_bits[byte_index] & bit_mask) != 0U)
                {
                    set_pixel(static_cast<std::int16_t>(x + col),
                              static_cast<std::int16_t>(y + row), on);
                }
                else if (draw_bg)
                {
                    set_pixel(static_cast<std::int16_t>(x + col),
                              static_cast<std::int16_t>(y + row), !on);
                }
            }
        }
    }
}

void MonoOLED::draw_char(std::int16_t x, std::int16_t y, char ch,
                         const BitmapFont &font, bool on, bool draw_bg) noexcept
{
    if (!font.is_valid())
    {
        return;
    }

    const std::span<const std::uint8_t> glyph_bits = font.glyph(ch);
    if (glyph_bits.empty())
    {
        if (draw_bg)
        {
            fill_rect(x, y, font.width, font.height, !on);
        }
        return;
    }
    draw_glyph_bits(x, y, font.width, font.height, glyph_bits, font.layout, on, draw_bg);
}

void MonoOLED::draw_text(std::int16_t x, std::int16_t y, std::string_view text,
                         const BitmapFont &font, bool on, bool draw_bg) noexcept
{
    if (!font.is_valid())
    {
        return;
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
        draw_char(cursor_x, cursor_y, ch, font, on, draw_bg);
        cursor_x = static_cast<std::int16_t>(cursor_x + font.width);
    }
}

std::uint8_t MonoOLED::draw_codepoint(std::int16_t x, std::int16_t y, char32_t codepoint,
                                      const UnicodeBitmapFont &font,
                                      bool on, bool draw_bg) noexcept
{
    if (!font.is_valid())
    {
        return 0U;
    }

    if (codepoint < 0x80U && font.ascii_fallback != nullptr && font.ascii_fallback->is_valid())
    {
        const BitmapFont &ascii = *font.ascii_fallback;
        const std::uint8_t line_h = std::max(font.height, ascii.height);
        const std::int16_t y_offset =
            static_cast<std::int16_t>((static_cast<int>(line_h) - static_cast<int>(ascii.height)) / 2);
        if (draw_bg && line_h > ascii.height)
        {
            fill_rect(x, y, ascii.width, line_h, !on);
        }
        draw_char(x, static_cast<std::int16_t>(y + y_offset),
                  static_cast<char>(codepoint), ascii, on, draw_bg);
        return ascii.width;
    }

    const std::span<const std::uint8_t> glyph_bits = font.glyph(codepoint);
    if (!glyph_bits.empty())
    {
        draw_glyph_bits(x, y, font.width, font.height, glyph_bits, font.layout, on, draw_bg);
        return font.width;
    }

    // 缺字占位方框(tofu box),便于快速定位未收录字符
    if (draw_bg)
    {
        fill_rect(x, y, font.width, font.height, !on);
    }
    if (font.width >= 4U && font.height >= 4U)
    {
        draw_rect(static_cast<std::int16_t>(x + 1),
                  static_cast<std::int16_t>(y + 1),
                  static_cast<std::int16_t>(font.width - 2),
                  static_cast<std::int16_t>(font.height - 2),
                  on);
    }
    else
    {
        draw_rect(x, y, font.width, font.height, on);
    }
    return font.width;
}

void MonoOLED::draw_text(std::int16_t x, std::int16_t y, std::string_view utf8_text,
                         const UnicodeBitmapFont &font, bool on, bool draw_bg) noexcept
{
    if (!font.is_valid())
    {
        return;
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
        const std::uint8_t advance =
            draw_codepoint(cursor_x, cursor_y, codepoint, font, on, draw_bg);
        cursor_x = static_cast<std::int16_t>(cursor_x + advance);
    }
}

std::span<const std::uint8_t> MonoOLED::page_data(std::uint8_t page) const noexcept
{
    if (page >= page_count())
    {
        return {};
    }
    return {draw_buffer_[page], config_.width};
}

void MonoOLED::write_page(std::uint8_t page, std::span<const std::uint8_t> data,
                          std::uint8_t x_offset) noexcept
{
    if (page >= page_count() || x_offset >= config_.width || data.empty())
    {
        return;
    }
    const std::size_t max_copy = static_cast<std::size_t>(config_.width - x_offset);
    const std::size_t copy_len = std::min(max_copy, data.size());
    std::memcpy(&draw_buffer_[page][x_offset], data.data(), copy_len);
    dirty_pages_ = static_cast<std::uint8_t>(dirty_pages_ | static_cast<std::uint8_t>(1U << page));
}

// ---- MonoOLEDI2C ----

MonoOLEDI2C::MonoOLEDI2C(pal::I2CPort &i2c, const MonoOLEDI2CConfig &config,
                         pal::GPIO *gpio, pal::Clock *clock) noexcept
    : MonoOLED{config.panel},
      i2c_{i2c},
      i2c_config_{config},
      gpio_{gpio},
      clock_{clock}
{
    i2c_cmd_buf_[0] = I2C_CONTROL_CMD;
}

core::Status MonoOLEDI2C::init_transport() noexcept
{
    if (i2c_config_.address == 0U || i2c_config_.address > 0x7FU)
    {
        return {core::StatusCode::InvalidArgument, core::Source::Device};
    }
    return pulse_reset(gpio_, i2c_config_.rst, clock_);
}

core::Status MonoOLEDI2C::send_commands(std::span<const std::uint8_t> cmds) noexcept
{
    if (cmds.empty())
    {
        return core::Ok;
    }
    if (cmds.size() > sizeof(i2c_cmd_buf_) - 1U)
    {
        return {core::StatusCode::InvalidArgument, core::Source::Device};
    }
    i2c_cmd_buf_[0] = I2C_CONTROL_CMD;
    std::memcpy(&i2c_cmd_buf_[1], cmds.data(), cmds.size());
    return i2c_.write(i2c_config_.address, i2c_cmd_buf_, 1U + cmds.size(),
                      panel_config().io_timeout);
}

core::Status MonoOLEDI2C::send_page_data(const std::uint8_t *page_with_prefix,
                                         std::uint8_t width) noexcept
{
    return i2c_.write(i2c_config_.address, page_with_prefix,
                      static_cast<std::size_t>(1U) + width, panel_config().io_timeout);
}

core::Status MonoOLEDI2C::submit_commands_async(std::span<const std::uint8_t> cmds) noexcept
{
    if (cmds.empty() || cmds.size() > sizeof(i2c_cmd_buf_) - 1U)
    {
        return {core::StatusCode::InvalidArgument, core::Source::Device};
    }
    i2c_cmd_buf_[0] = I2C_CONTROL_CMD;
    std::memcpy(&i2c_cmd_buf_[1], cmds.data(), cmds.size());

    const pal::I2CRequest req{i2c_config_.address, i2c_cmd_buf_, 1U + cmds.size(), nullptr, 0U};
    return i2c_.submit(
        req,
        pal::I2CCompletion{
            [this](bool in_isr, core::Status status) noexcept
            {
                on_transport_done(in_isr, status);
            }});
}

core::Status MonoOLEDI2C::submit_page_data_async(const std::uint8_t *page_with_prefix,
                                                 std::uint8_t width) noexcept
{
    const pal::I2CRequest req{i2c_config_.address, page_with_prefix,
                              static_cast<std::size_t>(1U) + width, nullptr, 0U};
    return i2c_.submit(
        req,
        pal::I2CCompletion{
            [this](bool in_isr, core::Status status) noexcept
            {
                on_transport_done(in_isr, status);
            }});
}

// ---- MonoOLEDSPI ----

MonoOLEDSPI::MonoOLEDSPI(pal::SPIPort &spi, pal::GPIO &gpio,
                         const MonoOLEDSPIConfig &config, pal::Clock *clock) noexcept
    : MonoOLED{config.panel},
      spi_{spi},
      gpio_{gpio},
      spi_config_{config},
      clock_{clock},
      cs_pin_{config.cs.is_valid() ? pal::CSPin{gpio, config.cs, true} : pal::CSPin{}}
{
}

const pal::CSPin *MonoOLEDSPI::cs_ptr() const noexcept
{
    return cs_pin_.is_valid() ? &cs_pin_ : nullptr;
}

core::Status MonoOLEDSPI::init_transport() noexcept
{
    if (!spi_config_.dc.is_valid())
    {
        return {core::StatusCode::InvalidArgument, core::Source::Device};
    }
    core::Status status = gpio_.set_output(spi_config_.dc, pal::PinOutputType::PushPull,
                                           false, pal::PinSpeed::High);
    if (!status.is_ok())
    {
        return status;
    }
    if (spi_config_.cs.is_valid())
    {
        status = gpio_.set_output(spi_config_.cs, pal::PinOutputType::PushPull,
                                  true, pal::PinSpeed::High);
        if (!status.is_ok())
        {
            return status;
        }
    }
    return pulse_reset(&gpio_, spi_config_.rst, clock_);
}

core::Status MonoOLEDSPI::send_commands(std::span<const std::uint8_t> cmds) noexcept
{
    if (cmds.empty())
    {
        return core::Ok;
    }
    gpio_.write(spi_config_.dc, false);
    return spi_.write(cs_ptr(), cmds, panel_config().io_timeout);
}

core::Status MonoOLEDSPI::send_page_data(const std::uint8_t *page_with_prefix,
                                         std::uint8_t width) noexcept
{
    gpio_.write(spi_config_.dc, true);
    return spi_.write(cs_ptr(), {&page_with_prefix[1], width}, panel_config().io_timeout);
}

core::Status MonoOLEDSPI::submit_commands_async(std::span<const std::uint8_t> cmds) noexcept
{
    if (cmds.empty() || cmds.size() > sizeof(spi_cmd_buf_))
    {
        return {core::StatusCode::InvalidArgument, core::Source::Device};
    }
    std::memcpy(spi_cmd_buf_, cmds.data(), cmds.size());
    gpio_.write(spi_config_.dc, false);

    async_segment_ = pal::SPISegment{spi_cmd_buf_, cmds.size(), nullptr, 0U};
    const pal::SPIRequest req{cs_ptr(), {&async_segment_, 1U}};
    return spi_.submit(
        req,
        pal::SPICompletion{
            [this](bool in_isr, core::Status status) noexcept
            {
                on_transport_done(in_isr, status);
            }});
}

core::Status MonoOLEDSPI::submit_page_data_async(const std::uint8_t *page_with_prefix,
                                                 std::uint8_t width) noexcept
{
    gpio_.write(spi_config_.dc, true);
    async_segment_ = pal::SPISegment{&page_with_prefix[1], width, nullptr, 0U};
    const pal::SPIRequest req{cs_ptr(), {&async_segment_, 1U}};
    return spi_.submit(
        req,
        pal::SPICompletion{
            [this](bool in_isr, core::Status status) noexcept
            {
                on_transport_done(in_isr, status);
            }});
}
}    // namespace unimux::device
