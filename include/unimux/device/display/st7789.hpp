// ================================================================================
//
//           ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
//           ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
//           ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
//           ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
//           ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
//            ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
//
// ================================================================================
/**
 * @file st7789.hpp
 * @brief 提供 ST7789 彩色 TFT LCD (RGB565, 4 线 SPI) 显示驱动。
 * @date 2026-12-22
 * @details 采用无全屏显存的直接窗口推送架构(驱动自身仅占约 1 KB 内存),
 *          内置常见面板预设与四向旋转偏移自动换算,支持可选 GPIO/PWM 背光控制、
 *          同步/异步分片链式 DMA 像素流(可直接对接 LVGL flush_cb)、几何绘图,
 *          以及复用 BitmapFont / UnicodeBitmapFont 的彩色中英文渲染。
 */
#pragma once
#include "unimux/core/callback.hpp"
#include "unimux/core/status.hpp"
#include "unimux/core/time.hpp"
#include "unimux/device/display/bitmap_font.hpp"
#include "unimux/device/display/color565.hpp"
#include "unimux/pal/ports/clock.hpp"
#include "unimux/pal/ports/gpio.hpp"
#include "unimux/pal/ports/pwm.hpp"
#include "unimux/pal/ports/spi.hpp"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

namespace unimux::device
{
/**
 * @brief ST7789 屏幕旋转角度(顺时针)
 */
enum class ST7789Rotation : std::uint8_t
{
    Deg0 = 0U,      ///< 0°(原生竖屏方向)
    Deg90 = 1U,     ///< 90°(横屏)
    Deg180 = 2U,    ///< 180°(倒置竖屏)
    Deg270 = 3U,    ///< 270°(反向横屏)
};

/**
 * @brief ST7789 面板原生物理参数(以 Deg0 方向定义在 240x320 GRAM 中的区域)
 */
struct ST7789Panel
{
    std::uint16_t width{240U};     ///< 原生宽度(像素, 1..240)
    std::uint16_t height{320U};    ///< 原生高度(像素, 1..320)
    std::uint16_t x_offset{0U};    ///< 原生 Deg0 X 偏移(像素)
    std::uint16_t y_offset{0U};    ///< 原生 Deg0 Y 偏移(像素)
    bool invert{true};             ///< IPS 面板通常默认反显(INVON 0x21)
    bool bgr{false};               ///< 是否使用 BGR 子像素序(MADCTL bit 3)
};

/// 常见 2.0" / 2.4" ST7789 240x320 面板预设
inline constexpr ST7789Panel ST7789_240X320{240U, 320U, 0U, 0U, true, false};

/// 常见 1.3" / 1.54" ST7789 240x240 面板预设(180° 自动 +80 行, 270° 自动 +80 列)
inline constexpr ST7789Panel ST7789_240X240{240U, 240U, 0U, 0U, true, false};

/// 常见 1.69" ST7789 240x280 圆角面板预设
inline constexpr ST7789Panel ST7789_240X280{240U, 280U, 0U, 20U, true, false};

/// 常见 1.14" ST7789 135x240 条形面板预设
inline constexpr ST7789Panel ST7789_135X240{135U, 240U, 52U, 40U, true, false};

/// 常见 1.47" ST7789 172x320 圆角面板预设
inline constexpr ST7789Panel ST7789_172X320{172U, 320U, 34U, 0U, true, false};

/**
 * @brief ST7789 连接与传输配置
 */
struct ST7789Config
{
    ST7789Panel panel{ST7789_240X240};                   ///< 面板物理参数与预设
    ST7789Rotation rotation{ST7789Rotation::Deg0};       ///< 初始旋转角度
    pal::Pin cs{pal::NO_PIN};                            ///< 片选引脚(7 针无 CS 模块可留 NO_PIN)
    pal::Pin dc{pal::NO_PIN};                            ///< 数据/命令选择引脚(必须配置:低=命令,高=数据)
    pal::Pin rst{pal::NO_PIN};                           ///< 可选硬件复位引脚(低电平复位),无则 NO_PIN
    pal::Pin bl{pal::NO_PIN};                            ///< 可选 GPIO 背光控制引脚(未传 PWM 时生效)
    bool bl_active_high{true};                           ///< GPIO 背光有效电平(true 高电平亮)
    std::size_t max_dma_chunk{256U};                     ///< 异步 DMA 单片上限(字节,须为 2..65534 的偶数;HAL1 默认 256 兼容 DTCMRAM)
    core::Duration io_timeout{core::ms{100}};            ///< 同步 SPI 传输超时时长
};

/// 异步像素推送完成回调
using ST7789Completion = core::Callback<void(bool in_isr, core::Status status) noexcept>;

/**
 * @brief ST7789 彩色 TFT LCD 驱动(RGB565, 4 线 SPI)
 */
class ST7789
{
public:
    static constexpr std::uint16_t GRAM_WIDTH = 240U;      ///< 控制器内部 GRAM 宽度
    static constexpr std::uint16_t GRAM_HEIGHT = 320U;     ///< 控制器内部 GRAM 高度
    static constexpr std::size_t SCRATCH_BYTES = 512U;     ///< 内部行/色块临时缓冲字节数

    /**
     * @brief 绑定 SPI 端口、GPIO 端口与可选时钟/PWM 背光资源
     * @param spi SPI 端口,生命周期须覆盖本对象
     * @param gpio 提供 DC/CS/RST/BL 操作的 GPIO 端口,生命周期须覆盖本对象
     * @param config 面板与引脚配置(必须指定有效 dc 引脚)
     * @param clock 用于复位与 SLPOUT 时序延时的单调时钟(可选)
     * @param backlight_pwm 可选背光调光 PWM 端口(传入后优先用于背光与亮度控制)
     */
    explicit ST7789(pal::SPIPort &spi, pal::GPIO &gpio,
                    const ST7789Config &config = {},
                    pal::Clock *clock = nullptr,
                    pal::PWMPort *backlight_pwm = nullptr) noexcept;

    /// 不可拷贝:内部持有总线引用、临时缓冲与异步 DMA 状态机
    ST7789(const ST7789 &) = delete;
    ST7789 &operator=(const ST7789 &) = delete;

    // ---- 生命周期与面板控制 ----

    /**
     * @brief 配置引脚、执行复位与初始化序列、设置旋转方向并打开显示与背光
     * @return 成功返回 Ok;配置非法返回 InvalidArgument;正异步刷屏返回 Busy
     */
    [[nodiscard]] core::Status init() noexcept;

    /**
     * @brief 动态设置屏幕旋转角度并自动换算 GRAM 行列偏移
     * @param rotation 目标旋转角度
     * @return 操作状态
     */
    [[nodiscard]] core::Status set_rotation(ST7789Rotation rotation) noexcept;

    /**
     * @brief 开关显示输出(0x29 DISPON / 0x28 DISPOFF)
     * @param on true 开启显示;false 关闭显示
     * @return 操作状态
     */
    [[nodiscard]] core::Status display_on(bool on) noexcept;

    /**
     * @brief 进入或退出休眠模式(0x10 SLPIN / 0x11 SLPOUT)
     * @param sleep true 休眠;false 唤醒并等待 120 ms(若提供 clock)
     * @return 操作状态
     */
    [[nodiscard]] core::Status set_sleep(bool sleep) noexcept;

    /**
     * @brief 设置显示反色(0x21 INVON / 0x20 INVOFF)
     * @param inverted true 反色;false 正常
     * @return 操作状态
     */
    [[nodiscard]] core::Status set_inverted(bool inverted) noexcept;

    /**
     * @brief 开关背光(优先使用 PWM,否则使用 GPIO bl 引脚)
     * @param on true 打开背光;false 关闭背光
     * @return 成功返回 Ok;未配置任何背光资源返回 Unsupported
     */
    [[nodiscard]] core::Status set_backlight(bool on) noexcept;

    /**
     * @brief 设置背光亮度(0.0~1.0, 自动钳位)
     * @param ratio 亮度比例(使用 PWM 时无级调光;仅配 GPIO 时 > 0 亮 / <= 0 灭)
     * @return 成功返回 Ok;未配置任何背光资源返回 Unsupported
     */
    [[nodiscard]] core::Status set_brightness(float ratio) noexcept;

    // ---- 状态查询 ----

    [[nodiscard]] bool is_initialized() const noexcept;
    [[nodiscard]] bool is_busy() const noexcept;
    [[nodiscard]] core::Status last_async_status() const noexcept;
    [[nodiscard]] std::uint16_t width() const noexcept;
    [[nodiscard]] std::uint16_t height() const noexcept;
    [[nodiscard]] ST7789Rotation rotation() const noexcept;
    [[nodiscard]] std::uint16_t offset_x() const noexcept;
    [[nodiscard]] std::uint16_t offset_y() const noexcept;

    // ---- 窗口与像素流推送(天然适配 LVGL flush_cb) ----

    /**
     * @brief 设置当前写入窗口(闭区间 [x0..x1, y0..y1])并发送 RAMWR(0x2C)
     * @param x0 起始列
     * @param y0 起始行
     * @param x1 结束列(含)
     * @param y1 结束行(含)
     * @return 操作状态
     */
    [[nodiscard]] core::Status set_window(std::uint16_t x0, std::uint16_t y0,
                                          std::uint16_t x1, std::uint16_t y1) noexcept;

    /**
     * @brief 用纯色填充整个屏幕
     * @param color RGB565 颜色
     * @return 操作状态
     */
    [[nodiscard]] core::Status fill_screen(Color565 color) noexcept;

    /**
     * @brief 用纯色填充矩形区域(自动越界裁剪)
     * @param x 左上角 X
     * @param y 左上角 Y
     * @param w 宽度(像素)
     * @param h 高度(像素)
     * @param color RGB565 颜色
     * @return 操作状态
     */
    [[nodiscard]] core::Status fill_rect(std::int16_t x, std::int16_t y,
                                         std::int16_t w, std::int16_t h,
                                         Color565 color) noexcept;

    /**
     * @brief 同步推送主机字节序 RGB565 像素块到指定窗口(驱动内部完成字节序交换)
     * @param x 左上角 X
     * @param y 左上角 Y
     * @param w 宽度(像素)
     * @param h 高度(像素)
     * @param pixels 像素数组(长度须 >= w * h)
     * @return 操作状态
     */
    [[nodiscard]] core::Status push_pixels(std::uint16_t x, std::uint16_t y,
                                           std::uint16_t w, std::uint16_t h,
                                           std::span<const Color565> pixels) noexcept;

    /**
     * @brief 同步推送已是大端字节序的 RGB565 字节流到指定窗口(零交换开销)
     * @param x 左上角 X
     * @param y 左上角 Y
     * @param w 宽度(像素)
     * @param h 高度(像素)
     * @param rgb565_be 大端像素字节流(长度须 >= w * h * 2)
     * @return 操作状态
     */
    [[nodiscard]] core::Status push_pixels_be(std::uint16_t x, std::uint16_t y,
                                              std::uint16_t w, std::uint16_t h,
                                              std::span<const std::uint8_t> rgb565_be) noexcept;

    /**
     * @brief 异步分片 DMA 推送主机字节序 RGB565 像素块(内部按片交换字节序)
     * @param x 左上角 X
     * @param y 左上角 Y
     * @param w 宽度(像素)
     * @param h 高度(像素)
     * @param pixels 像素数组(在回调触发前须保持有效)
     * @param on_done 完成回调(可选,通常在 DMA 中断中触发)
     * @return 已受理返回 Ok
     */
    [[nodiscard]] core::Status push_pixels_async(std::uint16_t x, std::uint16_t y,
                                                 std::uint16_t w, std::uint16_t h,
                                                 std::span<const Color565> pixels,
                                                 ST7789Completion on_done = {}) noexcept;

    /**
     * @brief 异步分片 DMA 推送已是大端字节序的 RGB565 字节流(支持大块零拷贝直推)
     * @param x 左上角 X
     * @param y 左上角 Y
     * @param w 宽度(像素)
     * @param h 高度(像素)
     * @param rgb565_be 大端像素字节流(在回调触发前须保持有效;max_dma_chunk > 256 时须 DMA 可达内存)
     * @param on_done 完成回调(可选,通常在 DMA 中断中触发)
     * @return 已受理返回 Ok
     */
    [[nodiscard]] core::Status push_pixels_be_async(std::uint16_t x, std::uint16_t y,
                                                    std::uint16_t w, std::uint16_t h,
                                                    std::span<const std::uint8_t> rgb565_be,
                                                    ST7789Completion on_done = {}) noexcept;

    // ---- 几何绘图原语 ----

    [[nodiscard]] core::Status draw_pixel(std::int16_t x, std::int16_t y,
                                          Color565 color) noexcept;
    [[nodiscard]] core::Status draw_hline(std::int16_t x, std::int16_t y,
                                          std::int16_t w, Color565 color) noexcept;
    [[nodiscard]] core::Status draw_vline(std::int16_t x, std::int16_t y,
                                          std::int16_t h, Color565 color) noexcept;
    [[nodiscard]] core::Status draw_line(std::int16_t x0, std::int16_t y0,
                                         std::int16_t x1, std::int16_t y1,
                                         Color565 color) noexcept;
    [[nodiscard]] core::Status draw_rect(std::int16_t x, std::int16_t y,
                                         std::int16_t w, std::int16_t h,
                                         Color565 color) noexcept;
    [[nodiscard]] core::Status draw_circle(std::int16_t cx, std::int16_t cy,
                                           std::int16_t r, Color565 color) noexcept;
    [[nodiscard]] core::Status fill_circle(std::int16_t cx, std::int16_t cy,
                                           std::int16_t r, Color565 color) noexcept;
    [[nodiscard]] core::Status draw_progress_bar(std::int16_t x, std::int16_t y,
                                                 std::int16_t w, std::int16_t h,
                                                 float ratio,
                                                 Color565 fg,
                                                 Color565 bg = color565::DARK_GRAY,
                                                 Color565 border = color565::WHITE) noexcept;

    // ---- 位图与双字库文本渲染(复用现有英文 BitmapFont 与中文 UnicodeBitmapFont) ----

    /**
     * @brief 绘制单色位图(draw_bg = true 时走窗口块刷,无闪烁)
     */
    [[nodiscard]] core::Status draw_bitmap(std::int16_t x, std::int16_t y,
                                           std::int16_t w, std::int16_t h,
                                           std::span<const std::uint8_t> bits,
                                           BitmapFontLayout layout,
                                           Color565 fg,
                                           Color565 bg = color565::BLACK,
                                           bool draw_bg = false) noexcept;

    /**
     * @brief 使用 BitmapFont 绘制单个 ASCII 字符
     */
    [[nodiscard]] core::Status draw_char(std::int16_t x, std::int16_t y, char ch,
                                         const BitmapFont &font,
                                         Color565 fg,
                                         Color565 bg = color565::BLACK,
                                         bool draw_bg = true) noexcept;

    /**
     * @brief 使用 BitmapFont 绘制 ASCII 字符串(支持 '\n' 换行)
     */
    [[nodiscard]] core::Status draw_text(std::int16_t x, std::int16_t y,
                                         std::string_view text,
                                         const BitmapFont &font,
                                         Color565 fg,
                                         Color565 bg = color565::BLACK,
                                         bool draw_bg = true) noexcept;

    /**
     * @brief 使用 UnicodeBitmapFont 绘制单个 Unicode 码点(支持半角 ASCII 回退与缺字框)
     * @param out_advance 可选输出该字占用的水平步进宽度(像素)
     */
    [[nodiscard]] core::Status draw_codepoint(std::int16_t x, std::int16_t y,
                                              char32_t codepoint,
                                              const UnicodeBitmapFont &font,
                                              Color565 fg,
                                              Color565 bg = color565::BLACK,
                                              bool draw_bg = true,
                                              std::uint8_t *out_advance = nullptr) noexcept;

    /**
     * @brief 使用 UnicodeBitmapFont 绘制 UTF-8 中英文混合字符串(支持 '\n' 换行)
     */
    [[nodiscard]] core::Status draw_text(std::int16_t x, std::int16_t y,
                                         std::string_view utf8_text,
                                         const UnicodeBitmapFont &font,
                                         Color565 fg,
                                         Color565 bg = color565::BLACK,
                                         bool draw_bg = true) noexcept;

private:
    enum class AsyncPhase : std::uint8_t
    {
        Idle,
        CaseTCmd,
        CaseTData,
        RaseTCmd,
        RaseTData,
        RamWrCmd,
        PixelData,
    };

    [[nodiscard]] const pal::CSPin *cs_ptr() const noexcept;
    [[nodiscard]] bool is_config_valid() const noexcept;
    [[nodiscard]] core::Status check_ready() const noexcept;
    void delay_ms(std::uint32_t ms) noexcept;
    void update_geometry_for_rotation(ST7789Rotation rotation) noexcept;
    [[nodiscard]] core::Status send_cmd(std::uint8_t cmd) noexcept;
    [[nodiscard]] core::Status send_data(std::span<const std::uint8_t> data) noexcept;
    [[nodiscard]] core::Status send_cmd_data(std::uint8_t cmd,
                                             std::span<const std::uint8_t> data) noexcept;
    [[nodiscard]] core::Status apply_rotation(ST7789Rotation rotation) noexcept;
    [[nodiscard]] core::Status flush_solid_pixels(std::size_t pixel_count, Color565 color) noexcept;
    [[nodiscard]] core::Status draw_glyph_bits(std::int16_t x, std::int16_t y,
                                               std::uint8_t w, std::uint8_t h,
                                               std::span<const std::uint8_t> glyph_bits,
                                               BitmapFontLayout layout,
                                               Color565 fg, Color565 bg,
                                               bool draw_bg) noexcept;
    [[nodiscard]] core::Status start_async_window(std::uint16_t x, std::uint16_t y,
                                                  std::uint16_t w, std::uint16_t h,
                                                  ST7789Completion on_done) noexcept;
    [[nodiscard]] core::Status submit_async_bytes(const std::uint8_t *data,
                                                  std::size_t size, bool dc_high) noexcept;
    [[nodiscard]] core::Status submit_next_pixel_chunk() noexcept;
    void on_transport_done(bool in_isr, core::Status status) noexcept;
    void finish_async(bool in_isr, core::Status status) noexcept;

    pal::SPIPort &spi_;                        ///< 底层 SPI 端口
    pal::GPIO &gpio_;                          ///< 控制 DC/CS/RST/BL 的 GPIO 端口
    ST7789Config config_;                      ///< 面板与连接配置
    pal::Clock *clock_{nullptr};               ///< 可选单调时钟
    pal::PWMPort *backlight_pwm_{nullptr};     ///< 可选 PWM 背光端口
    pal::CSPin cs_pin_{};                      ///< 片选对象

    std::uint16_t width_{240U};                ///< 当前旋转下逻辑宽度
    std::uint16_t height_{240U};               ///< 当前旋转下逻辑高度
    std::uint16_t offset_x_{0U};               ///< 当前旋转下 GRAM 列偏移
    std::uint16_t offset_y_{0U};               ///< 当前旋转下 GRAM 行偏移
    ST7789Rotation rotation_{ST7789Rotation::Deg0};
    bool initialized_{false};

    // 临时缓冲与异步 DMA 持久化状态
    std::uint8_t scratch_[SCRATCH_BYTES]{};
    std::uint8_t async_cmd_{0U};
    std::uint8_t async_caset_[4]{};
    std::uint8_t async_raset_[4]{};
    pal::SPISegment async_segment_{};
    const std::uint8_t *async_be_ptr_{nullptr};
    std::size_t async_be_remaining_{0U};
    const Color565 *async_src_pixels_{nullptr};
    std::size_t async_pixels_remaining_{0U};
    AsyncPhase async_phase_{AsyncPhase::Idle};
    ST7789Completion completion_{};
    core::Status last_async_status_{core::Ok};
    std::atomic<bool> busy_{false};
};
}    // namespace unimux::device
