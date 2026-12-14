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
 * @file mono_oled.hpp
 * @brief 提供 SSD1306 与 SH1106 单色 OLED 显示驱动(I2C 与 4 线 SPI 双后端)。
 * @date 2026-12-14
 * @details 采用统一控制器基类 MonoOLED 承载双缓冲显存、8 页脏页局部刷新、
 *          同步/异步链式 DMA 刷屏、几何绘图与基于 BitmapFont 的文本渲染;
 *          MonoOLEDI2C 与 MonoOLEDSPI 只负责底层传输协议差异。
 * @note 异步 flush_async() 会在启动时把脏页快照到独立发送缓冲并清脏标记,
 *       DMA 发送期间主循环可以立即清屏并绘制下一帧而不会造成画面撕裂。
 */
#pragma once
#include "unimux/core/callback.hpp"
#include "unimux/core/status.hpp"
#include "unimux/core/time.hpp"
#include "unimux/device/display/bitmap_font.hpp"
#include "unimux/pal/ports/clock.hpp"
#include "unimux/pal/ports/gpio.hpp"
#include "unimux/pal/ports/i2c.hpp"
#include "unimux/pal/ports/spi.hpp"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

namespace unimux::device
{
/**
 * @brief 支持的单色 OLED 控制器芯片类型
 */
enum class MonoOLEDController : std::uint8_t
{
    SSD1306,    ///< Solomon Systech SSD1306(内置电荷泵,支持水平/页寻址)
    SH1106,     ///< Sino Wealth SH1106(132 列 RAM,常见 128x64 屏列偏移为 2)
};

/**
 * @brief 单色 OLED 面板与显示行为配置
 */
struct MonoOLEDConfig
{
    MonoOLEDController controller{MonoOLEDController::SSD1306};    ///< 控制器型号
    std::uint8_t width{128U};                                      ///< 屏幕宽度(像素,1..128)
    std::uint8_t height{64U};                                      ///< 屏幕高度(像素,8..64 且为 8 的倍数)
    std::uint8_t column_offset{0U};                                ///< RAM 起始列偏移(SSD1306 为 0,常见 SH1106 为 2)
    std::uint8_t contrast{0xCFU};                                  ///< 初始对比度(0x00..0xFF)
    std::uint8_t com_pins{0x12U};                                  ///< COM 引脚硬件配置(0xDA 参数: 64 高用 0x12,32 高用 0x02)
    bool flip_horizontal{false};                                   ///< 水平镜像翻转(true 发送 0xA0,false 发送 0xA1)
    bool flip_vertical{false};                                     ///< 垂直镜像翻转(true 发送 0xC0,false 发送 0xC8)
    bool invert{false};                                            ///< 反色显示(true 白底黑字 0xA7,false 黑底白字 0xA6)
    core::Duration io_timeout{core::ms{50}};                       ///< 同步传输超时时长
};

/// 常见 0.96" / 1.3" SSD1306 128x64 预设
inline constexpr MonoOLEDConfig MONO_OLED_SSD1306_128X64{
    MonoOLEDController::SSD1306, 128U, 64U, 0U, 0xCFU, 0x12U};

/// 常见 0.91" SSD1306 128x32 预设
inline constexpr MonoOLEDConfig MONO_OLED_SSD1306_128X32{
    MonoOLEDController::SSD1306, 128U, 32U, 0U, 0x8FU, 0x02U};

/// 常见 1.3" SH1106 128x64 预设(132 列居中,列偏移 2)
inline constexpr MonoOLEDConfig MONO_OLED_SH1106_128X64{
    MonoOLEDController::SH1106, 128U, 64U, 2U, 0xCFU, 0x12U};

/// 异步刷屏完成回调
using MonoOLEDFlushCompletion = core::Callback<void(bool in_isr, core::Status status) noexcept>;

/**
 * @brief SSD1306 / SH1106 公共控制与双缓冲画布基类
 */
class MonoOLED
{
public:
    static constexpr std::uint8_t MAX_WIDTH = 128U;    ///< 支持的最大宽度(像素)
    static constexpr std::uint8_t MAX_HEIGHT = 64U;    ///< 支持的最大高度(像素)
    static constexpr std::uint8_t MAX_PAGES = 8U;      ///< 最大页数(每页 8 行)

    virtual ~MonoOLED() = default;

    /// 不可拷贝:内部持有显存、发送双缓冲与异步状态机
    MonoOLED(const MonoOLED &) = delete;
    MonoOLED &operator=(const MonoOLED &) = delete;

    // ---- 生命周期与显示控制 ----

    /**
     * @brief 初始化传输总线、可选硬件复位、下发芯片初始化序列并清屏刷新
     * @return 成功返回 Ok;配置非法返回 InvalidArgument;若正在异步刷屏返回 Busy
     */
    [[nodiscard]] core::Status init() noexcept;

    /**
     * @brief 开关显示面板(0xAF / 0xAE)
     * @param on true 开启显示;false 息屏休眠
     * @return 操作状态
     */
    [[nodiscard]] core::Status display_on(bool on) noexcept;

    /**
     * @brief 设置显示对比度(0x81)
     * @param contrast 对比度值 0x00..0xFF
     * @return 操作状态
     */
    [[nodiscard]] core::Status set_contrast(std::uint8_t contrast) noexcept;

    /**
     * @brief 设置反色显示模式(0xA7 / 0xA6)
     * @param inverted true 反色(白底黑字);false 正常(黑底白字)
     * @return 操作状态
     */
    [[nodiscard]] core::Status set_inverted(bool inverted) noexcept;

    /**
     * @brief 将当前有效显示页全部标脏(下次 flush 时全屏重刷)
     */
    void invalidate() noexcept;

    /**
     * @brief 同步阻塞刷新所有脏页到屏幕
     * @return 成功返回 Ok;未初始化返回 NotInitialized;异步刷屏中返回 Busy
     */
    [[nodiscard]] core::Status flush() noexcept;

    /**
     * @brief 异步非阻塞刷新所有脏页(双缓冲快照 + 链式 DMA)
     * @param on_done 可选的完成回调(通常在 DMA 中断中触发)
     * @return 已受理返回 Ok(无脏页时立即同步调用 on_done 并返回 Ok);
     *         未初始化返回 NotInitialized;正在刷屏返回 Busy;后端不支持异步返回 Unsupported
     * @note 一旦返回 Ok,脏页内容已快照至发送缓冲,调用方即可安全清屏并绘制下一帧。
     */
    [[nodiscard]] core::Status flush_async(MonoOLEDFlushCompletion on_done = {}) noexcept;

    /**
     * @brief 查询异步刷屏是否仍在进行中
     * @return true 正在进行异步 DMA 刷屏
     */
    [[nodiscard]] bool is_flushing() const noexcept;

    /**
     * @brief 读取最近一次异步刷屏的完成状态
     * @return 状态码(刷屏尚未完成时返回最近一次已完成的结果)
     */
    [[nodiscard]] core::Status last_async_status() const noexcept;

    /**
     * @brief 查询屏幕是否已完成初始化
     * @return true 已初始化
     */
    [[nodiscard]] bool is_initialized() const noexcept;

    /**
     * @brief 读取当前配置的屏幕宽度(像素)
     * @return 宽度
     */
    [[nodiscard]] std::uint8_t width() const noexcept;

    /**
     * @brief 读取当前配置的屏幕高度(像素)
     * @return 高度
     */
    [[nodiscard]] std::uint8_t height() const noexcept;

    /**
     * @brief 读取当前配置的有效页数(height / 8)
     * @return 页数
     */
    [[nodiscard]] std::uint8_t page_count() const noexcept;

    /**
     * @brief 读取当前绘制缓冲的脏页位掩码(bit p 表示第 p 页待刷新)
     * @return 脏页掩码
     */
    [[nodiscard]] std::uint8_t dirty_mask() const noexcept;

    // ---- 画布绘图原语(全部带越界裁剪并自动标脏) ----

    /**
     * @brief 清空画布为全灭(黑)
     */
    void clear() noexcept;

    /**
     * @brief 用全亮或全灭填充整个画布
     * @param on true 全亮;false 全灭
     */
    void fill(bool on) noexcept;

    /**
     * @brief 设置单个像素点
     * @param x 横坐标(0 在左)
     * @param y 纵坐标(0 在上)
     * @param on true 点亮;false 熄灭
     */
    void set_pixel(std::int16_t x, std::int16_t y, bool on = true) noexcept;

    /**
     * @brief 读取单个像素点状态
     * @param x 横坐标
     * @param y 纵坐标
     * @return true 点亮;越界或熄灭返回 false
     */
    [[nodiscard]] bool get_pixel(std::int16_t x, std::int16_t y) const noexcept;

    /**
     * @brief 绘制水平线
     * @param x 起点 X
     * @param y 纵坐标 Y
     * @param w 宽度(像素,<= 0 忽略)
     * @param on true 点亮;false 熄灭
     */
    void draw_hline(std::int16_t x, std::int16_t y, std::int16_t w, bool on = true) noexcept;

    /**
     * @brief 绘制垂直线
     * @param x 横坐标 X
     * @param y 起点 Y
     * @param h 高度(像素,<= 0 忽略)
     * @param on true 点亮;false 熄灭
     */
    void draw_vline(std::int16_t x, std::int16_t y, std::int16_t h, bool on = true) noexcept;

    /**
     * @brief 绘制任意斜率直线(Bresenham 算法)
     * @param x0 起点 X
     * @param y0 起点 Y
     * @param x1 终点 X
     * @param y1 终点 Y
     * @param on true 点亮;false 熄灭
     */
    void draw_line(std::int16_t x0, std::int16_t y0,
                   std::int16_t x1, std::int16_t y1, bool on = true) noexcept;

    /**
     * @brief 绘制空心矩形边框
     * @param x 左上角 X
     * @param y 左上角 Y
     * @param w 宽度
     * @param h 高度
     * @param on true 点亮;false 熄灭
     */
    void draw_rect(std::int16_t x, std::int16_t y,
                   std::int16_t w, std::int16_t h, bool on = true) noexcept;

    /**
     * @brief 绘制实心填充矩形
     * @param x 左上角 X
     * @param y 左上角 Y
     * @param w 宽度
     * @param h 高度
     * @param on true 点亮;false 熄灭
     */
    void fill_rect(std::int16_t x, std::int16_t y,
                   std::int16_t w, std::int16_t h, bool on = true) noexcept;

    /**
     * @brief 绘制空心圆(中点圆算法)
     * @param cx 圆心 X
     * @param cy 圆心 Y
     * @param r 半径(< 0 忽略)
     * @param on true 点亮;false 熄灭
     */
    void draw_circle(std::int16_t cx, std::int16_t cy, std::int16_t r, bool on = true) noexcept;

    /**
     * @brief 绘制带边框的水平进度条
     * @param x 左上角 X
     * @param y 左上角 Y
     * @param w 总宽度(建议 >= 4)
     * @param h 总高度(建议 >= 4)
     * @param ratio 填充比例,自动钳位到 [0.0, 1.0]
     */
    void draw_progress_bar(std::int16_t x, std::int16_t y,
                           std::int16_t w, std::int16_t h, float ratio) noexcept;

    /**
     * @brief 绘制任意单色位图
     * @param x 左上角 X
     * @param y 左上角 Y
     * @param w 位图宽度(像素)
     * @param h 位图高度(像素)
     * @param bits 位图点阵字节
     * @param layout 位图字节排布格式
     * @param on 置 1 位对应的前景色
     */
    void draw_bitmap(std::int16_t x, std::int16_t y, std::int16_t w, std::int16_t h,
                     std::span<const std::uint8_t> bits,
                     BitmapFontLayout layout = BitmapFontLayout::RowMajorMSB,
                     bool on = true) noexcept;

    /**
     * @brief 使用公用 BitmapFont 绘制单个字符
     * @param x 左上角 X
     * @param y 左上角 Y
     * @param ch 字符
     * @param font 外部传入的字库描述符
     * @param on 前景色
     * @param draw_bg true 时同时用 !on 擦除背景像素
     */
    void draw_char(std::int16_t x, std::int16_t y, char ch, const BitmapFont &font,
                   bool on = true, bool draw_bg = false) noexcept;

    /**
     * @brief 使用公用 BitmapFont 绘制字符串(支持 '\n' 换行)
     * @param x 起始 X
     * @param y 起始 Y
     * @param text UTF-8/ASCII 文本视图
     * @param font 外部传入的字库描述符
     * @param on 前景色
     * @param draw_bg true 时同时擦除背景像素
     */
    void draw_text(std::int16_t x, std::int16_t y, std::string_view text, const BitmapFont &font,
                   bool on = true, bool draw_bg = false) noexcept;

    /**
     * @brief 使用 UnicodeBitmapFont 绘制单个 Unicode 码点(支持半角 ASCII 回退与缺字框)
     * @param x 左上角 X
     * @param y 左上角 Y
     * @param codepoint Unicode 码点
     * @param font 外部传入的 Unicode 字库描述符
     * @param on 前景色
     * @param draw_bg true 时同时擦除背景像素
     * @return 本字符占用的水平步进宽度(像素);字体非法返回 0
     */
    std::uint8_t draw_codepoint(std::int16_t x, std::int16_t y, char32_t codepoint,
                                const UnicodeBitmapFont &font,
                                bool on = true, bool draw_bg = false) noexcept;

    /**
     * @brief 使用 UnicodeBitmapFont 绘制 UTF-8 混合字符串(支持中英混排、'\n' 换行与缺字框)
     * @param x 起始 X
     * @param y 起始 Y
     * @param utf8_text UTF-8 文本视图
     * @param font 外部传入的 Unicode 字库描述符
     * @param on 前景色
     * @param draw_bg true 时同时擦除背景像素
     */
    void draw_text(std::int16_t x, std::int16_t y, std::string_view utf8_text,
                   const UnicodeBitmapFont &font,
                   bool on = true, bool draw_bg = false) noexcept;

    // ---- 原始显存页访问(便于对接 u8g2 / LVGL 等外部渲染器) ----

    /**
     * @brief 读取绘制缓冲指定页的只读字节切片
     * @param page 页下标(0 .. page_count()-1)
     * @return 长度为 width() 的页字节切片;页号越界返回空 span
     */
    [[nodiscard]] std::span<const std::uint8_t> page_data(std::uint8_t page) const noexcept;

    /**
     * @brief 直接向绘制缓冲指定页写入原始字节并自动标脏
     * @param page 页下标
     * @param data 要写入的页字节
     * @param x_offset 页内起始列偏移
     */
    void write_page(std::uint8_t page, std::span<const std::uint8_t> data,
                    std::uint8_t x_offset = 0U) noexcept;

protected:
    /**
     * @brief 构造基类
     * @param config 面板配置
     */
    explicit MonoOLED(const MonoOLEDConfig &config) noexcept;

    /**
     * @brief 读取面板配置
     * @return 配置只读引用
     */
    [[nodiscard]] const MonoOLEDConfig &panel_config() const noexcept
    {
        return config_;
    }

    /**
     * @brief 初始化底层传输端口(含可选硬件复位)
     * @return 初始化状态
     */
    [[nodiscard]] virtual core::Status init_transport() noexcept = 0;

    /**
     * @brief 同步发送一段控制命令序列
     * @param cmds 命令字节切片(不含总线控制前缀)
     * @return 发送状态
     */
    [[nodiscard]] virtual core::Status send_commands(
        std::span<const std::uint8_t> cmds) noexcept = 0;

    /**
     * @brief 同步发送一整页显存数据
     * @param page_with_prefix 长度至少为 1 + width 的缓冲区,首字节固定为 0x40(I2C 数据流控制字),后续 width 字节为像素
     * @param width 本页有效像素列数
     * @return 发送状态
     */
    [[nodiscard]] virtual core::Status send_page_data(
        const std::uint8_t *page_with_prefix, std::uint8_t width) noexcept = 0;

    /**
     * @brief 异步提交一段控制命令序列
     * @param cmds 命令字节切片
     * @return 提交状态;不支持异步返回 Unsupported
     */
    [[nodiscard]] virtual core::Status submit_commands_async(
        std::span<const std::uint8_t> cmds) noexcept = 0;

    /**
     * @brief 异步提交一整页显存数据
     * @param page_with_prefix 来自 tx_pages_ 的持久化缓冲区(首字节为 0x40)
     * @param width 本页有效像素列数
     * @return 提交状态;不支持异步返回 Unsupported
     */
    [[nodiscard]] virtual core::Status submit_page_data_async(
        const std::uint8_t *page_with_prefix, std::uint8_t width) noexcept = 0;

    /**
     * @brief 子类异步传输完成回调入口(驱动页地址与页数据链式发送)
     * @param in_isr 是否处于中断上下文
     * @param status 本步传输结果
     */
    void on_transport_done(bool in_isr, core::Status status) noexcept;

private:
    enum class AsyncPhase : std::uint8_t
    {
        Idle,
        SendingPageAddr,
        SendingPageData,
    };

    [[nodiscard]] bool is_config_valid() const noexcept;
    [[nodiscard]] std::uint8_t active_page_mask() const noexcept;
    void build_page_addr_commands(std::uint8_t page, std::uint8_t (&out)[3]) const noexcept;
    [[nodiscard]] std::uint8_t find_next_dirty_page(std::uint8_t mask,
                                                    std::uint8_t start_page) const noexcept;
    void draw_glyph_bits(std::int16_t x, std::int16_t y, std::uint8_t w, std::uint8_t h,
                         std::span<const std::uint8_t> glyph_bits, BitmapFontLayout layout,
                         bool on, bool draw_bg) noexcept;
    void finish_async(bool in_isr, core::Status status) noexcept;

    MonoOLEDConfig config_;                                          ///< 面板配置
    std::uint8_t draw_buffer_[MAX_PAGES][MAX_WIDTH]{};               ///< 前台绘图显存(1024 B)
    std::uint8_t tx_pages_[MAX_PAGES][1U + MAX_WIDTH]{};             ///< 后台 DMA 发送双缓冲(每页首字节固定为 0x40)
    std::uint8_t dirty_pages_{0U};                                   ///< 前台待刷新脏页位掩码
    std::uint8_t tx_dirty_mask_{0U};                                 ///< 本轮异步刷新锁定的脏页位掩码
    std::uint8_t async_page_{0U};                                    ///< 当前正在异步发送的页号
    std::uint8_t async_page_addr_cmds_[3]{};                         ///< 持久化的页地址命令缓冲
    AsyncPhase async_phase_{AsyncPhase::Idle};                       ///< 异步刷新状态机阶段
    MonoOLEDFlushCompletion flush_completion_{};                     ///< 用户异步完成回调
    core::Status last_async_status_{core::Ok};                       ///< 最近一次异步刷屏结果
    std::atomic<bool> flushing_{false};                              ///< 是否正在异步刷屏
    bool initialized_{false};                                        ///< 是否已完成初始化
};

/**
 * @brief I2C 接口单色 OLED 配置
 */
struct MonoOLEDI2CConfig
{
    MonoOLEDConfig panel{MONO_OLED_SSD1306_128X64};    ///< 面板与芯片配置
    std::uint8_t address{0x3CU};                       ///< 右对齐 7 位从机地址(常见 0x3C 或 0x3D)
    pal::Pin rst{pal::NO_PIN};                         ///< 可选硬件复位引脚(低电平复位),无则 NO_PIN
};

/**
 * @brief I2C 接口单色 OLED 驱动(支持 SSD1306 / SH1106)
 */
class MonoOLEDI2C final : public MonoOLED
{
public:
    /**
     * @brief 绑定 I2C 端口、配置与可选复位引脚资源
     * @param i2c I2C 端口,生命周期须覆盖本对象
     * @param config I2C 面板配置
     * @param gpio 提供 RST 操作的 GPIO 端口(不使用硬件复位可传 nullptr)
     * @param clock 用于复位脉宽延时的单调时钟(可选)
     */
    explicit MonoOLEDI2C(pal::I2CPort &i2c, const MonoOLEDI2CConfig &config = {},
                         pal::GPIO *gpio = nullptr, pal::Clock *clock = nullptr) noexcept;

protected:
    [[nodiscard]] core::Status init_transport() noexcept override;
    [[nodiscard]] core::Status send_commands(std::span<const std::uint8_t> cmds) noexcept override;
    [[nodiscard]] core::Status send_page_data(const std::uint8_t *page_with_prefix,
                                              std::uint8_t width) noexcept override;
    [[nodiscard]] core::Status submit_commands_async(
        std::span<const std::uint8_t> cmds) noexcept override;
    [[nodiscard]] core::Status submit_page_data_async(const std::uint8_t *page_with_prefix,
                                                      std::uint8_t width) noexcept override;

private:
    pal::I2CPort &i2c_;                        ///< 底层 I2C 端口
    MonoOLEDI2CConfig i2c_config_;             ///< I2C 连接配置
    pal::GPIO *gpio_{nullptr};                 ///< 可选复位 GPIO 端口
    pal::Clock *clock_{nullptr};               ///< 可选单调时钟
    std::uint8_t i2c_cmd_buf_[32]{};           ///< 持久化命令缓冲(首字节固定为 0x00)
};

/**
 * @brief 4 线 SPI 接口单色 OLED 配置
 */
struct MonoOLEDSPIConfig
{
    MonoOLEDConfig panel{MONO_OLED_SSD1306_128X64};    ///< 面板与芯片配置
    pal::Pin cs{pal::NO_PIN};                          ///< 片选引脚(由板级外置固定拉低时可留 NO_PIN)
    pal::Pin dc{pal::NO_PIN};                          ///< 数据/命令选择引脚(必须配置:低=命令,高=数据)
    pal::Pin rst{pal::NO_PIN};                         ///< 可选硬件复位引脚(低电平复位),无则 NO_PIN
};

/**
 * @brief 4 线 SPI 接口单色 OLED 驱动(支持 SSD1306 / SH1106)
 */
class MonoOLEDSPI final : public MonoOLED
{
public:
    /**
     * @brief 绑定 SPI 端口、GPIO 端口与配置
     * @param spi SPI 端口,生命周期须覆盖本对象
     * @param gpio 提供 DC/CS/RST 操作的 GPIO 端口,生命周期须覆盖本对象
     * @param config SPI 面板配置(必须有效指定 dc 引脚)
     * @param clock 用于复位脉宽延时的单调时钟(可选)
     */
    explicit MonoOLEDSPI(pal::SPIPort &spi, pal::GPIO &gpio,
                         const MonoOLEDSPIConfig &config = {},
                         pal::Clock *clock = nullptr) noexcept;

protected:
    [[nodiscard]] core::Status init_transport() noexcept override;
    [[nodiscard]] core::Status send_commands(std::span<const std::uint8_t> cmds) noexcept override;
    [[nodiscard]] core::Status send_page_data(const std::uint8_t *page_with_prefix,
                                              std::uint8_t width) noexcept override;
    [[nodiscard]] core::Status submit_commands_async(
        std::span<const std::uint8_t> cmds) noexcept override;
    [[nodiscard]] core::Status submit_page_data_async(const std::uint8_t *page_with_prefix,
                                                      std::uint8_t width) noexcept override;

private:
    [[nodiscard]] const pal::CSPin *cs_ptr() const noexcept;

    pal::SPIPort &spi_;                        ///< 底层 SPI 端口
    pal::GPIO &gpio_;                          ///< 控制 DC/CS/RST 的 GPIO 端口
    MonoOLEDSPIConfig spi_config_;             ///< SPI 引脚与面板配置
    pal::Clock *clock_{nullptr};               ///< 可选单调时钟
    pal::CSPin cs_pin_{};                      ///< 片选对象
    pal::SPISegment async_segment_{};          ///< 持久化异步 SPI 段描述符
    std::uint8_t spi_cmd_buf_[32]{};           ///< 持久化 SPI 命令缓冲
};
}    // namespace unimux::device
