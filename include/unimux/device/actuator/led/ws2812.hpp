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
 * @file ws2812.hpp
 * @brief 提供 WS2812/WS2812B 灯带的两种驱动:SPI 编码与 PWM 加 DMA。
 * @date 2026-12-06
 * @details 两种后端的位时序不同,颜色缓存与位序展开则由同一个 WS2812Pattern 承担:
 *          它只回答存了什么颜色、按什么顺序展开,不涉及传输细节。
 * @note WS2812 的位序是 GRB,不是 RGB。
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
/**
 * @brief WS2812 像素缓存
 * @details 保存颜色并按 GRB 顺序展开成位流,两个后端共用。
 */
class WS2812Pattern
{
public:
    static constexpr std::uint8_t LED_MAX = 8U;        ///< 支持的灯珠数上限
    static constexpr std::uint8_t BITS_PER_LED = 24U;    ///< 每颗灯珠的位数,三种颜色各 8 位

    /**
     * @brief 按灯珠数构造
     * @param led_count 灯珠数,1 到 LED_MAX
     */
    explicit constexpr WS2812Pattern(std::uint8_t led_count) noexcept
        : led_count_{led_count}
    {
    }

    /**
     * @brief 判断灯珠数是否合法
     * @return true 表示在 1 到 LED_MAX 之间
     */
    [[nodiscard]] constexpr bool is_valid() const noexcept
    {
        return led_count_ > 0U && led_count_ <= LED_MAX;
    }

    /**
     * @brief 读取灯珠数
     * @return 灯珠数
     */
    [[nodiscard]] constexpr std::uint8_t led_count() const noexcept
    {
        return led_count_;
    }

    /**
     * @brief 读取位流总位数
     * @return 灯珠数乘 24
     */
    [[nodiscard]] constexpr std::uint16_t bit_count() const noexcept
    {
        return static_cast<std::uint16_t>(led_count_) * BITS_PER_LED;
    }

    /**
     * @brief 设置单颗灯珠的颜色
     * @param index 灯珠下标,从 0 开始
     * @param r 红色分量
     * @param g 绿色分量
     * @param b 蓝色分量
     * @note 下标越界时忽略,不报错。
     */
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

    /**
     * @brief 把所有灯珠设成同一颜色
     * @param r 红色分量
     * @param g 绿色分量
     * @param b 蓝色分量
     */
    void set_all(std::uint8_t r, std::uint8_t g, std::uint8_t b) noexcept
    {
        for (std::uint8_t led = 0U; led < LED_MAX && led < led_count_; ++led)
        {
            set_pixel(led, r, g, b);
        }
    }

    /**
     * @brief 把所有灯珠设为熄灭
     */
    void clear() noexcept
    {
        set_all(0U, 0U, 0U);
    }

    /**
     * @brief 按 GRB 顺序逐位回调
     * @tparam Emit 可调用对象,接收 bool,true 表示 1 码
     * @param emit 位回调
     */
    template <typename Emit>
    void visit_bits(Emit emit) const noexcept
    {
        const std::uint8_t count = led_count_ <= LED_MAX ? led_count_ : LED_MAX;
        for (std::uint8_t led = 0U; led < count; ++led)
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
    std::uint8_t led_count_{0U};            ///< 灯珠数
    std::uint8_t colors_[LED_MAX][3]{};     ///< 每颗灯珠的 RGB 值
};

/**
 * @brief WS2812 的 SPI 编码后端
 * @details 每个 WS 位占一个 SPI 字节。要求 SPI 时钟 6 MHz、8 位、MSB first,
 *          数据线接 MOSI,不使用片选。
 */
class WS2812SPI
{
public:
    static constexpr std::uint8_t LED_MAX = WS2812Pattern::LED_MAX;            ///< 灯珠数上限
    static constexpr std::uint8_t BITS_PER_LED = WS2812Pattern::BITS_PER_LED;    ///< 每颗灯珠的位数
    static constexpr std::uint16_t RESET_SLOTS = 280U;                          ///< 帧尾复位低电平的槽位上限(兼容 WS2812B-V5 >=280 us)

    /**
     * @brief 绑定 SPI 端口
     * @param spi SPI 端口,生命周期须覆盖本对象
     * @param spi_baud_hz SPI 波特率,用于换算 0 码与 1 码的模板
     * @param led_count 灯珠数
     */
    explicit WS2812SPI(pal::SPIPort &spi, std::uint32_t spi_baud_hz, std::uint8_t led_count) noexcept
        : spi_{spi}, spi_baud_hz_{spi_baud_hz}, pattern_{led_count}
    {
    }

    /// 不可拷贝:内部持有端口引用与发送缓冲
    WS2812SPI(const WS2812SPI &) = delete;
    WS2812SPI &operator=(const WS2812SPI &) = delete;

    /**
     * @brief 按 SPI 波特率计算 0 码与 1 码模板
     * @return 成功返回 Ok;灯数或波特率非法、波特率凑不出合规时序返回 InvalidArgument;
     *         复位槽位或发送缓冲放不下返回 Overflow
     */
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

        const auto total_length = static_cast<std::size_t>(pattern_.bit_count()) + reset_bytes;
        if (total_length > sizeof(buffer_))
        {
            spi_length_ = 0U;
            return {StatusCode::Overflow, Source::Device};
        }
        spi_length_ = static_cast<std::uint16_t>(total_length);
        for (std::uint16_t index = 0U; index < spi_length_; ++index)
        {
            buffer_[index] = 0U;
        }
        clear();
        return core::Ok;
    }

    /**
     * @brief 编码并阻塞发送一帧
     * @param timeout 发送超时
     * @return init 未成功返回 NotInitialized;否则原样返回 SPI 发送状态
     * @note 帧尾包含复位低电平。
     */
    [[nodiscard]] core::Status show(core::Duration timeout = core::ms{5}) noexcept
    {
        if (spi_length_ == 0U)
        {
            return {core::StatusCode::NotInitialized, core::Source::Device};
        }

        encode();
        return spi_.write(nullptr, {buffer_, spi_length_}, timeout);
    }

    /**
     * @brief 设置单颗灯珠的颜色
     * @param index 灯珠下标
     * @param r 红色分量
     * @param g 绿色分量
     * @param b 蓝色分量
     */
    void set_pixel(std::uint8_t index, std::uint8_t r, std::uint8_t g, std::uint8_t b) noexcept
    {
        pattern_.set_pixel(index, r, g, b);
    }

    /**
     * @brief 把所有灯珠设成同一颜色
     * @param r 红色分量
     * @param g 绿色分量
     * @param b 蓝色分量
     */
    void set_all(std::uint8_t r, std::uint8_t g, std::uint8_t b) noexcept
    {
        pattern_.set_all(r, g, b);
    }

    /**
     * @brief 把所有灯珠设为熄灭
     */
    void clear() noexcept
    {
        pattern_.clear();
    }

private:
    static constexpr float T0H_SECONDS = 0.4e-6f;      ///< 0 码的高电平时长
    static constexpr float T1H_SECONDS = 0.8e-6f;      ///< 1 码的高电平时长
    static constexpr float RESET_SECONDS = 300.0e-6f;  ///< 复位低电平的最短时长(WS2812B-V5 要求 >280 us)

    /**
     * @brief 生成高电平占前若干位的字节模板
     * @param bits 高电平占用的位数
     * @return 字节模板
     */
    static constexpr std::uint8_t encode_high_bits(std::uint32_t bits) noexcept
    {
        return static_cast<std::uint8_t>(static_cast<std::uint8_t>(0xFFU << (8U - bits)) >> 1U);
    }

    /**
     * @brief 把像素缓存展开进发送缓冲
     */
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

    pal::SPIPort &spi_;              ///< SPI 端口
    std::uint32_t spi_baud_hz_;      ///< SPI 波特率
    WS2812Pattern pattern_;          ///< 像素缓存
    std::uint8_t zero_frame_{0U};    ///< 0 码的字节模板
    std::uint8_t one_frame_{0U};     ///< 1 码的字节模板
    std::uint16_t spi_length_{0U};   ///< 一帧的字节数
    std::uint8_t buffer_[LED_MAX * BITS_PER_LED + RESET_SLOTS]{};    ///< 发送缓冲
};

/**
 * @brief WS2812 的 PWM 加 DMA 后端
 * @details 定时器须配置为 800 kHz,周期 1.25 微秒;0 码占空比取 30%,1 码取 60%;
 *          每位对应一个 PWM 周期,帧尾补 80 个 0 码作为复位低电平。
 */
class WS2812PWM
{
public:
    static constexpr std::uint8_t LED_MAX = WS2812Pattern::LED_MAX;            ///< 灯珠数上限
    static constexpr std::uint8_t BITS_PER_LED = WS2812Pattern::BITS_PER_LED;    ///< 每颗灯珠的位数
    static constexpr std::uint16_t RESET_PULSES = 240U;                          ///< 帧尾复位脉冲数(800 kHz 下 300 us,兼容 WS2812B-V5)

    /**
     * @brief 绑定 PWM 流
     * @param pwm PWM 流,生命周期须覆盖本对象
     * @param led_count 灯珠数
     */
    explicit WS2812PWM(pal::PWMStream &pwm, std::uint8_t led_count) noexcept
        : pwm_{pwm}, pattern_{led_count}
    {
    }

    /// 不可拷贝:内部持有端口引用与占空比序列
    WS2812PWM(const WS2812PWM &) = delete;
    WS2812PWM &operator=(const WS2812PWM &) = delete;

    /**
     * @brief 检查灯数并计算序列长度
     * @return 成功返回 Ok;灯数非法返回 InvalidArgument
     * @note 定时器频率由板级决定,这里不探测。
     */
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

    /**
     * @brief 编码并阻塞发送一帧
     * @param timeout 发送超时
     * @return init 未成功返回 NotInitialized;否则原样返回 PWM 发送状态
     * @note 帧尾包含复位低电平。
     */
    [[nodiscard]] core::Status show(core::Duration timeout = core::ms{5}) noexcept
    {
        if (sequence_length_ == 0U)
        {
            return {core::StatusCode::NotInitialized, core::Source::Device};
        }

        encode();
        return pwm_.write_stream(std::span<const float>{ratios_, sequence_length_}, timeout);
    }

    /**
     * @brief 设置单颗灯珠的颜色
     * @param index 灯珠下标
     * @param r 红色分量
     * @param g 绿色分量
     * @param b 蓝色分量
     */
    void set_pixel(std::uint8_t index, std::uint8_t r, std::uint8_t g, std::uint8_t b) noexcept
    {
        pattern_.set_pixel(index, r, g, b);
    }

    /**
     * @brief 把所有灯珠设成同一颜色
     * @param r 红色分量
     * @param g 绿色分量
     * @param b 蓝色分量
     */
    void set_all(std::uint8_t r, std::uint8_t g, std::uint8_t b) noexcept
    {
        pattern_.set_all(r, g, b);
    }

    /**
     * @brief 把所有灯珠设为熄灭
     */
    void clear() noexcept
    {
        pattern_.clear();
    }

private:
    static constexpr float ZERO_RATIO = 0.30f;    ///< 0 码的占空比
    static constexpr float ONE_RATIO = 0.60f;     ///< 1 码的占空比

    /**
     * @brief 把像素缓存展开成占空比序列
     */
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

    pal::PWMStream &pwm_;                  ///< PWM 流
    WS2812Pattern pattern_;                ///< 像素缓存
    std::uint16_t sequence_length_{0U};    ///< 一帧的脉冲数
    float ratios_[LED_MAX * BITS_PER_LED + RESET_PULSES]{};    ///< 占空比序列
};
}    // namespace unimux::device
