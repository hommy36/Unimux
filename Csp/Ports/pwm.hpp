#pragma once
#include <cstddef>
#include <cstdint>

namespace unimux::csp
{
// 单路 PWM 输出。频率和计数周期由外设初始化决定,本接口只改占空比。
class PwmChannel
{
public:
    virtual ~PwmChannel() = default;

    // 占空比 0.0~1.0,超出范围钳到边界。
    // 返回 false 表示比例非有限或外设未就绪。
    virtual bool set_duty_ratio(float ratio) noexcept = 0;

    [[nodiscard]] virtual float duty_ratio() const noexcept = 0;

    // 启动输出。构造时比较值为 0,启动前设置的占空比会立即生效。
    virtual bool start() noexcept = 0;

    // 停止输出,引脚回到无效电平;占空比设置保留。
    virtual void stop() noexcept = 0;

    [[nodiscard]] virtual bool is_running() const noexcept = 0;
};

// PWM 周期序列:按当前周期连续输出一串占空比,每个值占一拍。
// 用于 WS2812 这类把数据编码在占空比里的负载。
// 只有带 DMA 的后端实现;调用期间阻塞到整串写完。
class PwmSequence
{
public:
    virtual ~PwmSequence() = default;

    // ratios 每项 0.0~1.0,超出范围钳到边界。
    // 返回 false 表示参数非法、后端不支持、DMA 忙或等待超时。
    // 同一通道同一时刻只允许一个调用者。
    virtual bool write_sequence(const float *ratios, std::size_t count,
                                std::uint32_t timeout_ms) noexcept = 0;
};
}    // namespace unimux::csp
