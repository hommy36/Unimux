#pragma once
#include <cstdint>

// GPIO 端口。引脚标识是后端定义的整数,上层只透传,不解释位含义。
namespace unimx::csp
{
using Pin = std::uint16_t;

enum class PinPull : std::uint8_t
{
    None,
    Up,
    Down
};

enum class PinOutputType : std::uint8_t
{
    PushPull,
    OpenDrain
};

enum class PinSpeed : std::uint8_t
{
    Low,
    Medium,
    High,
    VeryHigh
};

class Gpio
{
public:
    virtual ~Gpio() = default;

    // 配置为输入。返回 false 表示引脚编号或端口非法。
    virtual bool configure_input(Pin pin, PinPull pull) noexcept = 0;

    // 配置为输出,初始电平为低。
    virtual bool configure_output(Pin pin, PinOutputType type, PinSpeed speed) noexcept = 0;

    // 写高/低电平。引脚未配置为输出时写入无效,由调用方保证配置正确。
    virtual void write(Pin pin, bool high) noexcept = 0;

    // 读电平。返回 false 表示引脚非法,此时不修改 high。
    virtual bool read(Pin pin, bool &high) const noexcept = 0;
};
}    // namespace unimx::csp
