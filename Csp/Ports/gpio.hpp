#pragma once
#include <cstdint>

namespace unimux::csp
{
using Pin = std::uint16_t;

/**
 * @brief 引脚上下拉模式
 */
enum class PinPull : std::uint8_t
{
    None,    // 无上下拉
    Up,      // 上拉
    Down     // 下拉
};

/**
 * @brief 引脚输出类型
 */
enum class PinOutputType : std::uint8_t
{
    PushPull,    // 推挽输出
    OpenDrain    // 开漏输出
};

/**
 * @brief 引脚输出速度
 * @note 不代表具体速度，仅根据具体芯片映射到最接近的挡位上
 */
enum class PinSpeed : std::uint8_t
{
    VeryLow,    // 极低
    Low,        // 低
    Medium,     // 中
    High,       // 高
    VeryHigh    // 极高
};

class Gpio
{
public:
    virtual ~Gpio() = default;

    /**
     * @brief 将引脚配置为输入
     * @param pin 引脚编号
     * @param pull 上下拉模式
     * @return true 成功
     * @return false 失败
     */
    virtual bool set_input(Pin pin, PinPull pull) noexcept = 0;

    /**
     * @brief 将引脚配置为输出
     * @param pin 引脚编号
     * @param type 输出类型
     * @param speed 输出速度
     * @note 速度设置默认为低，根据具体芯片映射到最接近的挡位上，不支持速度设置的后端应忽略
     * @return true 成功
     * @return false 失败
     */
    virtual bool set_output(Pin pin, PinOutputType type, PinSpeed speed = PinSpeed::Low) noexcept = 0;

    /**
     * @brief 写入高/低电平
     * @note 引脚未配置为输出时写入无效
     * @param pin 引脚编号
     * @param high 高电平
     */
    virtual void write(Pin pin, bool high) noexcept = 0;

    /**
     * @brief 读取高/低电平
     * @param pin 引脚编号
     * @param high 高电平
     * @return true 成功
     * @return false 失败
     */
    virtual bool read(Pin pin, bool &high) const noexcept = 0;
};
}    // namespace unimux::csp
