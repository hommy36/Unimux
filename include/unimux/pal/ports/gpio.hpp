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
 * @file gpio.hpp
 * @brief 提供公共 GPIO 端口接口。
 * @date 2026-12-01
 */
#pragma once
#include "unimux/core/result.hpp"
#include "unimux/core/status.hpp"
#include <cstdint>

namespace unimux::pal
{
/**
 * @brief 不透明引脚标识
 * @note Device 只能持有和传递,不能对它做位运算:端口号/引脚号的编码规则留在平台层。
 *       这样换 MCU 时设备配置的字段含义不变,也不需要重新理解引脚的数值。
 * @note 编码为 0xFFFF 表示无效(见 NO_PIN)。
 */
struct Pin
{
    std::uint16_t raw{0xFFFFU};    ///< 平台私有编码,上层不解释

    /// 按原始编码比较两个引脚
    friend constexpr bool operator==(const Pin &, const Pin &) = default;

    /**
     * @brief 是否为有效引脚
     * @return true 有效
     * @return false 未配置或哨兵
     */
    [[nodiscard]] constexpr bool is_valid() const noexcept
    {
        return raw != 0xFFFFU;
    }
};

/// 无效引脚,取代借 0xFFFF 当片选哨兵的旧写法
inline constexpr Pin NO_PIN{0xFFFFU};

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

/**
 * @brief GPIO 端口接口
 */
class GPIO
{
public:
    virtual ~GPIO() = default;

    /**
     * @brief 将引脚配置为输入
     * @param pin 引脚编号
     * @param pull 上下拉模式
     * @return core::Status 状态
     */
    [[nodiscard]] virtual core::Status set_input(Pin pin, PinPull pull) noexcept = 0;

    /**
     * @brief 将引脚配置为输出
     * @param pin 引脚编号
     * @param type 输出类型
     * @param initial_high 初始电平
     * @param speed 输出速度
     * @note 初始电平在切换到输出模式前写入,避免配置瞬间产生毛刺;
     *       速度默认为低,后端映射到最接近的挡位,不支持速度设置的后端应忽略
     * @return core::Status 状态
     */
    [[nodiscard]] virtual core::Status set_output(Pin pin, PinOutputType type, bool initial_high = false,
                                                  PinSpeed speed = PinSpeed::Low) noexcept = 0;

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
     * @return core::Result<bool> 成功时 true 为高电平;引脚非法返回 InvalidArgument
     */
    [[nodiscard]] virtual core::Result<bool> read(Pin pin) const noexcept = 0;
};

/**
 * @brief 片选:把「哪条 GPIO 端口 + 哪个引脚 + 极性」绑成一个能直接用的对象
 * @note SPIRequest 用它的指针表示「本次事务由后端控制片选」,传 nullptr 表示不控制。
 *       任务侧和异步完成回调共用同一个对象,不需要各自再记一遍极性。
 * @note 生命周期由板级装配保证:必须活过所有引用它的 SPI 事务。
 */
class CSPin
{
public:
    constexpr CSPin() noexcept = default;

    /**
     * @brief 绑定端口、引脚与极性
     * @param gpio 提供电平操作的 GPIO 端口
     * @param pin 引脚编号
     * @param active_low true 表示低电平为选中
     */
    constexpr CSPin(GPIO &gpio, Pin pin, bool active_low = true) noexcept
        : gpio_{&gpio},
          pin_{pin},
          active_low_{active_low}
    {
    }

    /**
     * @brief 选中片选,拉到有效电平
     */
    void select() const noexcept
    {
        if (gpio_ != nullptr)
        {
            gpio_->write(pin_, !active_low_);
        }
    }

    /**
     * @brief 取消选中,拉到无效电平
     */
    void deselect() const noexcept
    {
        if (gpio_ != nullptr)
        {
            gpio_->write(pin_, active_low_);
        }
    }

    /**
     * @brief 读取绑定的引脚
     * @return 引脚编号
     */
    [[nodiscard]] constexpr Pin pin() const noexcept
    {
        return pin_;
    }

    /**
     * @brief 判断绑定是否完整
     * @return true 表示端口非空且引脚有效
     */
    [[nodiscard]] constexpr bool is_valid() const noexcept
    {
        return gpio_ != nullptr && pin_.is_valid();
    }

private:
    GPIO *gpio_{nullptr};
    Pin pin_{NO_PIN};
    bool active_low_{true};
};
}    // namespace unimux::pal
