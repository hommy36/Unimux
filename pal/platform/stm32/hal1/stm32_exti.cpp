/**
================================================================================

          ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
          ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
          ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
          ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
          ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
           ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
last update: 2026-12-07
================================================================================
 * @brief 提供 STM32 HAL1 EXTI 端口的具体实现。
================================================================================
 */
#include "unimux/pal/platform/stm32/hal1/stm32_exti.hpp"
#include "unimux/pal/platform/stm32/hal1/stm32_pin_map.hpp"
#include "unimux/pal/platform/stm32/stm32_interrupt.hpp"
#include "unimux/core/assert.hpp"
#include <optional>

namespace unimux::pal::stm32
{
namespace
{
/**
 * @brief EXTI 接线槽
 */
struct Slot
{
    EXTICallback callback{};
    Pin pin{0};
    bool is_occupied{false};
};

constexpr std::uint8_t MAX_LINE = 16U;    // stm32 只有 16 路外部中断

Slot g_slots[MAX_LINE];

/**
 * @brief 转换触发边沿为 HAL 的编码方式
 * @param edge 触发边沿
 * @return HAL::GPIO_MODE_IT 触发边沿模式
 */
constexpr std::optional<std::uint32_t> to_hal_it_mode(Edge edge) noexcept
{
    switch (edge)
    {
        case Edge::Rising:
            return GPIO_MODE_IT_RISING;
        case Edge::Falling:
            return GPIO_MODE_IT_FALLING;
        case Edge::Both:
            return GPIO_MODE_IT_RISING_FALLING;
        default:
            return std::nullopt;
    }
}
}    // namespace

/**
 * @brief 绑定引脚中断,并把引脚配置为带中断的输入
 * @param pin 引脚
 * @param edge 触发边沿
 * @param pull 引脚上拉下拉模式
 * @param callback 回调函数
 * @return core::Status 状态,引脚非法返回 InvalidArgument,同一线已绑定返回 Busy
 * @note 回调在 attach 时绑定;detach() 后再 attach() 即改绑,两者都在临界区内改写槽位,
 *       中断侧取副本后调用,改绑后旧回调可能仍在执行最后一次调用。
 */
core::Status STM32EXTI::attach(Pin pin, Edge edge, PinPull pull, EXTICallback callback) noexcept
{
    UNIMUX_ASSERT(__get_IPSR() == 0U);
    UNIMUX_ASSERT(callback.is_valid());

    if (pin.raw > MAX_PIN.raw)
    {
        return {core::StatusCode::InvalidArgument, core::Source::Pal};
    }

    GPIO_TypeDef *port = detail::to_port(pin);
    if (port == nullptr)
    {
        return {core::StatusCode::InvalidArgument, core::Source::Pal};
    }

    const auto it_mode = to_hal_it_mode(edge);
    if (!it_mode.has_value())
    {
        return {core::StatusCode::InvalidArgument, core::Source::Pal};
    }

    GPIO_InitTypeDef init{};
    init.Pin = detail::to_pin_mask(pin);      // 配置初始化引脚
    init.Mode = *it_mode;                     // 配置中断边沿模式
    init.Pull = detail::to_hal_pull(pull);    // 配置引脚上下拉
    init.Speed = GPIO_SPEED_FREQ_LOW;         // 配置引脚速度（此处无用，仅为了显式给保守值）

    // 同一序号的引脚只能绑定一个中断:查重与占位放在同一临界区内
    const InterruptMask lock;
    Slot &slot = g_slots[pin_number(pin)];
    if (slot.is_occupied)
    {
        return {core::StatusCode::Busy, core::Source::Pal};
    }
    slot.callback = callback;
    slot.pin = pin;
    slot.is_occupied = true;

    HAL_GPIO_Init(port, &init);    // 最后才打开引脚，避免其他操作干扰

    return core::Ok;
}

/**
 * @brief 解除绑定并恢复引脚状态
 * @param pin 引脚
 * @return core::Status 状态,引脚未绑定返回 InvalidArgument
 */
core::Status STM32EXTI::detach(Pin pin) noexcept
{
    UNIMUX_ASSERT(__get_IPSR() == 0U);

    if (pin.raw > MAX_PIN.raw)
    {
        return {core::StatusCode::InvalidArgument, core::Source::Pal};
    }

    const InterruptMask lock;
    Slot &slot = g_slots[pin_number(pin)];
    if (!slot.is_occupied || slot.pin != pin)
    {
        return {core::StatusCode::InvalidArgument, core::Source::Pal};
    }
    slot = Slot{};

    GPIO_TypeDef *port = detail::to_port(pin);
    if (port != nullptr)    // 先关回调，再解引脚配置
    {
        HAL_GPIO_DeInit(port, detail::to_pin_mask(pin));    // 解除引脚配置
    }

    return core::Ok;
}

/**
 * @brief 分发外部中断回调
 * @param pin_mask 引脚掩码
 */
void dispatch_exti(std::uint16_t pin_mask) noexcept
{
    for (std::uint8_t num = 0U; num < MAX_LINE; num++)
    {
        // 遍历引脚序号，直到找到本次掩码中的引脚序号
        if ((pin_mask & static_cast<std::uint16_t>(1U << num)) == 0U)
        {
            continue;
        }
        const Slot &slot = g_slots[num];
        if (!slot.is_occupied)
        {
            continue;
        }

        const EXTICallback callback = slot.callback;    // 拷贝快照，防止中途被修改
        if (callback.is_valid())
        {
            callback(in_interrupt_context());    // 调用回调函数的副本,in_isr 现场判定
        }
    }
}
}    // namespace unimux::pal::stm32

/**
 * @brief HAL 的外部中断处理回调函数
 * @param pin_mask 引脚掩码
 */
extern "C" void HAL_GPIO_EXTI_Callback(std::uint16_t pin_mask)
{
    unimux::pal::stm32::dispatch_exti(pin_mask);
}

// STM32G0 / U0 / L5 / U5 / H5 系列 HAL1 使用分离的上升沿/下降沿回调而非 HAL_GPIO_EXTI_Callback
extern "C" void HAL_GPIO_EXTI_Rising_Callback(std::uint16_t pin_mask)
{
    unimux::pal::stm32::dispatch_exti(pin_mask);
}

extern "C" void HAL_GPIO_EXTI_Falling_Callback(std::uint16_t pin_mask)
{
    unimux::pal::stm32::dispatch_exti(pin_mask);
}
