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
 * @file stm32_pin_codec.hpp
 * @brief 提供 STM32 引脚编码/解码的约定。
 * @date 2026-12-04
  * @note 引脚编码为端口序号 << 4 | 引脚号。
  * @note 引脚号范围为 [0, 15]。
 */
#pragma once
#include "unimux/pal/ports/gpio.hpp"
#include <cstdint>

namespace unimux::pal::stm32
{
/**
 * @brief STM32 端口枚举
 */
enum class Port : std::uint8_t
{
    A = 0,
    B,
    C,
    D,
    E,
    F,
    G,
    H,
    I,
    J,
    K
};

/**
 * @brief 创建 STM32 引脚编码
 * @param port 端口
 * @param number 引脚号
 * @return Pin 引脚编码
 */
constexpr Pin make_pin(Port port, std::uint8_t number) noexcept
{
    return Pin{static_cast<std::uint16_t>((static_cast<std::uint16_t>(port) << 4U) | (number & 0x0FU))};
}

/**
 * @brief 从 Pin 编码中提取端口
 * @param pin Pin 编码
 * @return Port 端口
 */
constexpr Port pin_port(Pin pin) noexcept
{
    return static_cast<Port>(static_cast<std::uint8_t>(pin.raw >> 4U));
}

/**
 * @brief 从 Pin 编码中提取引脚号
 * @param pin Pin 编码
 * @return std::uint8_t 引脚号
 */
constexpr std::uint8_t pin_number(Pin pin) noexcept
{
    return static_cast<std::uint8_t>(pin.raw & 0x0FU);
}

/// 合法编码的上界,超过说明 ID 里有越界的高位
inline constexpr Pin MAX_PIN = make_pin(Port::K, 15);

/**
 * @brief 为指定端口批量声明 Pin 常量
 * @param port Port 枚举里的端口名
 * @param upper 常量前缀,与 CubeMX 的命名一致
 */
#define UNIMUX_STM32_PORT_PINS(port, upper)                    \
    inline constexpr Pin upper##0 {make_pin(Port::port, 0)};   \
    inline constexpr Pin upper##1 {make_pin(Port::port, 1)};   \
    inline constexpr Pin upper##2 {make_pin(Port::port, 2)};   \
    inline constexpr Pin upper##3 {make_pin(Port::port, 3)};   \
    inline constexpr Pin upper##4 {make_pin(Port::port, 4)};   \
    inline constexpr Pin upper##5 {make_pin(Port::port, 5)};   \
    inline constexpr Pin upper##6 {make_pin(Port::port, 6)};   \
    inline constexpr Pin upper##7 {make_pin(Port::port, 7)};   \
    inline constexpr Pin upper##8 {make_pin(Port::port, 8)};   \
    inline constexpr Pin upper##9 {make_pin(Port::port, 9)};   \
    inline constexpr Pin upper##10 {make_pin(Port::port, 10)}; \
    inline constexpr Pin upper##11 {make_pin(Port::port, 11)}; \
    inline constexpr Pin upper##12 {make_pin(Port::port, 12)}; \
    inline constexpr Pin upper##13 {make_pin(Port::port, 13)}; \
    inline constexpr Pin upper##14 {make_pin(Port::port, 14)}; \
    inline constexpr Pin upper##15 {make_pin(Port::port, 15)};

UNIMUX_STM32_PORT_PINS(A, PA)
UNIMUX_STM32_PORT_PINS(B, PB)
UNIMUX_STM32_PORT_PINS(C, PC)
UNIMUX_STM32_PORT_PINS(D, PD)
UNIMUX_STM32_PORT_PINS(E, PE)
UNIMUX_STM32_PORT_PINS(F, PF)
UNIMUX_STM32_PORT_PINS(G, PG)
UNIMUX_STM32_PORT_PINS(H, PH)
UNIMUX_STM32_PORT_PINS(I, PI)
UNIMUX_STM32_PORT_PINS(J, PJ)
UNIMUX_STM32_PORT_PINS(K, PK)

#undef UNIMUX_STM32_PORT_PINS
}    // namespace unimux::pal::stm32

namespace unimux::pal::stm32::detail
{
/**
 * @brief 将 Pin 编码转换为对应的引脚位掩码
 * @param pin Pin 编码
 * @return std::uint16_t 引脚位掩码
 */
constexpr std::uint16_t to_pin_mask(Pin pin) noexcept
{
    return static_cast<std::uint16_t>(1U << pin_number(pin));
}
}    // namespace unimux::pal::stm32::detail
