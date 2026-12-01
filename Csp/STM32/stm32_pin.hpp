#pragma once
#include "Ports/gpio.hpp"
#include <cstdint>

// STM32 引脚编码与换算。高 4 位端口序号,低 4 位引脚号,只在本后端内部解释。
// 本文件不包含任何 HAL 头:端口指针/句柄的换算由各后端自己的 stm32_pin.hpp 提供。
namespace unimux::csp::stm32
{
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

constexpr Pin make_pin(Port port, std::uint8_t number) noexcept
{
    return static_cast<Pin>((static_cast<std::uint16_t>(port) << 4U) | (number & 0x0FU));
}

constexpr std::uint8_t pin_number(Pin pin) noexcept
{
    return static_cast<std::uint8_t>(pin & 0x0FU);
}

// 合法编码的上界,超过说明 ID 里有越界的高位。
inline constexpr Pin MAX_PIN = make_pin(Port::K, 15);

// 引脚常量,命名与 CubeMX、原理图一致。
#define UNIMUX_STM32_PORT_PINS(port, upper)                     \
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
}    // namespace unimux::csp::stm32

// 引脚位掩码,与 HAL 无关,两个后端共用。
namespace unimux::csp::stm32::detail
{
constexpr std::uint16_t to_pin_mask(Pin pin) noexcept
{
    return static_cast<std::uint16_t>(1U << pin_number(pin));
}
}    // namespace unimux::csp::stm32::detail
