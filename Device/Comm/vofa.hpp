#pragma once
#include "Ports/uart.hpp"
#include <cstddef>
#include <cstdint>

namespace unimux::device
{
// VOFA+ 上位机通信。提供 JustFloat 二进制帧和原始文本发送。
class Vofa
{
public:
    static constexpr std::size_t MAX_CHANNELS = 16U;

    explicit Vofa(pal::UartPort &uart) noexcept;

    Vofa(const Vofa &) = delete;
    Vofa &operator=(const Vofa &) = delete;

    // JustFloat:n 个 float 加 4 字节帧尾 00 00 80 7F。
    bool send(const float *values, std::size_t count, std::uint32_t timeout_ms) noexcept;

    // 原样发送一段文本,调用方自己带换行。
    bool send_text(const char *text, std::size_t size, std::uint32_t timeout_ms) noexcept;

private:
    pal::UartPort &uart_;
};
}    // namespace unimux::device
