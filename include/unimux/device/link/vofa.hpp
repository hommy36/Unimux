/**
================================================================================

          ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
          ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
          ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
          ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
          ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
           ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
last update: 2026-12-06
================================================================================
 * @brief unimux 库文件:include/unimux/device/link/vofa.hpp
================================================================================
 */
#pragma once
#include "unimux/pal/ports/uart.hpp"
#include "unimux/core/status.hpp"
#include <cstddef>
#include <cstdint>

namespace unimux::device
{
// VOFA+ 上位机通信。提供 JustFloat 二进制帧和原始文本发送。
class VOFA
{
public:
    static constexpr std::size_t MAX_CHANNELS = 16U;

    explicit VOFA(pal::UARTPort &uart) noexcept;

    VOFA(const VOFA &) = delete;
    VOFA &operator=(const VOFA &) = delete;

    // JustFloat:n 个 float 加 4 字节帧尾 00 00 80 7F。
    // 非阻塞:入队即返回。参数非法返回 InvalidArgument,发送失败原样返回端口状态。
    [[nodiscard]] core::Status send(const float *values, std::size_t count) noexcept;

    // 原样发送一段文本,调用方自己带换行。
    [[nodiscard]] core::Status send_text(const char *text, std::size_t size) noexcept;

private:
    pal::UARTPort &uart_;
};
}    // namespace unimux::device
