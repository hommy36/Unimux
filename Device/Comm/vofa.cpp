#include "Comm/vofa.hpp"

#include <cstring>

namespace unimux::device
{
namespace
{
constexpr std::uint8_t TAIL[4] = {0x00U, 0x00U, 0x80U, 0x7FU};
}    // namespace

Vofa::Vofa(csp::UartPort &uart) noexcept
    : uart_{uart}
{
}

bool Vofa::send(const float *values, std::size_t count, std::uint32_t timeout_ms) noexcept
{
    if (values == nullptr || count == 0U || count > MAX_CHANNELS)
    {
        return false;
    }

    std::uint8_t buffer[MAX_CHANNELS * sizeof(float) + sizeof(TAIL)]{};
    std::memcpy(buffer, values, count * sizeof(float));
    std::memcpy(&buffer[count * sizeof(float)], TAIL, sizeof(TAIL));

    return uart_.write(buffer, count * sizeof(float) + sizeof(TAIL), timeout_ms);
}

bool Vofa::send_text(const char *text, std::size_t size, std::uint32_t timeout_ms) noexcept
{
    if (text == nullptr || size == 0U)
    {
        return false;
    }
    return uart_.write(reinterpret_cast<const std::uint8_t *>(text), size, timeout_ms);
}
}    // namespace unimux::device
