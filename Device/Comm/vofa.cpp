#include "Comm/vofa.hpp"

#include <cstring>

namespace unimux::device
{
namespace
{
constexpr std::uint8_t TAIL[4] = {0x00U, 0x00U, 0x80U, 0x7FU};
}    // namespace

Vofa::Vofa(pal::UartPort &uart) noexcept
    : uart_{uart}
{
}

core::Status Vofa::send(const float *values, std::size_t count) noexcept
{
    if (values == nullptr || count == 0U || count > MAX_CHANNELS)
    {
        return {core::StatusCode::InvalidArgument, core::Source::Device};
    }

    std::uint8_t buffer[MAX_CHANNELS * sizeof(float) + sizeof(TAIL)]{};
    std::memcpy(buffer, values, count * sizeof(float));
    std::memcpy(&buffer[count * sizeof(float)], TAIL, sizeof(TAIL));

    return uart_.write(buffer, count * sizeof(float) + sizeof(TAIL));
}

core::Status Vofa::send_text(const char *text, std::size_t size) noexcept
{
    if (text == nullptr || size == 0U)
    {
        return {core::StatusCode::InvalidArgument, core::Source::Device};
    }
    return uart_.write(reinterpret_cast<const std::uint8_t *>(text), size);
}
}    // namespace unimux::device
