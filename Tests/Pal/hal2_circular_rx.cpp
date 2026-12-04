#include "Platform/STM32/Hal2/circular_rx.hpp"
#include "test_check.hpp"

int main()
{
    unimux::pal::stm32::CircularRx<8> dma;
    dma.bytes = {0, 1, 2, 3, 4, 5, 6, 7};
    unimux::core::RingBuffer<std::uint8_t, 16> queue;
    for (auto remaining : {8, 6, 5, 4, 4, 0, 8})    // IDLE, half, duplicate event, TC and reload
        dma.collect(remaining, queue);
    dma.bytes[0] = 8;
    dma.bytes[1] = 9;
    dma.collect(6, queue);
    dma.collect(9, queue);
    for (unsigned expected = 0; expected < 10; ++expected)
    {
        std::uint8_t value{};
        CHECK(queue.pop(value));
        CHECK_EQ(value, expected);
    }
    CHECK(queue.is_empty());
    dma.reset();
    dma.collect(7, queue);
    CHECK_EQ(queue.size(), 1U);
    return thmtest::summary();
}
