#pragma once
#include "result.hpp"
#include "status.hpp"
#include "Ports/can.hpp"
#include "Ports/clock.hpp"
#include "Ports/gpio.hpp"
#include "Ports/spi.hpp"
#include <cstdint>

namespace unimux::device
{
enum class Mcp25625Mode : std::uint8_t
{
    Normal = 0x00,
    Sleep = 0x20,
    Loopback = 0x40,
    ListenOnly = 0x60,
    Config = 0x80,
};

struct Mcp25625Config
{
    pal::Pin cs{pal::NO_CS};
    pal::Pin rst{pal::NO_CS};
    std::uint32_t oscillator_hz{20'000'000U};
    std::uint32_t bitrate{1'000'000U};
    Mcp25625Mode mode{Mcp25625Mode::Normal};
    bool one_shot{false};
};

// MCP25625 SPI-CAN 控制器,阻塞收发。只使用 TXB0 和 RXB0/RXB1,不做中断队列。
class Mcp25625 final : public pal::CanPort
{
public:
    static constexpr std::uint32_t MODE_TIMEOUT_MS = 100U;

    Mcp25625(pal::SpiBus &spi, pal::Gpio &gpio, pal::Clock &clock,
             const Mcp25625Config &config) noexcept;

    Mcp25625(const Mcp25625 &) = delete;
    Mcp25625 &operator=(const Mcp25625 &) = delete;

    // 配置非法返回 InvalidArgument;片选配置或 SPI 事务失败返回对应状态。
    [[nodiscard]] core::Status init() noexcept;

    // 等待 TXB0 空闲并提交，成功表示控制器已接受发送请求。
    core::Status send(const pal::CanFrame &frame, core::Duration timeout) noexcept override;

    // 从 RXB0/RXB1 取一帧。暂时没有数据返回 NotReady,远程帧返回 Unsupported,
    // 未初始化返回 NotInitialized,SPI 事务失败返回 PlatformError。
    [[nodiscard]] core::Result<pal::CanFrame> receive() noexcept override;
    [[nodiscard]] bool is_bus_ok() const noexcept override;

    [[nodiscard]] bool is_initialized() const noexcept;
    [[nodiscard]] std::uint32_t error_count() const noexcept;

private:
    bool transfer(const std::uint8_t *tx, std::uint8_t *rx, std::uint16_t size) const noexcept;
    bool read_regs(std::uint8_t address, std::uint8_t *data, std::uint8_t size) const noexcept;
    bool write_regs(std::uint8_t address, const std::uint8_t *data, std::uint8_t size) noexcept;
    bool modify(std::uint8_t address, std::uint8_t mask, std::uint8_t value) noexcept;
    bool read_status(std::uint8_t &status) const noexcept;
    bool set_mode(Mcp25625Mode mode) noexcept;
    bool load_timing() noexcept;

    pal::SpiBus &spi_;
    pal::Gpio &gpio_;
    pal::Clock &clock_;
    Mcp25625Config config_;

    bool is_initialized_{false};
    std::uint32_t error_count_{0U};
};
}    // namespace unimux::device
