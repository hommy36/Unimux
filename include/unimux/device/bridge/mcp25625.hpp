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
 * @brief unimux 库文件:include/unimux/device/bridge/mcp25625.hpp
================================================================================
 */
#pragma once
#include "unimux/core/result.hpp"
#include "unimux/core/status.hpp"
#include "unimux/pal/ports/can.hpp"
#include "unimux/pal/ports/clock.hpp"
#include "unimux/pal/ports/gpio.hpp"
#include "unimux/pal/ports/spi.hpp"
#include <cstdint>

namespace unimux::device
{
enum class MCP25625Mode : std::uint8_t
{
    Normal = 0x00,
    Sleep = 0x20,
    Loopback = 0x40,
    ListenOnly = 0x60,
    Config = 0x80,
};

struct MCP25625Config
{
    pal::Pin cs{pal::NO_PIN};
    pal::Pin rst{pal::NO_PIN};
    std::uint32_t oscillator_hz{20'000'000U};
    std::uint32_t bitrate{1'000'000U};
    MCP25625Mode mode{MCP25625Mode::Normal};
    bool one_shot{false};
};

// MCP25625 SPI-CAN 控制器,阻塞收发。只使用 TXB0 和 RXB0/RXB1,不做中断队列。
class MCP25625 final : public pal::CANPort
{
public:
    static constexpr std::uint32_t MODE_TIMEOUT_MS = 100U;

    MCP25625(pal::SPIPort &spi, pal::GPIO &gpio, pal::Clock &clock,
             const MCP25625Config &config) noexcept;

    MCP25625(const MCP25625 &) = delete;
    MCP25625 &operator=(const MCP25625 &) = delete;

    // 配置非法返回 InvalidArgument;片选配置或 SPI 事务失败返回对应状态。
    [[nodiscard]] core::Status init() noexcept;

    // 等待 TXB0 空闲并提交，成功表示控制器已接受发送请求。
    core::Status send(const pal::CANFrame &frame, core::Duration timeout) noexcept override;

    // 从 RXB0/RXB1 取一帧。暂时没有数据返回 NotReady,远程帧返回 Unsupported,
    // 未初始化返回 NotInitialized,SPI 事务失败返回 PlatformError。
    [[nodiscard]] core::Result<pal::CANFrame> receive() noexcept override;
    [[nodiscard]] bool is_bus_ok() const noexcept override;

    [[nodiscard]] bool is_initialized() const noexcept;
    [[nodiscard]] std::uint32_t error_count() const noexcept;

private:
    bool transfer(const std::uint8_t *tx, std::uint8_t *rx, std::uint16_t size) const noexcept;
    bool read_regs(std::uint8_t address, std::uint8_t *data, std::uint8_t size) const noexcept;
    bool write_regs(std::uint8_t address, const std::uint8_t *data, std::uint8_t size) noexcept;
    bool modify(std::uint8_t address, std::uint8_t mask, std::uint8_t value) noexcept;
    bool read_status(std::uint8_t &status) const noexcept;
    bool set_mode(MCP25625Mode mode) noexcept;
    bool load_timing() noexcept;

    pal::SPIPort &spi_;
    pal::GPIO &gpio_;
    pal::Clock &clock_;
    MCP25625Config config_;

    // 片选对象由板级给的 GPIO + 配置里的引脚组装;rst 不是总线片选,仍是裸 Pin。
    pal::CSPin cs_;

    bool is_initialized_{false};
    std::uint32_t error_count_{0U};
};
}    // namespace unimux::device
