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
 * @file mcp25625.hpp
 * @brief 提供 MCP25625 SPI-CAN 控制器的驱动。
 * @date 2026-12-06
 * @details SPI-CAN 控制器走 SPI 访问寄存器,对上层表现为普通的 pal::CANPort。
 *          实现是阻塞收发,使用 TXB0/TXB1/TXB2 与 RXB0/RXB1,不做软件队列:
 *          需要中断队列的板子用片上 CAN 外设。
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
/**
 * @brief 控制器工作模式,取值即寄存器里的模式位
 */
enum class MCP25625Mode : std::uint8_t
{
    Normal = 0x00,        ///< 正常工作,可收发
    Sleep = 0x20,         ///< 睡眠,总线活动可唤醒
    Loopback = 0x40,      ///< 回环,自发自收,用于自测
    ListenOnly = 0x60,    ///< 只听,不发 ACK 也不发错误帧
    Config = 0x80,        ///< 配置模式,访问位时序与过滤器
};

/**
 * @brief 控制器配置
 */
struct MCP25625Config
{
    pal::Pin cs{pal::NO_PIN};                    ///< 片选引脚
    pal::Pin rst{pal::NO_PIN};                   ///< 复位引脚,NO_PIN 表示不控制
    std::uint32_t oscillator_hz{20'000'000U};    ///< 外部晶振频率
    std::uint32_t bitrate{1'000'000U};           ///< 目标波特率
    MCP25625Mode mode{MCP25625Mode::Normal};     ///< 初始工作模式
    bool one_shot{false};                        ///< 是否单次发送,失败不自动重传
};

/**
 * @brief MCP25625 总线错误诊断快照
 */
struct MCP25625Diagnostics
{
    std::uint8_t error_flags{0U};       ///< EFLG, bit 5 为 Bus-Off
    std::uint8_t transmit_errors{0U};   ///< TEC
    std::uint8_t receive_errors{0U};    ///< REC
    std::uint8_t transmit_requests{0U}; ///< TXB0/TXB1/TXB2 的 TXREQ 位
};

/**
 * @brief MCP25625 SPI-CAN 控制器
 * @details 通过 SPI 访问寄存器,对外提供与片上 CAN 相同的端口契约。
 */
class MCP25625 final : public pal::CANPort
{
public:
    static constexpr std::uint32_t MODE_TIMEOUT_MS = 100U;    ///< 等待模式切换生效的超时,单位毫秒

    /**
     * @brief 绑定总线与配置
     * @param spi SPI 端口
     * @param gpio 提供片选与复位电平的端口
     * @param clock 提供超时计时的时钟
     * @param config 配置
     */
    explicit MCP25625(pal::SPIPort &spi, pal::GPIO &gpio, pal::Clock &clock,
                      const MCP25625Config &config) noexcept;

    /// 不可拷贝:内部持有总线引用
    MCP25625(const MCP25625 &) = delete;
    MCP25625 &operator=(const MCP25625 &) = delete;

    /**
     * @brief 复位并配置控制器
     * @return 成功返回 Ok;配置非法返回 InvalidArgument;
     *         片选配置或 SPI 事务失败返回对应状态
     */
    [[nodiscard]] core::Status init() noexcept;

    /**
     * @brief 使能 RXB0/RXB1 接收中断
     * @return 写入 CANINTE 成功返回 Ok;设备未初始化或 SPI 失败时返回错误
     */
    [[nodiscard]] core::Status enable_receive_interrupts() noexcept;

    /**
     * @brief 读取总线错误计数与发送邮箱状态
     * @return 成功时返回诊断快照
     */
    [[nodiscard]] core::Result<MCP25625Diagnostics> diagnostics() const noexcept;

    /**
     * @brief 从任一空闲发送邮箱提交一帧
     * @param frame 要发送的帧
     * @param timeout 等待 TXB0/TXB1/TXB2 任一邮箱空闲的时长
     * @return 成功表示控制器已接受发送请求
     */
    core::Status send(const pal::CANFrame &frame, core::Duration timeout) noexcept override;

    /**
     * @brief 从 RXB0 或 RXB1 取一帧
     * @return 成功时带帧;暂时没有数据返回 NotReady;远程帧返回 Unsupported;
     *         未初始化返回 NotInitialized;SPI 事务失败返回 PlatformError
     */
    [[nodiscard]] core::Result<pal::CANFrame> receive() noexcept override;

    /**
     * @brief 判断总线是否正常
     * @return true 表示控制器已初始化且不在总线关闭状态
     */
    [[nodiscard]] bool is_bus_ok() const noexcept override;

    /**
     * @brief 判断是否已成功初始化
     * @return true 表示 init() 成功过
     */
    [[nodiscard]] bool is_initialized() const noexcept;

    /**
     * @brief 累计错误次数
     * @return 错误计数
     */
    [[nodiscard]] std::uint32_t error_count() const noexcept;

private:
    /// 一次 SPI 事务,片选由本类控制
    bool transfer(const std::uint8_t *tx, std::uint8_t *rx, std::uint16_t size) const noexcept;
    /// 读连续寄存器
    bool read_regs(std::uint8_t address, std::uint8_t *data, std::uint8_t size) const noexcept;
    /// 写连续寄存器
    bool write_regs(std::uint8_t address, const std::uint8_t *data, std::uint8_t size) noexcept;
    /// 按掩码改写单个寄存器
    bool modify(std::uint8_t address, std::uint8_t mask, std::uint8_t value) noexcept;
    /// 读控制器状态字节
    bool read_status(std::uint8_t &status) const noexcept;
    /// 切换工作模式并等待生效
    bool set_mode(MCP25625Mode mode) noexcept;
    /// 按 oscillator_hz 与 bitrate 装载位时序
    bool load_timing() noexcept;

    pal::SPIPort &spi_;          ///< SPI 端口
    pal::GPIO &gpio_;            ///< GPIO 端口
    pal::Clock &clock_;          ///< 时钟端口
    MCP25625Config config_;      ///< 配置副本

    pal::CSPin cs_;              ///< 片选对象,由 GPIO 与配置里的引脚组装

    bool is_initialized_{false};      ///< 是否已初始化
    std::uint32_t error_count_{0U};    ///< 累计错误次数
};
}    // namespace unimux::device
