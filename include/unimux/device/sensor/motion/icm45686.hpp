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
 * @brief 数据就绪输出的使能钩子
================================================================================
 */
#pragma once
#include "unimux/core/event_hook.hpp"
#include "unimux/core/latest_value.hpp"
#include "unimux/core/result.hpp"
#include "unimux/core/status.hpp"
#include "unimux/core/time.hpp"
#include "unimux/pal/ports/clock.hpp"
#include "unimux/pal/ports/exti.hpp"
#include "unimux/pal/ports/gpio.hpp"
#include "unimux/pal/ports/spi.hpp"
#include "unimux/device/sensor/motion/motion.hpp"
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

namespace unimux::device
{
enum class ICM45686AccelRange : std::uint8_t
{
    Range32G = 0x00,
    Range16G = 0x10,
    Range8G = 0x20,
    Range4G = 0x30,
    Range2G = 0x40,
};

enum class ICM45686GyroRange : std::uint8_t
{
    Range4000 = 0x00,
    Range2000 = 0x10,
    Range1000 = 0x20,
    Range500 = 0x30,
    Range250 = 0x40,
    Range125 = 0x50,
    Range62_5 = 0x60,
    Range31_25 = 0x70,
    Range15_625 = 0x80,
};

enum class ICM45686ODR : std::uint8_t
{
    Hz6400 = 0x03,
    Hz3200 = 0x04,
    Hz1600 = 0x05,
    Hz800 = 0x06,
    Hz400 = 0x07,
    Hz200 = 0x08,
    Hz100 = 0x09,
    Hz50 = 0x0A,
    Hz25 = 0x0B,
    Hz12_5 = 0x0C,
};

struct ICM45686Config
{
    pal::Pin cs{pal::NO_PIN};
    // 数据就绪输出脚。NO_PIN 表示不用中断:read() 保持阻塞轮询语义。
    // 哪根 INT 脚、什么极性、写哪些寄存器取决于芯片手册与原理图,由板级提供
    // drdy_control 回调去配置;驱动只负责「中断来了就发起 DMA」。
    pal::Pin drdy{pal::NO_PIN};
    ICM45686AccelRange accel_range{ICM45686AccelRange::Range16G};
    ICM45686GyroRange gyro_range{ICM45686GyroRange::Range2000};
    ICM45686ODR accel_odr{ICM45686ODR::Hz800};
    ICM45686ODR gyro_odr{ICM45686ODR::Hz800};
    core::Duration online_timeout{std::chrono::milliseconds{20}};
};

/**
 * @brief 数据就绪输出的使能钩子
 * @note 由板级实现:把传感器配成「有数据就拉引脚」。驱动不写死寄存器地址,
 *       因为要跟着实际接到哪根 INT 脚、上拉/推挽极性一起变。
 */
using ICM45686DrdyControl = core::Callback<core::Status(bool enable) noexcept>;

// ICM45686 驱动。加速度计、陀螺仪、温度在同一次 14 字节突发读取中取回。
// 低通与平均固定为 ODR/4、1 次平均,不开放配置。
//
// 两种读法:
//   阻塞(默认)        read() 现场发起一次突发读,适合没接中断的板子。
//   中断触发 DMA       start() 之后由 DRDY 中断发起 submit(),完成回调里发布;
//                     read() 改为「取最近一帧」,没有新帧返回 NotReady。
//                     这样采样时刻由传感器决定,不受轮询周期抖动影响。
class ICM45686 final : public MotionSource
{
public:
    static constexpr std::uint32_t TRANSFER_TIMEOUT_MS = 5U;
    static constexpr std::size_t BURST_SIZE = 14U;

    ICM45686(pal::SPIPort &spi, pal::GPIO &gpio, pal::Clock &clock,
             const ICM45686Config &config, pal::EXTIPort *exti = nullptr,
             ICM45686DrdyControl drdy_control = {}) noexcept;

    ICM45686(const ICM45686 &) = delete;
    ICM45686 &operator=(const ICM45686 &) = delete;

    // 复位、校验 WHO_AM_I、写量程/速率/滤波,最后使能并等待稳定。阻塞约 100 ms。
    // 片选非法返回 InvalidArgument;总线事务失败返回 PlatformError,复位超时返回 Timeout。
    [[nodiscard]] core::Status init() noexcept;

    // 未初始化返回 NotInitialized,总线事务失败返回 PlatformError。
    [[nodiscard]] core::Result<MotionSample> read(core::TimePoint now) noexcept override;
    [[nodiscard]] bool is_online(core::TimePoint now) const noexcept override;

    // ---- 中断触发 DMA ----

    /**
     * @brief 使能数据就绪输出并挂上 EXTI,之后由中断链路自行采集
     * @note 只有配置里给了 drdy 且构造时传了 exti 才可用,否则返回 Unsupported。
     * @param exti 外部中断端口,生命周期须覆盖本对象
     * @param drdy_control 板级提供的 DRDY 使能钩子
     * @return core::Status Ok 表示已启动
     */
    [[nodiscard]] core::Status start() noexcept;

    /**
     * @brief 停止采集并摘掉 EXTI
     * @return core::Status 状态
     */
    [[nodiscard]] core::Status stop() noexcept;

    // 是否处于中断触发模式(配置了 drdy 且已 start)
    [[nodiscard]] bool is_async() const noexcept;

    // 采集链路的事件唤醒钩子:发布新帧后 fire,供上层唤醒任务
    void set_event_hook(core::EventHook hook) noexcept
    {
        event_hook_ = hook;
    }

    [[nodiscard]] bool is_initialized() const noexcept;
    [[nodiscard]] std::uint32_t frame_count() const noexcept;
    [[nodiscard]] std::uint32_t error_count() const noexcept;
    // 中断模式下因为上一帧还在途而丢掉的 DRDY 次数
    [[nodiscard]] std::uint32_t dropped() const noexcept;

private:
    // 一帧原始突发 + 它的采样时刻(DRDY 中断里取,不是完成时刻)
    struct Pending
    {
        std::array<std::uint8_t, BURST_SIZE> raw{};
        core::TimePoint stamp{};
    };

    bool read_regs(std::uint8_t reg, std::uint8_t *data, std::size_t size) noexcept;
    bool write_regs(std::uint8_t reg, const std::uint8_t *data, std::size_t size) noexcept;
    bool write_reg(std::uint8_t reg, std::uint8_t value) noexcept;
    bool write_indirect(std::uint16_t address, std::uint8_t mask, std::uint8_t value) noexcept;

    // 中断链路
    [[nodiscard]] bool submit_locked() noexcept;
    // 使能/关闭 INT1 的数据就绪输出。板级给了 drdy_control 就用它,否则写内建寄存器。
    [[nodiscard]] core::Status enable_drdy(bool enable) noexcept;
    void on_drdy(bool in_isr) noexcept;
    void on_complete(bool in_isr, core::Status status) noexcept;

    // 把原始突发换算成样本
    [[nodiscard]] MotionSample to_sample(const std::array<std::uint8_t, BURST_SIZE> &raw,
                                      core::TimePoint stamp) const noexcept;

    pal::SPIPort &spi_;
    pal::GPIO &gpio_;
    pal::Clock &clock_;
    ICM45686Config config_;

    // 片选对象由板级给的 GPIO + 配置里的引脚组装,事务里直接用,不再传裸引脚。
    pal::CSPin cs_;

    float accel_sensitivity_{0.0f};    // m/s² 每 LSB
    float gyro_sensitivity_{0.0f};     // rad/s 每 LSB

    bool is_initialized_{false};

    // ---- 中断触发 DMA 的状态 ----
    pal::EXTIPort *exti_{nullptr};
    ICM45686DrdyControl drdy_control_{};
    std::array<std::uint8_t, BURST_SIZE + 1U> tx_{};
    std::array<std::uint8_t, BURST_SIZE + 1U> rx_{};
    core::LatestValue<Pending> latest_{};
    core::EventHook event_hook_{};
    core::TimePoint drdy_stamp_{};        // 只在中断链路里读写
    std::uint32_t last_read_version_{0U};
    std::atomic<bool> in_flight_{false};        // 中断与任务共享
    std::atomic<bool> started_{false};
    std::atomic<std::uint32_t> frame_count_{0U};
    std::atomic<std::uint32_t> error_count_{0U};
    std::atomic<std::uint32_t> dropped_count_{0U};

    // 阻塞模式的状态
    core::TimePoint last_sample_{};
    bool has_sample_{false};
};
}    // namespace unimux::device
