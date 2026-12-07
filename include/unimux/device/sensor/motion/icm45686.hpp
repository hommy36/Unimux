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
 * @file icm45686.hpp
 * @brief 提供 ICM45686 六轴 IMU 的驱动。
 * @date 2026-12-06
 * @details 加速度计、陀螺仪与温度在同一次 14 字节突发读取中取回,天然时间对齐。
 *          低通与平均固定为 ODR 的四分之一、1 次平均,不开放配置。
 * @note 两种读法:默认阻塞,read() 现场发起一次突发读,适合没接中断的板子;
 *       start() 之后由数据就绪中断发起异步提交,完成回调里发布,read() 改为取最近一帧,
 *       没有新帧返回 NotReady。这样采样时刻由传感器决定,不受轮询周期抖动影响。
 */
#pragma once
#include "unimux/core/event_hook.hpp"
#include "unimux/core/latest_value.hpp"
#include "unimux/core/result.hpp"
#include "unimux/core/status.hpp"
#include "unimux/core/time.hpp"
#include "unimux/device/sensor/motion/motion.hpp"
#include "unimux/pal/ports/clock.hpp"
#include "unimux/pal/ports/exti.hpp"
#include "unimux/pal/ports/gpio.hpp"
#include "unimux/pal/ports/spi.hpp"
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

namespace unimux::device
{
/**
 * @brief 加速度计量程
 */
enum class ICM45686AccelRange : std::uint8_t
{
    Range32G = 0x00,    ///< 正负 32 g
    Range16G = 0x10,    ///< 正负 16 g
    Range8G = 0x20,     ///< 正负 8 g
    Range4G = 0x30,     ///< 正负 4 g
    Range2G = 0x40,     ///< 正负 2 g
};

/**
 * @brief 陀螺仪量程
 */
enum class ICM45686GyroRange : std::uint8_t
{
    Range4000 = 0x00,     ///< 正负 4000 度每秒
    Range2000 = 0x10,     ///< 正负 2000 度每秒
    Range1000 = 0x20,     ///< 正负 1000 度每秒
    Range500 = 0x30,      ///< 正负 500 度每秒
    Range250 = 0x40,      ///< 正负 250 度每秒
    Range125 = 0x50,      ///< 正负 125 度每秒
    Range62_5 = 0x60,     ///< 正负 62.5 度每秒
    Range31_25 = 0x70,    ///< 正负 31.25 度每秒
    Range15_625 = 0x80,   ///< 正负 15.625 度每秒
};

/**
 * @brief 输出数据率,加速度计与陀螺仪共用
 */
enum class ICM45686ODR : std::uint8_t
{
    Hz6400 = 0x03,    ///< 6400 Hz
    Hz3200 = 0x04,    ///< 3200 Hz
    Hz1600 = 0x05,    ///< 1600 Hz
    Hz800 = 0x06,     ///< 800 Hz
    Hz400 = 0x07,     ///< 400 Hz
    Hz200 = 0x08,     ///< 200 Hz
    Hz100 = 0x09,     ///< 100 Hz
    Hz50 = 0x0A,      ///< 50 Hz
    Hz25 = 0x0B,      ///< 25 Hz
    Hz12_5 = 0x0C,    ///< 12.5 Hz
};

/**
 * @brief ICM45686 的配置
 */
struct ICM45686Config
{
    pal::Pin cs{pal::NO_PIN};                                   ///< 片选引脚
    /// 数据就绪输出引脚。NO_PIN 表示不用中断,read() 保持阻塞轮询语义。
    /// 哪根 INT 脚、什么极性、写哪些寄存器取决于芯片手册与原理图,
    /// 由板级提供 drdy_control 回调去配置;驱动只负责中断来了就发起 DMA。
    pal::Pin drdy{pal::NO_PIN};
    ICM45686AccelRange accel_range{ICM45686AccelRange::Range16G};      ///< 加速度计量程
    ICM45686GyroRange gyro_range{ICM45686GyroRange::Range2000};        ///< 陀螺仪量程
    ICM45686ODR accel_odr{ICM45686ODR::Hz800};                         ///< 加速度计输出数据率
    ICM45686ODR gyro_odr{ICM45686ODR::Hz800};                          ///< 陀螺仪输出数据率
    core::Duration online_timeout{std::chrono::milliseconds{20}};      ///< 超过此时长没有新样本判为离线
};

/**
 * @brief 数据就绪输出的使能钩子
 * @note 由板级实现:把传感器配成有数据就拉引脚。驱动不写死寄存器地址,
 *       因为要跟着实际接到哪根 INT 脚、上拉或推挽极性一起变。
 */
using ICM45686DrdyControl = core::Callback<core::Status(bool enable) noexcept>;

/**
 * @brief ICM45686 六轴 IMU
 */
class ICM45686 final : public MotionSource
{
public:
    static constexpr std::uint32_t TRANSFER_TIMEOUT_MS = 5U;    ///< 单次 SPI 事务的超时,单位毫秒
    static constexpr std::size_t BURST_SIZE = 14U;              ///< 一次突发读的字节数

    /**
     * @brief 绑定总线与配置
     * @param spi SPI 端口
     * @param gpio 提供片选电平的端口
     * @param clock 时钟端口
     * @param config 配置
     * @param exti 外部中断端口,异步采集需要;nullptr 表示不用中断
     * @param drdy_control 数据就绪的使能回调,为空时写内建寄存器
     */
    explicit ICM45686(pal::SPIPort &spi, pal::GPIO &gpio, pal::Clock &clock,
                      const ICM45686Config &config, pal::EXTIPort *exti = nullptr,
                      ICM45686DrdyControl drdy_control = {}) noexcept;

    /// 不可拷贝:内部持有端口引用与中断链路状态
    ICM45686(const ICM45686 &) = delete;
    ICM45686 &operator=(const ICM45686 &) = delete;

    /**
     * @brief 复位、校验 WHO_AM_I、写量程与速率,最后使能并等待稳定
     * @return 成功返回 Ok;片选非法返回 InvalidArgument;
     *         总线事务失败返回 PlatformError;复位超时返回 Timeout
     * @note 阻塞约 100 毫秒。
     */
    [[nodiscard]] core::Status init() noexcept;

    /**
     * @brief 读取一帧样本
     * @param now 当前时刻
     * @return 成功时带样本;未初始化返回 NotInitialized;
     *         总线事务失败返回 PlatformError
     * @note 阻塞模式下现场发起一次突发读;异步模式下取最近一帧,没有新帧返回 NotReady。
     */
    [[nodiscard]] core::Result<MotionSample> read(core::TimePoint now) noexcept override;

    /**
     * @brief 判断最近一帧是否在超时窗口内
     * @param now 当前时刻
     * @return true 表示在线
     */
    [[nodiscard]] bool is_online(core::TimePoint now) const noexcept override;

    /**
     * @brief 使能数据就绪输出并挂上外部中断,之后由中断链路自行采集
     * @return 成功返回 Ok;配置里没给 drdy 或构造时没传 exti 时返回 Unsupported
     */
    [[nodiscard]] core::Status start() noexcept;

    /**
     * @brief 停止采集并摘掉外部中断
     * @return 成功返回 Ok
     */
    [[nodiscard]] core::Status stop() noexcept;

    /**
     * @brief 是否处于中断触发模式
     * @return true 表示配置了 drdy 且已 start
     */
    [[nodiscard]] bool is_async() const noexcept;

    /**
     * @brief 绑定采集链路的事件唤醒钩子
     * @param hook 钩子,空钩子表示不通知
     * @note 发布新帧后触发,供上层唤醒任务。
     */
    void set_event_hook(core::EventHook hook) noexcept
    {
        event_hook_ = hook;
    }

    /**
     * @brief 是否已成功初始化
     * @return true 表示 init() 成功过
     */
    [[nodiscard]] bool is_initialized() const noexcept;

    /**
     * @brief 累计成功读取的帧数
     * @return 帧数
     */
    [[nodiscard]] std::uint32_t frame_count() const noexcept;

    /**
     * @brief 累计 SPI 事务失败次数
     * @return 次数
     */
    [[nodiscard]] std::uint32_t error_count() const noexcept;

    /**
     * @brief 累计丢失的数据就绪边沿数
     * @return 中断模式下因为上一帧还在途而丢掉的次数
     */
    [[nodiscard]] std::uint32_t dropped() const noexcept;

private:
    /**
     * @brief 一帧原始突发与它的采样时刻
     */
    struct Pending
    {
        std::array<std::uint8_t, BURST_SIZE> raw{};    ///< 原始突发数据
        core::TimePoint stamp{};                       ///< 采样时刻,取中断边沿而非完成时刻
    };

    /// 读连续寄存器
    bool read_regs(std::uint8_t reg, std::uint8_t *data, std::size_t size) noexcept;
    /// 写连续寄存器
    bool write_regs(std::uint8_t reg, const std::uint8_t *data, std::size_t size) noexcept;
    /// 写单个寄存器
    bool write_reg(std::uint8_t reg, std::uint8_t value) noexcept;
    /// 按掩码间接改写寄存器
    bool write_indirect(std::uint16_t address, std::uint8_t mask, std::uint8_t value) noexcept;

    /**
     * @brief 在总线空闲时提交一次突发读
     * @return true 表示已提交
     */
    [[nodiscard]] bool submit_locked() noexcept;

    /**
     * @brief 使能或关闭数据就绪输出
     * @param enable true 为使能
     * @return 成功返回 Ok
     * @note 板级给了 drdy_control 就用它,否则写内建寄存器。
     */
    [[nodiscard]] core::Status enable_drdy(bool enable) noexcept;

    /**
     * @brief 数据就绪中断的回调
     * @param in_isr 是否来自中断上下文
     */
    void on_drdy(bool in_isr) noexcept;

    /**
     * @brief SPI 事务完成的回调
     * @param in_isr 是否来自中断上下文
     * @param status 本次事务的结果
     */
    void on_complete(bool in_isr, core::Status status) noexcept;

    /**
     * @brief 把原始突发换算成样本
     * @param raw 原始数据
     * @param stamp 采样时刻
     * @return 换算后的样本
     */
    [[nodiscard]] MotionSample to_sample(const std::array<std::uint8_t, BURST_SIZE> &raw,
                                         core::TimePoint stamp) const noexcept;

    pal::SPIPort &spi_;      ///< SPI 端口
    pal::GPIO &gpio_;        ///< GPIO 端口
    pal::Clock &clock_;      ///< 时钟端口
    ICM45686Config config_;    ///< 配置副本

    pal::CSPin cs_;    ///< 片选对象

    float accel_sensitivity_{0.0f};    ///< 加速度换算系数,单位 m/s² 每 LSB
    float gyro_sensitivity_{0.0f};     ///< 角速度换算系数,单位 rad/s 每 LSB

    bool is_initialized_{false};    ///< 是否已初始化

    pal::EXTIPort *exti_{nullptr};           ///< 外部中断端口
    ICM45686DrdyControl drdy_control_{};     ///< 数据就绪的使能回调
    std::array<std::uint8_t, BURST_SIZE + 1U> tx_{};    ///< 突发读的发送缓冲
    std::array<std::uint8_t, BURST_SIZE + 1U> rx_{};    ///< 突发读的接收缓冲
    core::LatestValue<Pending> latest_{};               ///< 最近一帧
    core::EventHook event_hook_{};                      ///< 采集链路的事件钩子
    core::TimePoint drdy_stamp_{};         ///< 边沿时刻,只在中断链路里读写
    std::uint32_t last_read_version_{0U};    ///< 上一次读取的版本
    std::atomic<bool> in_flight_{false};        ///< 是否有事务在途,中断与任务共享
    std::atomic<bool> started_{false};          ///< 异步采集是否已启动
    std::atomic<std::uint32_t> frame_count_{0U};    ///< 成功读取的帧数
    std::atomic<std::uint32_t> error_count_{0U};    ///< SPI 事务失败次数
    std::atomic<std::uint32_t> dropped_count_{0U};    ///< 被覆盖的边沿计数

    core::TimePoint last_sample_{};    ///< 阻塞模式下最近一帧的时刻
    bool has_sample_{false};           ///< 阻塞模式下是否拿到过样本
};
}    // namespace unimux::device
