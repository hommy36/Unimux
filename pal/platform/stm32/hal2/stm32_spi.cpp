/**
================================================================================

          ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
          ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
          ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
          ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
          ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
           ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
last update: 2026-12-04
================================================================================
 * @brief 提供 STM32 HAL2 SPI 端口的具体实现。
================================================================================
 */
#include "unimux/pal/platform/stm32/hal2/stm32_spi.hpp"
#include "unimux/pal/platform/stm32/hal2/stm32_pin_map.hpp"
#include "unimux/pal/platform/stm32/stm32_dcache.hpp"
#include "unimux/pal/platform/stm32/stm32_interrupt.hpp"
#include <algorithm>
#include <cstring>

#if USE_HAL_SPI_MODULE
namespace unimux::pal::stm32
{
namespace
{
constexpr std::size_t MAX_INSTANCES = 4U;
constexpr std::size_t MAX_HAL_SIZE = 0xFFFFU;
constexpr std::size_t READ_CHUNK = 32U;
constexpr std::uint8_t READ_FILL = 0xFFU;

alignas(32) std::uint8_t dma_tx[MAX_INSTANCES][STM32SPI::DMA_STAGE_SIZE];
alignas(32) std::uint8_t dma_rx[MAX_INSTANCES][STM32SPI::DMA_STAGE_SIZE];

STM32SPI *registry[MAX_INSTANCES]{};

class ChipSelectGuard
{
public:
    explicit ChipSelectGuard(const CSPin *cs) noexcept : cs_{cs}
    {
        if (cs_ != nullptr)
        {
            cs_->select();
        }
    }

    ~ChipSelectGuard()
    {
        if (cs_ != nullptr)
        {
            cs_->deselect();
        }
    }

    ChipSelectGuard(const ChipSelectGuard &) = delete;
    ChipSelectGuard &operator=(const ChipSelectGuard &) = delete;

private:
    const CSPin *cs_;
};

/**
 * @brief 把 HAL 状态码折成 core 状态码
 * @note 总线冲突(HAL_BUSY)单独报 Busy,和硬件故障区分开。
 * @param status HAL 返回码
 * @return core::Status 状态
 */
core::Status error_from_hal(hal_status_t status) noexcept
{
    using core::Source;
    using core::StatusCode;

    if (status == HAL_BUSY)
    {
        return {StatusCode::Busy, Source::Pal, static_cast<std::uint16_t>(status)};
    }
    return {StatusCode::PlatformError, Source::Pal, static_cast<std::uint16_t>(status)};
}
}    // namespace

STM32SPI::STM32SPI(hal_spi_handle_t &spi, pal::GPIO &gpio) noexcept : spi_{spi}, gpio_{gpio}
{
    // 同一个 HAL 句柄只能包装一次:先查重再注册回调。重复注册会把先注册实例的回调覆盖掉
    // (派发按句柄查表,永远只找得到第一个),两个对象还会抢同一个外设。
    // slot_ 保持无效,所有接口明确失败(见 is_ready)。
    if (find(&spi_) != nullptr)
    {
        return;
    }
    // HAL 回调只在构造时注册一次。以前每个 submit() 都注册一遍,等于每次传输
    // 都在 HAL 层做一次 __HAL_LOCK;submit 允许在中断里调用之后,这个开销就落到
    // 了 ISR 里,必须搬出来。注册失败的实例不能再发异步事务(见 submit)。
#if defined(USE_HAL_SPI_REGISTER_CALLBACKS) && (USE_HAL_SPI_REGISTER_CALLBACKS == 1)
    const bool cplt_ok = HAL_SPI_RegisterTxRxCpltCallback(
                             &spi_, [](hal_spi_handle_t *handle) { dispatch_complete(handle); }) ==
                         HAL_OK;
    const bool error_ok = HAL_SPI_RegisterErrorCallback(
                              &spi_, [](hal_spi_handle_t *handle) { dispatch_error(handle); }) ==
                          HAL_OK;
    callbacks_ready_ = cplt_ok && error_ok;
#endif

    const InterruptMask lock;
    for (std::size_t index = 0U; index < MAX_INSTANCES; ++index)
    {
        if (registry[index] == nullptr)
        {
            registry[index] = this;
            slot_ = static_cast<std::uint8_t>(index);
            break;
        }
    }
}

STM32SPI::~STM32SPI()
{
    {
        const InterruptMask lock;
        if (slot_ < MAX_INSTANCES)
        {
            registry[slot_] = nullptr;
        }
    }

    if (state_ != State::Idle)
    {
        (void)HAL_SPI_Abort(&spi_);
        write_cs(true);
    }
}

STM32SPI *STM32SPI::find(hal_spi_handle_t *handle) noexcept
{
    for (auto *instance : registry)
    {
        if (instance != nullptr && &instance->spi_ == handle)
        {
            return instance;
        }
    }
    return nullptr;
}

bool STM32SPI::is_ready() const noexcept
{
    // 句柄被别的实例先注册走(或注册表已满)时本对象没有槽位:不能让它再驱动同一个外设
    return slot_ < MAX_INSTANCES && HAL_SPI_GetState(&spi_) != HAL_SPI_STATE_RESET &&
           HAL_SPI_GetDataWidth(&spi_) == HAL_SPI_DATA_WIDTH_8_BIT;
}

bool STM32SPI::claim(State target) noexcept
{
    const InterruptMask lock;
    if (state_ != State::Idle)
    {
        return false;
    }
    state_ = target;
    return true;
}

void STM32SPI::release_idle() noexcept
{
    const InterruptMask lock;
    state_ = State::Idle;
}

void STM32SPI::write_cs(bool high) noexcept
{
    if (cs_ != nullptr)
    {
        if (high)
        {
            cs_->deselect();
        }
        else
        {
            cs_->select();
        }
    }
}

bool STM32SPI::is_busy() const noexcept
{
    const InterruptMask lock;
    return state_ != State::Idle;
}

core::Status STM32SPI::transfer(const SPIRequest &request, core::Duration timeout) noexcept
{
    using core::Source;
    using core::StatusCode;

    if (!is_ready())
    {
        return {StatusCode::NotInitialized, Source::Pal};
    }
    if (request.segments.empty())
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }
    for (const SPISegment &segment : request.segments)
    {
        if (segment.tx_size == 0U && segment.rx_size == 0U)
        {
            return {StatusCode::InvalidArgument, Source::Pal};
        }
        if ((segment.tx_size > 0U && segment.tx == nullptr) ||
            (segment.rx_size > 0U && segment.rx == nullptr))
        {
            return {StatusCode::InvalidArgument, Source::Pal};
        }
    }
    if (is_blocking_forbidden_context())
    {
        return {StatusCode::InvalidContext, Source::Pal};
    }
    if (request.cs != nullptr && !request.cs->is_valid())
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }
    if (!claim(State::Blocking))
    {
        return {StatusCode::Busy, Source::Pal};
    }

    cs_ = request.cs;
    const std::uint32_t timeout_ms = core::to_ms(timeout);

    core::Status result = core::Ok;
    {
        // 先析构片选守卫拉高 CS,再 release_idle() 释放总线
        const ChipSelectGuard chip_select{cs_};

        std::uint8_t fill[READ_CHUNK];
        std::fill_n(fill, READ_CHUNK, READ_FILL);
        std::uint8_t discard[READ_CHUNK];

        for (const SPISegment &segment : request.segments)
        {
            const std::size_t clock =
                segment.tx_size > segment.rx_size ? segment.tx_size : segment.rx_size;
            std::size_t offset = 0U;
            while (offset < clock)
            {
                const std::size_t remaining = clock - offset;
                const std::size_t tx_left =
                    segment.tx_size > offset ? segment.tx_size - offset : 0U;
                const std::size_t rx_left =
                    segment.rx_size > offset ? segment.rx_size - offset : 0U;

                const bool direct = (tx_left >= remaining) &&
                                    (segment.rx == nullptr || rx_left >= remaining);
                const std::size_t limit = direct ? MAX_HAL_SIZE : READ_CHUNK;
                std::size_t chunk = remaining < limit ? remaining : limit;
                if (tx_left > 0U && tx_left < chunk)
                {
                    chunk = tx_left;
                }
                if (rx_left > 0U && rx_left < chunk)
                {
                    chunk = rx_left;
                }

                const bool tx_full = tx_left >= chunk;
                const bool rx_full = rx_left >= chunk;
                const std::uint8_t *tx_ptr = tx_full ? segment.tx + offset : fill;
                std::uint8_t *rx_ptr = rx_full ? segment.rx + offset : discard;
                const auto count = static_cast<std::uint32_t>(chunk);

                hal_status_t status = HAL_ERROR;
                if (rx_full)
                {
                    status = HAL_SPI_TransmitReceive(&spi_, tx_ptr, rx_ptr, count, timeout_ms);
                }
                else if (tx_full)
                {
                    status = HAL_SPI_Transmit(&spi_, tx_ptr, count, timeout_ms);
                }
                else
                {
                    status = HAL_SPI_Transmit(&spi_, fill, count, timeout_ms);
                }
                if (status != HAL_OK)
                {
                    result = error_from_hal(status);
                    break;
                }
                offset += chunk;
            }
            if (!result.is_ok())
            {
                break;
            }
        }
    }

    release_idle();
    return result;
}

core::Status STM32SPI::submit(const SPIRequest &request, SPICompletion callback) noexcept
{
    using core::Source;
    using core::StatusCode;

    if (!is_ready())
    {
        return {StatusCode::NotInitialized, Source::Pal};
    }
    if (request.segments.size() != 1U)
    {
        return {StatusCode::Unsupported, Source::Pal};
    }

    const SPISegment &segment = request.segments.front();
    const std::size_t clock =
        segment.tx_size > segment.rx_size ? segment.tx_size : segment.rx_size;
    if (clock == 0U || clock > DMA_STAGE_SIZE)
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }
    if (segment.tx == nullptr && segment.rx == nullptr)
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }
    if ((segment.tx_size > 0U && segment.tx == nullptr) ||
        (segment.rx_size > 0U && segment.rx == nullptr))
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }
    if (slot_ >= MAX_INSTANCES || spi_.hdma_tx == nullptr || spi_.hdma_rx == nullptr)
    {
        return {StatusCode::Unsupported, Source::Pal};
    }
    // 回调在构造时注册一次(见构造函数)。没注册成功就不要发:
    // 异步永远等不到完成通知,发出去只会永久占用总线状态。
    if (!callbacks_ready_)
    {
        return {StatusCode::PlatformError, Source::Pal};
    }
    // 允许在中断里提交:这条路径没有 tick 等待,只有寄存器写入与
    // HAL_SPI_TransmitReceive_DMA(HAL 内部判忙即返回,不自旋)。
    // 也允许在完成回调里再提交下一次传输——finish_dma 在 fire 用户回调之前
    // 已经把 state_ 归 Idle、done_callback_ 清空,链式提交是安全的。
    // 总线忙由 claim() 返回 Busy 兜底。
    if (request.cs != nullptr && !request.cs->is_valid())
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }
    // 从抢占成功到 DMA 启动必须整段关中断:claim() 之后状态已经不是 Idle,abort()
    // 能在这个窗口把状态改成 Aborting 并清掉回调,而这里随后还会拉低片选并启动 DMA,
    // 结果是一条没人收尾的在途传输——片选停在低电平,总线永久占用。
    // 掩码因此提到 claim() 之前,一直持有到 DMA 启动与失败清理结束;
    // claim() 内部再取一次掩码是安全嵌套。
    const InterruptMask lock;
    if (!claim(State::Pending))
    {
        return {StatusCode::Busy, Source::Pal};
    }

    std::uint8_t *tx_stage = dma_tx[slot_];
    std::uint8_t *rx_stage = dma_rx[slot_];
    if (segment.tx != nullptr && segment.tx_size > 0U)
    {
        std::memcpy(tx_stage, segment.tx, segment.tx_size);
        if (segment.tx_size < clock)
        {
            std::memset(tx_stage + segment.tx_size, READ_FILL, clock - segment.tx_size);
        }
    }
    else
    {
        std::memset(tx_stage, READ_FILL, clock);
    }
    std::memset(rx_stage, 0, clock);
    clean_dcache(tx_stage, clock);
    clean_dcache(rx_stage, clock);

    active_segment_ = segment;
    active_size_ = clock;
    done_callback_ = callback;
    cs_ = request.cs;

    write_cs(false);
    const hal_status_t dma_status = HAL_SPI_TransmitReceive_DMA(
        &spi_, tx_stage, rx_stage, static_cast<std::uint32_t>(clock));
    if (dma_status != HAL_OK)
    {
        write_cs(true);
        done_callback_ = nullptr;
        state_ = State::Idle;
        return error_from_hal(dma_status);
    }
    return core::Ok;
}

core::Status STM32SPI::abort() noexcept
{
    using core::Source;
    using core::StatusCode;

    if (is_blocking_forbidden_context())
    {
        return {StatusCode::InvalidContext, Source::Pal};
    }

    {
        const InterruptMask lock;
        if (state_ == State::Idle)
        {
            return core::Ok;
        }
        if (state_ == State::Blocking || state_ == State::Aborting || state_ == State::Completing)
        {
            return {StatusCode::Busy, Source::Pal};
        }
        state_ = State::Aborting;
    }

    const hal_status_t status = HAL_SPI_Abort(&spi_);
    write_cs(true);
    {
        const InterruptMask lock;
        done_callback_ = nullptr;
        state_ = State::Idle;
    }
    return status == HAL_OK
               ? core::Ok
               : core::Status{StatusCode::PlatformError, Source::Pal,
                              static_cast<std::uint16_t>(status)};
}

void STM32SPI::finish_dma(core::Status status) noexcept
{
    SPISegment segment{};
    std::size_t active_size = 0U;
    SPICompletion callback{};
    {
        const InterruptMask lock;
        if (state_ != State::Pending)
        {
            return;
        }
        state_ = State::Completing;
        segment = active_segment_;
        active_size = active_size_;
        callback = done_callback_;
        done_callback_ = nullptr;
    }

    if (status.is_ok() && segment.rx != nullptr && slot_ < MAX_INSTANCES)
    {
        const std::size_t copy =
            segment.rx_size < active_size ? segment.rx_size : active_size;
        invalidate_dcache(dma_rx[slot_], active_size);
        std::memcpy(segment.rx, dma_rx[slot_], copy);
    }
    write_cs(true);

    {
        const InterruptMask lock;
        __DMB();
        state_ = State::Idle;
    }
    if (callback.is_valid())
    {
        // in_isr 现场判定：完成回调通常在 DMA 中断里触发。
        callback(in_interrupt_context(), status);
    }
}

void STM32SPI::dispatch_complete(hal_spi_handle_t *handle) noexcept
{
    if (auto *instance = find(handle))
    {
        instance->finish_dma(core::Ok);
    }
}

void STM32SPI::dispatch_error(hal_spi_handle_t *handle) noexcept
{
    if (auto *instance = find(handle))
    {
        instance->finish_dma({core::StatusCode::PlatformError, core::Source::Pal});
    }
}
}    // namespace unimux::pal::stm32

#if !defined(USE_HAL_SPI_REGISTER_CALLBACKS) || (USE_HAL_SPI_REGISTER_CALLBACKS == 0)
extern "C" void HAL_SPI_TxRxCpltCallback(hal_spi_handle_t *hspi)
{
    unimux::pal::stm32::STM32SPI::dispatch_complete(hspi);
}

extern "C" void HAL_SPI_ErrorCallback(hal_spi_handle_t *hspi)
{
    unimux::pal::stm32::STM32SPI::dispatch_error(hspi);
}
#endif
#endif
