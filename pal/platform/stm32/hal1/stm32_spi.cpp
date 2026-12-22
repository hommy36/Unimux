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
 * @brief 提供 STM32 HAL1 SPI 传输的接口。
================================================================================
 */
#include "unimux/pal/platform/stm32/hal1/stm32_spi.hpp"
#include "unimux/pal/platform/stm32/stm32_dcache.hpp"
#include "unimux/pal/platform/stm32/stm32_interrupt.hpp"
#include "unimux/pal/platform/stm32/hal1/stm32_pin_map.hpp"
#include <cstring>

namespace unimux::pal::stm32
{
namespace
{
// HAL 的 Size 参数是 uint16_t,超过就分批传输，片选期间不断开
constexpr std::size_t MAX_HAL_SIZE = 0xFFFFU;

// 只接收时发送的填充字节。
constexpr std::uint8_t READ_FILL = 0xFFU;

constexpr std::size_t READ_CHUNK = 32U;

constexpr std::size_t MAX_INSTANCES = 4U;

// H7 的缓存行是 32 字节
constexpr std::size_t CACHE_LINE = 32U;

// DMA 缓冲区:有 D-Cache 的系列由链接脚本放进 .dma_buffer 段,并按缓存行对齐
#if defined(UNIMUX_DMA_BUFFER_SECTION)
alignas(CACHE_LINE) std::uint8_t dma_tx[MAX_INSTANCES][STM32SPI::DMA_STAGE_SIZE] UNIMUX_DMA_BUFFER_SECTION;
alignas(CACHE_LINE) std::uint8_t dma_rx[MAX_INSTANCES][STM32SPI::DMA_STAGE_SIZE] UNIMUX_DMA_BUFFER_SECTION;
#else
alignas(CACHE_LINE) std::uint8_t dma_tx[MAX_INSTANCES][STM32SPI::DMA_STAGE_SIZE];
alignas(CACHE_LINE) std::uint8_t dma_rx[MAX_INSTANCES][STM32SPI::DMA_STAGE_SIZE];
#endif

// HAL 回调只给句柄,靠这张表反查实例
STM32SPI *registry[MAX_INSTANCES]{};

void cache_clean(const void *address, std::size_t size) noexcept
{
    clean_dcache(address, size);
}

void cache_invalidate(const void *address, std::size_t size) noexcept
{
    invalidate_dcache(address, size);
}

/**
 * @brief 片选守卫
 * @note 构造即选中、析构即释放,保证事务内片选电平正确
*/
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
}    // namespace

/**
 * @brief 构造函数
 * @param handle HAL 句柄
*/
STM32SPI::STM32SPI(SPI_HandleTypeDef &handle) noexcept
    : handle_{handle}
{
    const InterruptMask mask;
    // 同一个 HAL 句柄只能包装一次:第二个实例拿不到槽位,完成回调也只会派给先注册的那个,
    // 两个对象抢同一个外设只会互相踩状态。slot_ 保持无效,所有接口明确失败(见 is_ready)。
    if (find(&handle_) != nullptr)
    {
        return;
    }
    for (std::size_t index = 0U; index < MAX_INSTANCES; ++index)
    {
        if (registry[index] == nullptr)
        {
            registry[index] = this;
            slot_ = static_cast<std::uint8_t>(index);    // 记录实例索引
            break;
        }
    }
}

/**
 * @brief 析构函数
*/
STM32SPI::~STM32SPI() noexcept
{
    // 先在关中断下从注册表摘除,避免 HAL_SPI_Abort 期间触发回调访问析构中的实例
    {
        const InterruptMask mask;
        if (slot_ < MAX_INSTANCES)
        {
            registry[slot_] = nullptr;    // 释放实例注册表
        }
    }

    // 在途事务先停掉,否则片选停在低电平、外设卡在 BUSY
    if (handle_.Instance != nullptr && state_ != State::Idle)
    {
        (void)HAL_SPI_Abort(&handle_);
        deselect_cs();
    }
}

/**
 * @brief 检查是否初始化
 * @return true 已初始化
 * @note false 未初始化
*/
bool STM32SPI::is_ready() const noexcept
{
    // 句柄被别的实例先注册走(或注册表已满)时本对象没有槽位:不能让它再驱动同一个外设
    return handle_.Instance != nullptr && slot_ < MAX_INSTANCES;
}

/**
 * @brief 抢占状态
 * @param target 目标状态
 * @return true 成功
 * @note false 失败
*/
bool STM32SPI::claim(State target) noexcept
{
    const InterruptMask mask;
    if (state_ != State::Idle)
    {
        return false;
    }
    state_ = target;
    return true;
}

/**
 * @brief 释放空闲状态
*/
void STM32SPI::release_idle() noexcept
{
    const InterruptMask mask;
    state_ = State::Idle;
}

/**
 * @brief 检查是否繁忙
 * @return true 正在传输
 * @note false 传输完成
*/
bool STM32SPI::is_busy() const noexcept
{
    const InterruptMask mask;
    return state_ != State::Idle;
}

/**
 * @brief 同步传输
 * @param request 传输请求
 * @param timeout 超时时间
 * @return 传输状态,总线忙时返回 Busy
*/
core::Status STM32SPI::transfer(const SPIRequest &request, core::Duration timeout) noexcept
{
    using core::Source;
    using core::StatusCode;

    if (!is_ready() || handle_.Init.DataSize != SPI_DATASIZE_8BIT)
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
        // 长度非零却没给缓冲,后面会解引用空指针
        if ((segment.tx_size > 0U && segment.tx == nullptr) ||
            (segment.rx_size > 0U && segment.rx == nullptr))
        {
            return {StatusCode::InvalidArgument, Source::Pal};
        }
    }
    // 阻塞传输不能在中断里做,也不适合在关中断状态下做。
    if (is_blocking_forbidden_context())
    {
        return {StatusCode::InvalidContext, Source::Pal};
    }

    // 片选为空表示本次事务不控制;给了片选就必须是有效对象。
    if (request.cs != nullptr && !request.cs->is_valid())
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }
    if (!claim(State::Blocking))
    {
        return {StatusCode::Busy, Source::Pal};
    }

    // 抢占成功后再写共享成员,否则失败的调用会覆盖在途异步事务的片选
    cs_ = request.cs;
    const std::uint32_t timeout_ms = core::to_ms(timeout);

    core::Status result = core::Ok;
    {
        // 片选守卫必须放在 release_idle() 之前析构,防止释放总线后被 DRDY ISR 抢占并被旧守卫中途拉高 CS
        const ChipSelectGuard chip_select{cs_};

        // 只接收时充当发送源;发送缓冲不足时也用它补齐。
        std::uint8_t fill[READ_CHUNK];
        for (std::size_t i = 0U; i < READ_CHUNK; i++)
        {
            fill[i] = READ_FILL;
        }
        // 接收缓冲不足时,多余的字节省进这里丢掉。
        std::uint8_t discard[READ_CHUNK];

        for (const SPISegment &segment : request.segments)    // 遍历发送每个段
        {
            // 时钟数取两个方向的较大值,短的一方补齐或丢弃。
            const std::size_t clock =
                segment.tx_size > segment.rx_size ? segment.tx_size : segment.rx_size;
            std::size_t offset = 0U;

            while (offset < clock)
            {
                const std::size_t remaining = clock - offset;
                const std::size_t tx_left = segment.tx_size > offset ? segment.tx_size - offset : 0U;
                const std::size_t rx_left = segment.rx_size > offset ? segment.rx_size - offset : 0U;

                // 判断剩下的这段能不能整段直接交给 HAL ，能就用大块一次搬完，不能就把块大小限制在 32 字节
                const bool direct = (tx_left >= remaining) &&
                                    (segment.rx == nullptr || rx_left >= remaining);
                const std::size_t limit = direct ? MAX_HAL_SIZE : READ_CHUNK;

                std::size_t chunk = remaining < limit ? remaining : limit;
                // 不跨越发送或接收缓冲边界,保证每块要么整块直传,要么整块补齐。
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
                const auto hal_size = static_cast<std::uint16_t>(chunk);

                HAL_StatusTypeDef status = HAL_ERROR;
                if (rx_full)
                {
                    status = HAL_SPI_TransmitReceive(&handle_, const_cast<std::uint8_t *>(tx_ptr),
                                                     rx_ptr, hal_size, timeout_ms);
                }
                else if (tx_full)
                {
                    status = HAL_SPI_Transmit(&handle_, const_cast<std::uint8_t *>(tx_ptr),
                                              hal_size, timeout_ms);
                }
                else
                {
                    // 两个方向都不保留数据,时钟仍然要打满。
                    status = HAL_SPI_Transmit(&handle_, fill, hal_size, timeout_ms);
                }

                if (status != HAL_OK)
                {
                    // 总线忙:按 Ports 契约返回 Busy,调用方可以退避重试。
                    if (status == HAL_BUSY)
                    {
                        result = {StatusCode::Busy, Source::Pal, static_cast<std::uint16_t>(status)};
                    }
                    else
                    {
                        result = {StatusCode::PlatformError, Source::Pal, static_cast<std::uint16_t>(status)};
                    }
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
    release_idle();    // 片选已拉高,此时才释放总线状态
    return result;
}

/**
 * @brief 提交异步 DMA 传输
 * @param request 传输请求
 * @param done 完成回调
 * @return core::Status 状态码
 */
core::Status STM32SPI::submit(const SPIRequest &request, SPICompletion callback) noexcept
{
    using core::Source;
    using core::StatusCode;

    if (!is_ready() || handle_.Init.DataSize != SPI_DATASIZE_8BIT)
    {
        return {StatusCode::NotInitialized, Source::Pal};
    }

    // DMA 只能连续搬一段,多段事务请走 transfer
    if (request.segments.size() != 1U)
    {
        return {StatusCode::Unsupported, Source::Pal};
    }

    const SPISegment &segment = request.segments.front();
    const bool is_tx_only =
        (segment.rx == nullptr && segment.rx_size == 0U &&
         segment.tx != nullptr && segment.tx_size > 0U);
    const std::size_t clock = segment.tx_size > segment.rx_size ? segment.tx_size : segment.rx_size;
    if (clock == 0U || clock > (is_tx_only ? MAX_HAL_SIZE : DMA_STAGE_SIZE))
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }
    if ((segment.tx == nullptr && segment.rx == nullptr) ||
        (segment.tx == nullptr && segment.tx_size > 0U) ||
        (segment.rx == nullptr && segment.rx_size > 0U))
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }
    if (slot_ >= MAX_INSTANCES || handle_.hdmatx == nullptr ||
        (!is_tx_only && handle_.hdmarx == nullptr))
    {
        return {StatusCode::Unsupported, Source::Pal};
    }
    // 允许在中断里提交:这条路径没有 HAL_GetTick() 等待,只有寄存器写入与
    // HAL_SPI_Transmit*_DMA(HAL 内部 __HAL_LOCK 判忙即返回,不自旋)。
    // 也允许在完成回调里再提交下一次传输——finish_dma 在 fire 用户回调之前
    // 已经把 state_ 归 Idle、done_callback_ 清空,所以链式提交是安全的。
    // 总线上已有事务时由 claim() 返回 Busy 兜底,不需要在这里按上下文拒绝。

    // 片选为空表示本次事务不控制;给了片选就必须是有效对象。
    if (request.cs != nullptr && !request.cs->is_valid())
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }

    // 从抢占成功到 DMA 启动必须整段关中断:claim() 之后状态已经不是 Idle,abort()
    // 能在这个窗口把状态改成 Aborting 并清掉回调,而这里随后还会拉低片选并启动 DMA,
    // 结果是一条没人收尾的在途传输——片选停在低电平,总线永久占用。
    // 掩码因此提到 claim() 之前,一直持有到 DMA 启动与失败清理结束;
    // claim() 内部再取一次掩码是安全嵌套。
    const InterruptMask mask;
    if (!claim(State::Pending))
    {
        return {StatusCode::Busy, Source::Pal};
    }

    active_segment_ = segment;
    active_size_ = clock;
    done_callback_ = callback;
    cs_ = request.cs;

    HAL_StatusTypeDef dma_status = HAL_ERROR;
    if (is_tx_only)
    {
        if (segment.tx_size <= DMA_STAGE_SIZE)
        {
            std::uint8_t *tx_stage = dma_tx[slot_];
            std::memcpy(tx_stage, segment.tx, segment.tx_size);
            cache_clean(tx_stage, segment.tx_size);
            select_cs();
            dma_status = HAL_SPI_Transmit_DMA(
                &handle_, tx_stage, static_cast<std::uint16_t>(segment.tx_size));
        }
        else
        {
            // 大块纯写零拷贝直推:调用方保证源缓冲区位于 DMA 可访问内存(非 DTCMRAM)
            cache_clean(segment.tx, segment.tx_size);
            select_cs();
            dma_status = HAL_SPI_Transmit_DMA(
                &handle_, const_cast<std::uint8_t *>(segment.tx),
                static_cast<std::uint16_t>(segment.tx_size));
        }
    }
    else
    {
        std::uint8_t *tx_stage = dma_tx[slot_];
        std::uint8_t *rx_stage = dma_rx[slot_];

        // 发送缓冲不足时补 0xFF,把短缓冲拉齐到时钟长度。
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
        cache_clean(tx_stage, clock);
        // 接收前失效缓存,避免旧脏行在 DMA 写入后被回写覆盖。
        cache_invalidate(rx_stage, clock);

        select_cs();
        dma_status = HAL_SPI_TransmitReceive_DMA(
            &handle_, tx_stage, rx_stage, static_cast<std::uint16_t>(clock));
    }
    if (dma_status != HAL_OK)
    {
        deselect_cs();
        done_callback_ = nullptr;
        state_ = State::Idle;
        // HAL_BUSY 是外设被别的路径占着(例如并发的 abort),调用方退避重试即可;
        // 合成 PlatformError 会让「重试就好」和「硬件坏了」混成一个错误码。
        return {dma_status == HAL_BUSY ? StatusCode::Busy : StatusCode::PlatformError,
                Source::Pal, static_cast<std::uint16_t>(dma_status)};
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
        const InterruptMask mask;
        if (state_ == State::Idle)
        {
            return core::Ok;
        }
        // 阻塞轮询与正在中止/收尾时不可并发 Abort
        if (state_ == State::Blocking || state_ == State::Aborting || state_ == State::Completing)
        {
            return {StatusCode::Busy, Source::Pal};
        }
        state_ = State::Aborting;
    }

    const HAL_StatusTypeDef abort_status = HAL_SPI_Abort(&handle_);
    // H7 的 DMA 流停止后不会自动回到 READY,需要重新初始化。
    HAL_StatusTypeDef dma_status = HAL_OK;
    if (handle_.hdmatx != nullptr)
    {
        dma_status = HAL_DMA_Init(handle_.hdmatx);
    }
    if (dma_status == HAL_OK && handle_.hdmarx != nullptr)
    {
        dma_status = HAL_DMA_Init(handle_.hdmarx);
    }
    deselect_cs();

    {
        // 不管 HAL 成没成,本地状态都得回 Idle,否则这条总线再也用不了
        const InterruptMask mask;
        done_callback_ = nullptr;
        state_ = State::Idle;
    }

    if (abort_status != HAL_OK)
    {
        return {StatusCode::PlatformError, Source::Pal, static_cast<std::uint16_t>(abort_status)};
    }
    if (dma_status != HAL_OK)
    {
        return {StatusCode::PlatformError, Source::Pal, static_cast<std::uint16_t>(dma_status)};
    }
    return core::Ok;
}

/**
 * @brief DMA 传输完成回调
 * @param status 本次传输的结果
 */
void STM32SPI::finish_dma(core::Status status) noexcept
{
    SPISegment segment{};
    std::size_t active_size = 0U;
    SPICompletion done_callback{};
    {
        // 在关中断内原子从 Pending 切换到 Completing 并摘取上下文,防止错误中断与 DMA 中断嵌套双次收尾
        const InterruptMask mask;
        if (state_ != State::Pending)
        {
            return;
        }
        state_ = State::Completing;
        segment = active_segment_;
        active_size = active_size_;
        done_callback = done_callback_;
        done_callback_ = nullptr;
    }

    // 复制接收缓冲区数据到用户缓冲区
    if (status.is_ok() && segment.rx != nullptr && slot_ < MAX_INSTANCES)
    {
        const std::size_t copy = segment.rx_size < active_size ? segment.rx_size : active_size;
        cache_invalidate(dma_rx[slot_], active_size);
        std::memcpy(segment.rx, dma_rx[slot_], copy);
    }
    deselect_cs();

    {
        const InterruptMask mask;
        __DMB();
        state_ = State::Idle;
    }

    if (done_callback.is_valid())
    {
        done_callback(in_interrupt_context(), status);
    }
}

/**
 * @brief 根据句柄查找实例
 * @param handle SPI 句柄
 * @return STM32SPI* 实例指针,找不到返回 nullptr
 * @note 只保护查表,回调在临界区外执行
 */
STM32SPI *STM32SPI::find(SPI_HandleTypeDef *handle) noexcept
{
    const InterruptMask mask;
    for (auto *instance : registry)
    {
        if (instance != nullptr && &instance->handle_ == handle)
        {
            return instance;
        }
    }
    return nullptr;
}

void STM32SPI::dispatch_complete(SPI_HandleTypeDef *handle) noexcept
{
    STM32SPI *instance = find(handle);
    if (instance != nullptr)
    {
        instance->finish_dma(core::Ok);
    }
}

void STM32SPI::dispatch_error(SPI_HandleTypeDef *handle) noexcept
{
    STM32SPI *instance = find(handle);
    if (instance != nullptr)
    {
        instance->finish_dma({core::StatusCode::PlatformError, core::Source::Pal});
    }
}
}    // namespace unimux::pal::stm32

extern "C" void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef *hspi)    // NOLINT
{
    unimux::pal::stm32::STM32SPI::dispatch_complete(hspi);
}

extern "C" void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)    // NOLINT
{
    unimux::pal::stm32::STM32SPI::dispatch_complete(hspi);
}

extern "C" void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi)    // NOLINT
{
    unimux::pal::stm32::STM32SPI::dispatch_error(hspi);
}
