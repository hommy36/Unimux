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
#include "Platform/STM32/Hal1/stm32_spi.hpp"
#include "Platform/STM32/stm32_interrupt.hpp"
#include "Platform/STM32/Hal1/stm32_pin_map.hpp"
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

/**
 * @brief 写入片选引脚状态
 * @param port 端口
 * @param pin 引脚
 * @param high 高电平
 * @note 该函数在中断上下文调用,请确保线程安全
*/
void cs_write(GPIO_TypeDef *port, std::uint16_t pin, bool high) noexcept
{
    if (port != nullptr)
    {
        HAL_GPIO_WritePin(port, pin, high ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }
}

/**
 * @brief 解码片选引脚
 * @param cs 物理引脚
 * @param port 端口
 * @param pin 引脚
 * @return true 成功
 * @note false 失败
*/
bool decode_cs(Pin cs, GPIO_TypeDef *&port, std::uint16_t &pin) noexcept
{
    if (cs == NO_CS)
    {
        port = nullptr;
        pin = 0U;
        return true;
    }
    port = detail::to_port(cs);
    pin = detail::to_pin_mask(cs);
    return port != nullptr;
}

/**
 * @brief 计算缓存对齐后的大小
 * @param size 原始大小
 * @return 缓存对齐后的大小
*/
std::size_t cache_length(std::size_t size) noexcept
{
    return (size + CACHE_LINE - 1U) & ~(CACHE_LINE - 1U);
}

/**
 * @brief 清除缓存
 * @param address 缓存地址
 * @param size 缓存大小
*/
void cache_clean(const void *address, std::size_t size) noexcept
{
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1)
    if ((SCB->CCR & SCB_CCR_DC_Msk) != 0U)
    {
        SCB_CleanDCache_by_Addr(reinterpret_cast<std::uint32_t *>(const_cast<void *>(address)),
                                static_cast<std::int32_t>(cache_length(size)));
    }
#else
    static_cast<void>(address);
    static_cast<void>(size);
#endif
}

/**
 * @brief 使缓存无效
 * @param address 缓存地址
 * @param size 缓存大小
*/
void cache_invalidate(const void *address, std::size_t size) noexcept
{
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1)
    if ((SCB->CCR & SCB_CCR_DC_Msk) != 0U)
    {
        SCB_InvalidateDCache_by_Addr(reinterpret_cast<std::uint32_t *>(const_cast<void *>(address)),
                                     static_cast<std::int32_t>(cache_length(size)));
    }
#else
    static_cast<void>(address);
    static_cast<void>(size);
#endif
}

/**
 * @brief 片选引脚守卫
 * @note 确保片选能正确选中/释放
*/
class ChipSelectGuard
{
public:
    ChipSelectGuard(GPIO_TypeDef *port, std::uint16_t pin) noexcept
        : port_{port}, pin_{pin}
    {
        cs_write(port_, pin_, false);
    }

    ~ChipSelectGuard()
    {
        cs_write(port_, pin_, true);
    }

    ChipSelectGuard(const ChipSelectGuard &) = delete;
    ChipSelectGuard &operator=(const ChipSelectGuard &) = delete;

private:
    GPIO_TypeDef *port_;
    std::uint16_t pin_;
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
    // 在途事务先停掉,否则片选停在低电平、外设卡在 BUSY
    if (handle_.Instance != nullptr && state_ != State::Idle)
    {
        (void)HAL_SPI_Abort(&handle_);
        cs_write(cs_port_, cs_pin_, true);
    }

    const InterruptMask mask;
    if (slot_ < MAX_INSTANCES)
    {
        registry[slot_] = nullptr;    // 释放实例注册表
    }
}

/**
 * @brief 检查是否初始化
 * @return true 已初始化
 * @note false 未初始化
*/
bool STM32SPI::is_ready() const noexcept
{
    return handle_.Instance != nullptr;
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

    GPIO_TypeDef *cs_port = nullptr;
    std::uint16_t cs_pin = 0U;
    if (!decode_cs(request.cs, cs_port, cs_pin))
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }
    if (!claim(State::Blocking))
    {
        return {StatusCode::Busy, Source::Pal};
    }

    // 抢占成功后再写共享成员,否则失败的调用会覆盖在途异步事务的片选
    cs_port_ = cs_port;
    cs_pin_ = cs_pin;
    const std::uint32_t timeout_ms = core::to_ms(timeout);
    const ChipSelectGuard chip_select{cs_port_, cs_pin_};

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
                release_idle();
                // 总线忙:按 Ports 契约返回 Busy,调用方可以退避重试。
                if (status == HAL_BUSY)
                {
                    return {StatusCode::Busy, Source::Pal, static_cast<std::uint16_t>(status)};
                }
                return {StatusCode::PlatformError, Source::Pal, static_cast<std::uint16_t>(status)};
            }
            offset += chunk;
        }
    }
    release_idle();    // 退出前记得释放状态！！！
    return core::Ok;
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
    const std::size_t clock = segment.tx_size > segment.rx_size ? segment.tx_size : segment.rx_size;
    if (clock == 0U || clock > DMA_STAGE_SIZE)
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }
    if (segment.tx == nullptr && segment.rx == nullptr)
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }
    if (slot_ >= MAX_INSTANCES || handle_.hdmatx == nullptr || handle_.hdmarx == nullptr)
    {
        return {StatusCode::Unsupported, Source::Pal};
    }
    // 提交只允许在任务上下文，回调里请改用信号量通知任务。
    if (is_blocking_forbidden_context())
    {
        return {StatusCode::InvalidContext, Source::Pal};
    }

    GPIO_TypeDef *cs_port = nullptr;
    std::uint16_t cs_pin = 0U;
    if (!decode_cs(request.cs, cs_port, cs_pin))
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }

    if (!claim(State::Pending))
    {
        return {StatusCode::Busy, Source::Pal};
    }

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

    {
        const InterruptMask mask;
        active_segment_ = segment;
        active_size_ = clock;
        done_callback_ = callback;
        cs_port_ = cs_port;
        cs_pin_ = cs_pin;
    }

    cs_write(cs_port_, cs_pin_, false);
    if (HAL_SPI_TransmitReceive_DMA(&handle_, tx_stage, rx_stage,
                                    static_cast<std::uint16_t>(clock)) != HAL_OK)
    {
        cs_write(cs_port_, cs_pin_, true);
        const InterruptMask mask;
        done_callback_ = SPICompletion{};
        state_ = State::Idle;
        return {StatusCode::PlatformError, Source::Pal};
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
        // 阻塞轮询没有可中止的 DMA，强行 Abort 会撕掉正在进行的传输
        if (state_ == State::Blocking)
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
    cs_write(cs_port_, cs_pin_, true);

    {
        // 不管 HAL 成没成,本地状态都得回 Idle,否则这条总线再也用不了
        const InterruptMask mask;
        done_callback_ = SPICompletion{};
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
    {    // 限制作用范围
        const InterruptMask mask;
        if (state_ != State::Pending)
        {
            return;
        }
    }

    // 复制接收缓冲区数据到用户缓冲区
    if (status.is_ok() && active_segment_.rx != nullptr && slot_ < MAX_INSTANCES)
    {
        const std::size_t copy = active_segment_.rx_size < active_size_
                                     ? active_segment_.rx_size
                                     : active_size_;
        cache_invalidate(dma_rx[slot_], active_size_);
        std::memcpy(active_segment_.rx, dma_rx[slot_], copy);
    }
    cs_write(cs_port_, cs_pin_, true);

    // 调用用户回调
    SPICompletion done_callback{};
    {
        const InterruptMask mask;
        done_callback = done_callback_;
        done_callback_ = SPICompletion{};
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

extern "C" void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)    // NOLINT
{
    unimux::pal::stm32::STM32SPI::dispatch_complete(hspi);
}

extern "C" void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi)    // NOLINT
{
    unimux::pal::stm32::STM32SPI::dispatch_error(hspi);
}
