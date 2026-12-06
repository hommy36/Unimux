/**
================================================================================

          ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
          ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
          ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
          ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
          ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
           ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
last update: 2026-12-03
================================================================================
 * @brief 提供 STM32 HAL1 I2C 主机的具体实现。
 * @note 阻塞接口走 HAL 轮询,异步接口走 DMA;同一总线上的并发由内部状态机串行化。
================================================================================
 */
#include "unimux/pal/platform/stm32/hal1/stm32_i2c.hpp"
#include "unimux/pal/platform/stm32/stm32_interrupt.hpp"
#include "unimux/core/time.hpp"
#include "unimux/core/status.hpp"
#include <cstdint>
#include <cstring>

namespace unimux::pal::stm32
{
namespace
{
// HAL 的 Size 参数是 uint16_t，超过就分批传输。
constexpr std::size_t MAX_HAL_SIZE = 0xFFFFU;

// 最大实例数
constexpr std::size_t MAX_INSTANCES = 4U;

// H7 的缓存行是 32 字节。
constexpr std::size_t CACHE_LINE = 32U;

// DMA 暂存缓冲，有 D-Cache 的系列由链接脚本放进 .dma_buffer 段，并按缓存行对齐。
#if defined(UNIMUX_DMA_BUFFER_SECTION)
alignas(CACHE_LINE) std::uint8_t dma_tx[MAX_INSTANCES][STM32I2C::DMA_STAGE_SIZE] UNIMUX_DMA_BUFFER_SECTION;
alignas(CACHE_LINE) std::uint8_t dma_rx[MAX_INSTANCES][STM32I2C::DMA_STAGE_SIZE] UNIMUX_DMA_BUFFER_SECTION;
#else
alignas(CACHE_LINE) std::uint8_t dma_tx[MAX_INSTANCES][STM32I2C::DMA_STAGE_SIZE];
alignas(CACHE_LINE) std::uint8_t dma_rx[MAX_INSTANCES][STM32I2C::DMA_STAGE_SIZE];
#endif

// 实例注册表
STM32I2C *registry[MAX_INSTANCES]{};

/**
 * @brief 计算缓存行对齐后的大小
 * @param size 原始大小
 * @return std::size_t 缓存行对齐后的大小
 */
std::size_t cache_length(std::size_t size) noexcept
{
    return (size + CACHE_LINE - 1U) & ~(CACHE_LINE - 1U);
}

/**
 * @brief 清除缓存行
 * @param address 缓存行地址
 * @param size 缓存行大小
 */
void cache_clean(const void *address, std::size_t size) noexcept
{
#if defined(UNIMUX_DMA_BUFFER_SECTION)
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
 * @brief 使缓存行无效
 * @param address 缓存行地址
 * @param size 缓存行大小
 */
void cache_invalidate(const void *address, std::size_t size) noexcept
{
#if defined(UNIMUX_DMA_BUFFER_SECTION)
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
 * @brief 把 HAL 的失败原因折成 core::Status
 * @param handle HAL 句柄,用于取 ErrorCode
 * @param status HAL 返回码
 * @return core::Status 状态
 */
core::Status error_from_hal(const I2C_HandleTypeDef &handle, HAL_StatusTypeDef status) noexcept
{
    using core::Source;
    using core::StatusCode;

    if (status == HAL_BUSY)
    {
        return {StatusCode::Busy, Source::Pal, static_cast<std::uint16_t>(status)};
    }
    if (status == HAL_TIMEOUT)
    {
        return {StatusCode::Timeout, Source::Pal, static_cast<std::uint16_t>(status)};
    }
    // 从机 NACK 属于设备无应答,和总线电气故障分开报。
    if ((handle.ErrorCode & HAL_I2C_ERROR_AF) != 0U)
    {
        return {StatusCode::NotReady, Source::Pal,
                static_cast<std::uint16_t>(handle.ErrorCode & 0xFFU)};
    }
    return {StatusCode::PlatformError, Source::Pal,
            static_cast<std::uint16_t>(handle.ErrorCode & 0xFFU)};
}
}    // namespace

/**
 * @brief 构造函数，注册实例
 * @param handle I2C 句柄
 */
STM32I2C::STM32I2C(I2C_HandleTypeDef &handle) noexcept
    : handle_{handle}
{
    const InterruptMask mask;
    // 同一个 HAL 句柄只能包装一次:第二个实例拿不到槽位,完成回调也只会派给先注册的那个,
    // 两个对象抢同一个外设只会互相踩状态。slot_ 保持无效,所有接口明确失败(见 check_request)。
    if (find(&handle_) != nullptr)
    {
        return;
    }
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

/**
 * @brief 析构函数，注销实例
 */
STM32I2C::~STM32I2C() noexcept
{
    // 先关中断再析构
    if (handle_.Instance != nullptr &&
        (state_ != State::Idle || handle_.State != HAL_I2C_STATE_READY))
    {
        (void)HAL_I2C_DeInit(&handle_);
    }

    const InterruptMask mask;
    if (slot_ < MAX_INSTANCES)
    {
        registry[slot_] = nullptr;
    }
}

/**
 * @brief 校验参数是否符合要求
 * @note 只校验参数,不校验调用上下文——阻塞接口自己检查上下文,
 *       这样 submit() 才能在中断里使用。
 * @param address 右对齐 7 位地址
 * @return core::Status Ok 表示可以继续
 */
core::Status STM32I2C::check_request(std::uint8_t address) const noexcept
{
    using core::Source;
    using core::StatusCode;

    // 句柄被别的实例先注册走(或注册表已满)时本对象没有槽位:不能让它再驱动同一个外设
    if (slot_ >= MAX_INSTANCES)
    {
        return {StatusCode::NotInitialized, Source::Pal};
    }
    if (handle_.Instance == nullptr || address > 0x7FU)
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }
    return core::Ok;
}

/**
 * @brief 检查是否可以开始传输
 * @return true 可以开始 
 * @return false 不能开始
 */
bool STM32I2C::can_start() const noexcept
{
    return state_ == State::Idle && handle_.State == HAL_I2C_STATE_READY;
}

/**
 * @brief 抢占空闲状态
 * @param target 抢占成功后置成的状态
 * @return true 抢占成功 
 * @return false 抢占失败
 */
bool STM32I2C::claim(State target) noexcept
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
 * @brief 释放总线占用,置回空闲
 */
void STM32I2C::release_idle() noexcept
{
    const InterruptMask mask;
    // 只释放自己抢下的 Blocking;被 recover() 接管(Recovering)时不能覆盖
    if (state_ == State::Blocking)
    {
        state_ = State::Idle;
    }
}

/**
 * @brief 主机发送
 * @note 超过65535时，会分块发送
 * @param address 右对齐 7 位地址
 * @param data 数据指针
 * @param size 数据长度
 * @param timeout 超时时间 为 0 时表示只尝试一次，不等待
 * @return core::Status 状态
 */
core::Status STM32I2C::write(std::uint8_t address, const std::uint8_t *data,
                             std::size_t size, core::Duration timeout) noexcept
{
    using core::Source;
    using core::StatusCode;

    if (data == nullptr || size == 0U)
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }
    const auto check_status = check_request(address);
    if (!check_status)
    {
        return check_status;
    }
    // 阻塞传输靠 HAL 内部的 HAL_GetTick() 计时;中断里 tick 可能冻结,超时永不退出。
    if (is_blocking_forbidden_context())
    {
        return {StatusCode::InvalidContext, Source::Pal};
    }
    if (!can_start() || !claim(State::Blocking))    // 总线忙,或已被抢占
    {
        return {StatusCode::Busy, Source::Pal};
    }

    // 转换为 HAL 地址格式
    const std::uint16_t hal_address = static_cast<std::uint16_t>(address) << 1U;
    std::size_t offset = 0U;
    const std::uint32_t timeout_ms = core::to_ms(timeout);
    core::Status result = core::Ok;
    while (offset < size)    // 循环发送所有数据，超过最大发送大小时分块发送
    {
        const std::size_t remaining = size - offset;    // 剩余字节数
        // 计算本次发送的字节数
        const std::uint16_t chunk = remaining > MAX_HAL_SIZE
                                        ? static_cast<std::uint16_t>(MAX_HAL_SIZE)
                                        : static_cast<std::uint16_t>(remaining);
        const auto status = HAL_I2C_Master_Transmit(&handle_, hal_address,
                                                    const_cast<std::uint8_t *>(data + offset),
                                                    chunk, timeout_ms);
        if (status != HAL_OK)
        {
            result = error_from_hal(handle_, status);
            break;
        }
        offset += chunk;
    }

    release_idle();
    return result;
}

/**
 * @brief 主机接收
 * @note 超过65535时，会分块接收
 * @param address 右对齐 7 位地址
 * @param data 数据指针
 * @param size 数据长度
 * @param timeout 超时时间 为 0 时表示只尝试一次，不等待
 * @return core::Status 状态
 */
core::Status STM32I2C::read(std::uint8_t address, std::uint8_t *data,
                            std::size_t size, core::Duration timeout) noexcept
{
    using core::Source;
    using core::StatusCode;

    if (data == nullptr || size == 0U)
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }
    const auto check_status = check_request(address);
    if (!check_status)
    {
        return check_status;
    }
    // 阻塞传输靠 HAL 内部的 HAL_GetTick() 计时;中断里 tick 可能冻结,超时永不退出。
    if (is_blocking_forbidden_context())
    {
        return {StatusCode::InvalidContext, Source::Pal};
    }
    if (!can_start() || !claim(State::Blocking))    // 总线忙,或已被抢占
    {
        return {StatusCode::Busy, Source::Pal};
    }

    // 转换为 HAL 地址格式
    const std::uint16_t hal_address = static_cast<std::uint16_t>(address) << 1U;
    std::size_t offset = 0U;
    const std::uint32_t timeout_ms = core::to_ms(timeout);
    core::Status result = core::Ok;
    while (offset < size)    // 循环接收所有数据，超过最大接收大小时分块接收
    {
        const std::size_t remaining = size - offset;
        const std::uint16_t chunk = remaining > MAX_HAL_SIZE
                                        ? static_cast<std::uint16_t>(MAX_HAL_SIZE)
                                        : static_cast<std::uint16_t>(remaining);
        const auto status = HAL_I2C_Master_Receive(&handle_, hal_address,
                                                   data + offset, chunk, timeout_ms);
        if (status != HAL_OK)
        {
            result = error_from_hal(handle_, status);
            break;
        }
        offset += chunk;
    }

    release_idle();
    return result;
}

/**
 * @brief 主机发送接收
 * @param address 右对齐 7 位地址
 * @param tx 数据指针
 * @param tx_size 数据长度
 * @param rx 数据指针
 * @param rx_size 数据长度
 * @param timeout 超时时间 为 0 时表示只尝试一次，不等待
 * @return core::Status 状态
 */
core::Status STM32I2C::write_read(std::uint8_t address, const std::uint8_t *tx,
                                  std::size_t tx_size, std::uint8_t *rx,
                                  std::size_t rx_size, core::Duration timeout) noexcept
{
    using core::Source;
    using core::StatusCode;

    if (rx == nullptr || rx_size == 0U || rx_size > MAX_HAL_SIZE)
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }
    if (tx_size != 0U && (tx == nullptr || tx_size > 2U))    // 子地址只能是 1 或 2 字节
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }
    const auto check_status = check_request(address);
    if (!check_status)
    {
        return check_status;
    }
    // 阻塞传输靠 HAL 内部的 HAL_GetTick() 计时;中断里 tick 可能冻结,超时永不退出。
    if (is_blocking_forbidden_context())
    {
        return {StatusCode::InvalidContext, Source::Pal};
    }
    if (!can_start() || !claim(State::Blocking))    // 总线忙,或已被抢占
    {
        return {StatusCode::Busy, Source::Pal};
    }

    // 转换为 HAL 地址格式
    const std::uint16_t hal_address = static_cast<std::uint16_t>(address) << 1U;
    const std::uint32_t timeout_ms = core::to_ms(timeout);

    core::Status result = core::Ok;
    if (tx_size == 0U)
    {
        const auto status = HAL_I2C_Master_Receive(&handle_, hal_address, rx,
                                                   static_cast<std::uint16_t>(rx_size), timeout_ms);
        if (status != HAL_OK)
        {
            result = error_from_hal(handle_, status);
        }
    }
    else
    {
        // HAL 的阻塞组合事务只支持 1 或 2 字节子地址，但足够覆盖寄存器和 EEPROM。
        const std::uint16_t mem_address = tx_size == 1U ? static_cast<std::uint16_t>(tx[0])
                                                        : static_cast<std::uint16_t>((static_cast<std::uint16_t>(tx[0]) << 8U) |
                                                                                     static_cast<std::uint16_t>(tx[1]));
        const std::uint16_t mem_size = tx_size == 1U ? I2C_MEMADD_SIZE_8BIT : I2C_MEMADD_SIZE_16BIT;
        const auto status = HAL_I2C_Mem_Read(&handle_, hal_address,
                                             mem_address, mem_size, rx,
                                             static_cast<std::uint16_t>(rx_size), timeout_ms);
        if (status != HAL_OK)
        {
            result = error_from_hal(handle_, status);
        }
    }

    release_idle();
    return result;
}

/**
 * @brief 主机恢复
 * @note 仅覆盖 BERR/ARLO/OVR/NACK 这类可由 DeInit+Init 清掉的错误。
 * @return core::Status 状态
 */
core::Status STM32I2C::recover() noexcept
{
    using core::Source;
    using core::StatusCode;

    if (is_blocking_forbidden_context())
    {
        return {StatusCode::InvalidContext, Source::Pal};
    }
    if (handle_.Instance == nullptr)
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }

    // 置成 Recovering 后 can_start() 与 claim() 都会失败
    // 阻塞接口和 submit() 插不进来，state_ 也不会被别的路径改写
    bool was_busy = false;
    {
        const InterruptMask mask;
        if (state_ == State::Recovering)
        {
            return {StatusCode::Busy, Source::Pal};    // 已有一条恢复在跑
        }
        was_busy = state_ != State::Idle;
        state_ = State::Recovering;
    }

    // 在途 DMA 先打断。
    if (was_busy)
    {
        (void)HAL_I2C_Master_Abort_IT(&handle_, address_);
    }

    core::Status result = core::Ok;
    auto status = HAL_I2C_DeInit(&handle_);    // 解除初始化
    if (status != HAL_OK)
    {
        result = error_from_hal(handle_, status);
    }
    else
    {
        status = HAL_I2C_Init(&handle_);    // 重新初始化
        if (status != HAL_OK)
        {
            result = error_from_hal(handle_, status);
        }
    }

    // 无论成功与否都要放开,否则总线永久停在 Recovering。
    {
        const InterruptMask mask;
        active_ = I2CRequest{};
        done_callback_ = nullptr;
        state_ = State::Idle;
    }
    return result;
}

/**
 * @brief 提交请求
 * @note 提交只允许在任务上下文，回调里应改用信号量通知任务。
 * @param request 请求
 * @param done 完成回调
 * @return core::Status 状态
 */
core::Status STM32I2C::submit(const I2CRequest &request, I2CCompletion callback) noexcept
{
    using core::Source;
    using core::StatusCode;

    // 句柄被别的实例先注册走(或注册表已满)时本对象没有槽位:与阻塞接口一致报未初始化
    if (slot_ >= MAX_INSTANCES)
    {
        return {StatusCode::NotInitialized, Source::Pal};
    }
    if (handle_.Instance == nullptr || request.address > 0x7FU)
    {
        return {StatusCode::InvalidArgument, Source::Pal};
    }
    // 允许在中断里提交:这条路径只有寄存器写入与 HAL_I2C_Master_*_DMA
    // (HAL 内部判忙即返回,不自旋),没有 tick 等待。
    // 也允许在完成回调里再提交——finish() 在 fire 用户回调之前已经把 state_ 归 Idle。
    // 总线忙由 can_start()/claim() 返回 Busy 兜底。

    // 检查是否为纯写操作
    const bool is_write = request.rx == nullptr || request.rx_size == 0U;
    std::uint16_t mem_address = 0U;
    std::uint16_t mem_size = 0U;

    if (is_write)    // 纯写但数据为空则直接返回
    {
        if (request.tx == nullptr || request.tx_size == 0U ||
            request.tx_size > DMA_STAGE_SIZE || handle_.hdmatx == nullptr)
        {
            return {StatusCode::InvalidArgument, Source::Pal};
        }
    }
    else
    {
        if (request.rx_size > DMA_STAGE_SIZE || handle_.hdmarx == nullptr)
        {
            return {StatusCode::InvalidArgument, Source::Pal};
        }
        if (request.tx_size != 0U)
        {
            if (request.tx == nullptr || request.tx_size > 2U)
            {
                return {StatusCode::InvalidArgument, Source::Pal};
            }
            mem_address = request.tx_size == 1U
                              ? static_cast<std::uint16_t>(request.tx[0])
                              : static_cast<std::uint16_t>(
                                    (static_cast<std::uint16_t>(request.tx[0]) << 8U) |
                                    static_cast<std::uint16_t>(request.tx[1]));
            mem_size = request.tx_size == 1U ? I2C_MEMADD_SIZE_8BIT : I2C_MEMADD_SIZE_16BIT;
        }
    }

    // 从抢占成功到启动 DMA 必须整段关中断:否则 abort() 可能在这个窗口
    // 把状态改成 Aborting,而 DMA 已经启动,完成回调会按中止处理,调用方收不到通知。
    // 掩码因此提到 claim() 之前:claim() 内部自己取的那个掩码只保护状态本身,
    // 它释放之后到下面这个掩码生效之间仍然留着一个窗口。
    const InterruptMask mask;
    if (!claim(State::Pending))    // 抢占异步 DMA 占用状态
    {
        return {StatusCode::Busy, Source::Pal};
    }

    std::uint8_t *tx_stage = dma_tx[slot_];
    std::uint8_t *rx_stage = dma_rx[slot_];

    if (is_write)    // 纯写操作
    {
        std::memcpy(tx_stage, request.tx, request.tx_size);
        cache_clean(tx_stage, request.tx_size);
    }
    else
    {
        // 接收前失效缓存
        cache_invalidate(rx_stage, request.rx_size);
    }

    active_ = request;
    done_callback_ = callback;
    address_ = static_cast<std::uint16_t>(request.address) << 1U;

    auto status = HAL_ERROR;
    if (is_write)    // 纯写操作
    {
        status = HAL_I2C_Master_Transmit_DMA(&handle_, address_, tx_stage,
                                             static_cast<std::uint16_t>(request.tx_size));
    }
    else if (request.tx_size == 0U)
    {
        status = HAL_I2C_Master_Receive_DMA(&handle_, address_, rx_stage,
                                            static_cast<std::uint16_t>(request.rx_size));
    }
    else
    {
        status = HAL_I2C_Mem_Read_DMA(&handle_, address_, mem_address, mem_size, rx_stage,
                                      static_cast<std::uint16_t>(request.rx_size));
    }

    if (status != HAL_OK)
    {
        done_callback_ = nullptr;
        state_ = State::Idle;
        return error_from_hal(handle_, status);
    }
    return core::Ok;
}

/**
 * @brief 中止传输
 * @return core::Status 状态
 */
core::Status STM32I2C::abort() noexcept
{
    using core::Source;
    using core::StatusCode;

    if (is_blocking_forbidden_context())
    {
        return {StatusCode::InvalidContext, Source::Pal};
    }

    const InterruptMask mask;
    if (state_ == State::Blocking)
    {
        // 阻塞轮询没法安全中止,等它自己超时
        return {StatusCode::Busy, Source::Pal};
    }
    if (state_ == State::Idle || state_ == State::Aborting || state_ == State::Recovering)
    {
        return core::Ok;
    }
    state_ = State::Aborting;

    // 中止传输
    auto status = HAL_I2C_Master_Abort_IT(&handle_, address_);
    if (status != HAL_OK)
    {
        const InterruptMask mask;
        if (state_ == State::Aborting)
        {
            state_ = State::Pending;
        }
        return error_from_hal(handle_, status);
    }
    return core::Ok;
}

/**
 * @brief 主机是否繁忙
 * @return true 是否繁忙
 */
[[nodiscard]] bool STM32I2C::is_busy() const noexcept
{
    const InterruptMask mask;
    return state_ != State::Idle;
}

/**
 * @brief 根据句柄查找实例
 * @param handle I2C 处柄
 * @return STM32I2C* 实例指针
 */
[[nodiscard]] STM32I2C *STM32I2C::find(I2C_HandleTypeDef *handle) noexcept
{
    // 只保护查表,与析构的注销互斥,回调在临界区外执行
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

/**
 * @brief 完成传输,拷回接收数据、释放状态、按需回调
 * @param status 状态
 */
void STM32I2C::finish(core::Status status) noexcept
{
    State state = State::Idle;
    {
        const InterruptMask mask;
        state = state_;
    }
    // 只有异步 DMA(Pending)和正在中止(Aborting)才归回调收尾
    // 阻塞轮询(Blocking)与恢复流程(Recovering)由各自路径自己结束
    if (state != State::Pending && state != State::Aborting)
    {
        return;
    }

    const I2CRequest request = active_;
    if (status && request.rx != nullptr && request.rx_size > 0U && slot_ < MAX_INSTANCES)
    {
        cache_invalidate(dma_rx[slot_], request.rx_size);
        std::memcpy(request.rx, dma_rx[slot_], request.rx_size);
    }

    I2CCompletion done_callback{};
    {
        const InterruptMask mask;
        done_callback = done_callback_;
        done_callback_ = nullptr;
        __DMB();
        state_ = State::Idle;
    }

    // 中止流程不通知调用方,与 SPIPort::abort 一致。
    if (state != State::Aborting && done_callback.is_valid())
    {
        done_callback(in_interrupt_context(), status);
    }
}

/**
 * @brief 处理发送完成回调
 * @param handle I2C 句柄
 */
void STM32I2C::dispatch_tx_complete(I2C_HandleTypeDef *handle) noexcept
{
    STM32I2C *instance = find(handle);
    if (instance != nullptr)
    {
        instance->finish(core::Ok);
    }
}

/**
 * @brief 处理接收完成回调
 * @param handle I2C 句柄
 */
void STM32I2C::dispatch_rx_complete(I2C_HandleTypeDef *handle) noexcept
{
    STM32I2C *instance = find(handle);
    if (instance != nullptr)
    {
        instance->finish(core::Ok);
    }
}

/**
 * @brief 处理内存接收完成回调
 * @param handle I2C 句柄
 */
void STM32I2C::dispatch_mem_rx_complete(I2C_HandleTypeDef *handle) noexcept
{
    STM32I2C *instance = find(handle);
    if (instance != nullptr)
    {
        instance->finish(core::Ok);
    }
}

/**
 * @brief 处理错误回调
 * @param handle I2C 句柄
 */
void STM32I2C::dispatch_error(I2C_HandleTypeDef *handle) noexcept
{
    STM32I2C *instance = find(handle);
    if (instance != nullptr)
    {
        instance->finish(error_from_hal(*handle, HAL_ERROR));
    }
}

/**
 * @brief 处理中止回调
 * @param handle I2C 句柄
 */
void STM32I2C::dispatch_abort(I2C_HandleTypeDef *handle) noexcept
{
    STM32I2C *instance = find(handle);
    if (instance != nullptr)
    {
        instance->finish({core::StatusCode::NotReady, core::Source::Pal});
    }
}
}    // namespace unimux::pal::stm32

extern "C" void HAL_I2C_MasterTxCpltCallback(I2C_HandleTypeDef *hi2c)    // NOLINT
{
    unimux::pal::stm32::STM32I2C::dispatch_tx_complete(hi2c);
}

extern "C" void HAL_I2C_MasterRxCpltCallback(I2C_HandleTypeDef *hi2c)    // NOLINT
{
    unimux::pal::stm32::STM32I2C::dispatch_rx_complete(hi2c);
}

extern "C" void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c)    // NOLINT
{
    unimux::pal::stm32::STM32I2C::dispatch_mem_rx_complete(hi2c);
}

extern "C" void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)    // NOLINT
{
    unimux::pal::stm32::STM32I2C::dispatch_error(hi2c);
}

extern "C" void HAL_I2C_AbortCpltCallback(I2C_HandleTypeDef *hi2c)    // NOLINT
{
    unimux::pal::stm32::STM32I2C::dispatch_abort(hi2c);
}
