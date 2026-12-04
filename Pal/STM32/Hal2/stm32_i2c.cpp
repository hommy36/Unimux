#include "STM32/Hal2/stm32_i2c.hpp"
#include "STM32/stm32_interrupt.hpp"
#include <algorithm>
#include <array>

#if USE_HAL_I2C_MODULE
namespace unimux::pal::stm32
{
bool Stm32I2c::write(std::uint8_t address, const std::uint8_t *data, std::size_t size,
                     std::uint32_t timeout_ms) noexcept
{
    return address < 128 && data && size && !__get_IPSR() && !__get_PRIMASK() &&
           HAL_I2C_MASTER_Transmit(&bus_, address << 1U, data, size, timeout_ms) == HAL_OK;
}
bool Stm32I2c::read(std::uint8_t address, std::uint8_t *data, std::size_t size,
                    std::uint32_t timeout_ms) noexcept
{
    return address < 128 && data && size && !__get_IPSR() && !__get_PRIMASK() &&
           HAL_I2C_MASTER_Receive(&bus_, address << 1U, data, size, timeout_ms) == HAL_OK;
}
bool Stm32I2c::write_read(std::uint8_t address, const std::uint8_t *tx, std::size_t tx_size,
                          std::uint8_t *rx, std::size_t rx_size, std::uint32_t timeout_ms) noexcept
{
    if (!tx_size)
    {
        return read(address, rx, rx_size, timeout_ms);
    }
    if (!rx_size)
    {
        return write(address, tx, tx_size, timeout_ms);
    }
    if (address >= 128 || !tx || !rx || tx_size > 2U || __get_IPSR() || __get_PRIMASK())
    {
        return false;
    }
    const auto reg = tx_size == 1 ? tx[0] : (static_cast<unsigned>(tx[0]) << 8U) | tx[1];
    return HAL_I2C_MASTER_MemRead(&bus_, address << 1U, reg,
                                  tx_size == 1 ? HAL_I2C_MEM_ADDR_8BIT : HAL_I2C_MEM_ADDR_16BIT, rx,
                                  rx_size, timeout_ms) == HAL_OK;
}
bool Stm32I2c::recover() noexcept
{
    return !__get_IPSR() && !__get_PRIMASK() && reinitialize_ && reinitialize_(bus_);
}

#if USE_HAL_I2C_DMA
namespace
{
struct Pending
{
    hal_i2c_handle_t *bus{};
    const Stm32I2c *owner{};
    I2cRequest request{};
    I2cCompletion done{};
    bool aborting{};
    std::array<std::uint8_t, Stm32I2c::DMA_STAGE_SIZE> tx{}, rx{};
};
std::array<Pending, 3> transfers{};
Pending *find(const hal_i2c_handle_t *bus) noexcept
{
    for (auto &transfer : transfers)
    {
        if (transfer.bus == bus)
        {
            return &transfer;
        }
    }
    return nullptr;
}
}    // namespace

Stm32I2c::~Stm32I2c()
{
    // Keep the static DMA stage alive until HAL completes an asynchronous abort.
    (void)abort();
    const InterruptMask lock;
    if (auto *active = find(&bus_); active && active->owner == this)
    {
        active->done = nullptr;
        active->request.rx = nullptr;
        active->owner = nullptr;
    }
}

bool Stm32I2c::is_busy() const noexcept
{
    const InterruptMask lock;
    return find(&bus_) != nullptr;
}

bool Stm32I2c::submit(const I2cRequest &request, I2cCompletion done) noexcept
{
    if (request.address >= 128 || (!request.tx_size && !request.rx_size) ||
        (request.tx_size && !request.tx) || (request.rx_size && !request.rx) ||
        request.tx_size > transfers.front().tx.size() ||
        request.rx_size > transfers.front().rx.size() || (request.rx_size && request.tx_size > 2U))
    {
        return false;
    }
    const InterruptMask lock;
    if (find(&bus_) || HAL_I2C_GetState(&bus_) != HAL_I2C_STATE_IDLE ||
        (request.rx_size ? !bus_.hdma_rx : !bus_.hdma_tx))
    {
        return false;
    }
    auto entry =
        std::find_if(transfers.begin(), transfers.end(), [](const Pending &p)
                     { return !p.bus; });
    if (entry == transfers.end())
    {
        return false;
    }
#if USE_HAL_I2C_REGISTER_CALLBACKS
    auto complete = [](hal_i2c_handle_t *handle)
    { finish(handle, true); };
    auto error = [](hal_i2c_handle_t *handle)
    { finish(handle, false); };
    if (HAL_I2C_MASTER_RegisterTxCpltCallback(&bus_, complete) != HAL_OK ||
        HAL_I2C_MASTER_RegisterRxCpltCallback(&bus_, complete) != HAL_OK ||
        HAL_I2C_MASTER_RegisterMemRxCpltCallback(&bus_, complete) != HAL_OK ||
        HAL_I2C_RegisterErrorCallback(&bus_, error) != HAL_OK ||
        HAL_I2C_RegisterAbortCpltCallback(&bus_, error) != HAL_OK)
    {
        return false;
    }
#endif
    entry->bus = &bus_;
    entry->owner = this;
    entry->request = request;
    entry->done = done;
    entry->aborting = false;

    const auto address = request.address << 1U;
    hal_status_t status;
    if (request.tx_size == 0)
    {
        status = HAL_I2C_MASTER_Receive_DMA(&bus_, address, entry->rx.data(), request.rx_size);
    }
    else if (request.rx_size == 0)
    {
        std::copy_n(request.tx, request.tx_size, entry->tx.begin());
        status = HAL_I2C_MASTER_Transmit_DMA(&bus_, address, entry->tx.data(), request.tx_size);
    }
    else
    {
        const auto reg =
            request.tx_size == 1 ? request.tx[0] : (request.tx[0] << 8U) | request.tx[1];
        status = HAL_I2C_MASTER_MemRead_DMA(&bus_, address, reg,
                                            request.tx_size == 1 ? HAL_I2C_MEM_ADDR_8BIT
                                                                 : HAL_I2C_MEM_ADDR_16BIT,
                                            entry->rx.data(), request.rx_size);
    }
    if (status != HAL_OK)
    {
        entry->bus = nullptr;
    }
    return status == HAL_OK;
}

bool Stm32I2c::abort() noexcept
{
    if (__get_IPSR() || __get_PRIMASK())
    {
        return false;
    }
    const InterruptMask lock;
    auto *active = find(&bus_);
    if (!active || active->owner != this || active->aborting)
    {
        return true;
    }
    active->aborting = true;
    if (HAL_I2C_MASTER_Abort_IT(&bus_, active->request.address << 1U) == HAL_OK)
    {
        return true;
    }
    active->aborting = false;
    return false;
}

void Stm32I2c::finish(hal_i2c_handle_t *bus, bool ok) noexcept
{
    I2cCompletion done{};
    {
        const InterruptMask lock;
        auto *entry = find(bus);
        if (!entry)
        {
            return;
        }
        if (!entry->aborting)
        {
            if (ok && entry->request.rx)
            {
                std::copy_n(entry->rx.begin(), entry->request.rx_size, entry->request.rx);
            }
            done = entry->done;
        }
        entry->bus = nullptr;
    }
    if (done.is_valid())
    {
        done(ok);
    }
}
#endif
}    // namespace unimux::pal::stm32

#if USE_HAL_I2C_DMA && !USE_HAL_I2C_REGISTER_CALLBACKS
extern "C" void HAL_I2C_MASTER_TxCpltCallback(hal_i2c_handle_t *bus)
{
    unimux::pal::stm32::Stm32I2c::finish(bus, true);
}
extern "C" void HAL_I2C_MASTER_RxCpltCallback(hal_i2c_handle_t *bus)
{
    unimux::pal::stm32::Stm32I2c::finish(bus, true);
}
extern "C" void HAL_I2C_MASTER_MemRxCpltCallback(hal_i2c_handle_t *bus)
{
    unimux::pal::stm32::Stm32I2c::finish(bus, true);
}
extern "C" void HAL_I2C_ErrorCallback(hal_i2c_handle_t *bus)
{
    unimux::pal::stm32::Stm32I2c::finish(bus, false);
}
extern "C" void HAL_I2C_AbortCpltCallback(hal_i2c_handle_t *bus)
{
    unimux::pal::stm32::Stm32I2c::finish(bus, false);
}
#endif
#endif
