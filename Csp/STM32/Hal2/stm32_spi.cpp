#include "STM32/Hal2/stm32_spi.hpp"
#include "STM32/stm32_interrupt.hpp"
#include <algorithm>
#include <array>
#include <limits>

#if USE_HAL_SPI_MODULE
namespace unimux::csp::stm32
{
bool Stm32Spi::transfer(const SpiRequest &request, std::uint32_t timeout_ms) noexcept
{
    if (!request.size)
    {
        return true;
    }
    bool level{};
    if ((!request.tx && !request.rx) || request.size > std::numeric_limits<std::uint16_t>::max() ||
        __get_IPSR() || __get_PRIMASK() ||
        (request.cs != NO_CS && !gpio_.read(request.cs, level)) ||
        HAL_SPI_GetState(&spi_) != HAL_SPI_STATE_IDLE ||
        HAL_SPI_GetDataWidth(&spi_) != HAL_SPI_DATA_WIDTH_8_BIT)
    {
        return false;
    }

    if (request.cs != NO_CS)
    {
        gpio_.write(request.cs, false);
    }
    const auto count = static_cast<std::uint32_t>(request.size);
    hal_status_t status;
    if (request.tx && request.rx)
    {
        status = HAL_SPI_TransmitReceive(&spi_, request.tx, request.rx, count, timeout_ms);
    }
    else if (request.tx)
    {
        status = HAL_SPI_Transmit(&spi_, request.tx, count, timeout_ms);
    }
    else
    {
        status = HAL_SPI_Receive(&spi_, request.rx, count, timeout_ms);
    }

    if (request.cs != NO_CS)
    {
        gpio_.write(request.cs, true);
    }
    return status == HAL_OK;
}

#if USE_HAL_SPI_DMA
namespace
{
// The DMA buffers outlive the wrapper even if the HAL reports an abort failure.
struct Transfer
{
    hal_spi_handle_t *handle{};
    Stm32Spi *owner{};
    csp::Gpio *gpio{};
    SpiRequest request{};
    SpiCompletion done{};
    std::array<std::uint8_t, Stm32Spi::DMA_STAGE_SIZE> tx{};
    std::array<std::uint8_t, Stm32Spi::DMA_STAGE_SIZE> rx{};
};
std::array<Transfer, 3> transfers{};
Transfer *find_transfer(const hal_spi_handle_t *handle)
{
    for (auto &transfer : transfers)
    {
        if (transfer.handle == handle)
        {
            return &transfer;
        }
    }
    return nullptr;
}
}    // namespace

Stm32Spi::~Stm32Spi()
{
    if (!abort())
    {
        const InterruptMask lock;
        if (auto *transfer = find_transfer(&spi_); transfer && transfer->owner == this)
        {
            transfer->owner = nullptr;
            transfer->gpio = nullptr;
            transfer->done = SpiCompletion{};
            transfer->request.rx = nullptr;
        }
    }
}

bool Stm32Spi::is_busy() const noexcept
{
    const InterruptMask lock;
    return find_transfer(&spi_) != nullptr;
}

bool Stm32Spi::submit(const SpiRequest &request, SpiCompletion done) noexcept
{
    bool level{};
    if (!request.size || (!request.tx && !request.rx) ||
        request.size > transfers.front().tx.size() ||
        (request.cs != NO_CS && !gpio_.read(request.cs, level)))
    {
        return false;
    }
    const InterruptMask lock;
    if (find_transfer(&spi_) || HAL_SPI_GetState(&spi_) != HAL_SPI_STATE_IDLE ||
        HAL_SPI_GetDataWidth(&spi_) != HAL_SPI_DATA_WIDTH_8_BIT ||
        HAL_SPI_GetDirection(&spi_) != HAL_SPI_DIRECTION_FULL_DUPLEX || !spi_.hdma_tx ||
        !spi_.hdma_rx)
    {
        return false;
    }
    auto slot = std::find_if(transfers.begin(), transfers.end(),
                             [](const Transfer &entry)
                             { return !entry.handle; });
    if (slot == transfers.end())
    {
        return false;
    }
#if USE_HAL_SPI_REGISTER_CALLBACKS
    if (HAL_SPI_RegisterTxRxCpltCallback(&spi_, [](hal_spi_handle_t *handle)
                                         { complete(handle, true); }) != HAL_OK ||
        HAL_SPI_RegisterErrorCallback(&spi_, [](hal_spi_handle_t *handle)
                                      { complete(handle, false); }) != HAL_OK)
    {
        return false;
    }
#endif
    slot->handle = &spi_;
    slot->owner = this;
    slot->gpio = &gpio_;
    slot->request = request;
    slot->context = context;
    slot->done = done;
    if (request.tx)
    {
        std::copy_n(request.tx, request.size, slot->tx.begin());
    }
    else
    {
        std::fill_n(slot->tx.begin(), request.size, 0xFFU);
    }
    if (request.cs != NO_CS)
    {
        gpio_.write(request.cs, false);
    }
    if (HAL_SPI_TransmitReceive_DMA(&spi_, slot->tx.data(), slot->rx.data(), request.size) ==
        HAL_OK)
    {
        return true;
    }
    slot->done = SpiCompletion{};
    complete(&spi_, false);
    return false;
}

void Stm32Spi::complete(hal_spi_handle_t *spi, bool ok) noexcept
{
    SpiCompletion callback{};
    {
        const InterruptMask lock;
        auto *slot = find_transfer(spi);
        if (!slot)
        {
            return;
        }
        if (slot->gpio && slot->request.cs != NO_CS)
        {
            slot->gpio->write(slot->request.cs, true);
        }
        if (ok && slot->request.rx)
        {
            std::copy_n(slot->rx.begin(), slot->request.size, slot->request.rx);
        }
        callback = slot->done;
        slot->owner = nullptr;
        slot->handle = nullptr;
    }
    if (callback.is_valid())
    {
        callback(ok);
    }
}

bool Stm32Spi::abort() noexcept
{
    if (__get_IPSR() || __get_PRIMASK())
    {
        return false;
    }
    {
        const InterruptMask lock;
        auto *slot = find_transfer(&spi_);
        if (!slot || slot->owner != this)
        {
            return true;
        }
        slot->done = nullptr;
        slot->request.rx = nullptr;
    }
    if (HAL_SPI_GetState(&spi_) != HAL_SPI_STATE_IDLE && HAL_SPI_Abort(&spi_) != HAL_OK)
    {
        return false;
    }
    complete(&spi_, false);
    return true;
}
#endif
}    // namespace unimux::csp::stm32

#if USE_HAL_SPI_DMA && !USE_HAL_SPI_REGISTER_CALLBACKS
extern "C" void HAL_SPI_TxRxCpltCallback(hal_spi_handle_t *spi)
{
    unimux::csp::stm32::Stm32Spi::complete(spi, true);
}
extern "C" void HAL_SPI_ErrorCallback(hal_spi_handle_t *spi)
{
    unimux::csp::stm32::Stm32Spi::complete(spi, false);
}
#endif
#endif
