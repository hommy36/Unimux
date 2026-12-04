#include "STM32/Hal2/stm32_fdcan.hpp"
#include <algorithm>
#include <array>

#if USE_HAL_FDCAN_MODULE
namespace unimux::csp::stm32
{
bool Stm32Fdcan::start() noexcept
{
    if (!started_)
    {
        started_ = HAL_FDCAN_Start(&can_) == HAL_OK;
    }
    return started_;
}

core::Status Stm32Fdcan::send(const CanFrame &frame, core::Duration timeout) noexcept
{
    using enum core::StatusCode;
    constexpr auto source = core::Source::Csp;
    if (!frame.id.is_valid() || frame.size > sizeof(frame.data) || timeout < core::Duration::zero())
    {
        return {InvalidArgument, source};
    }
    if (!started_ || (timeout > core::Duration::zero() && (__get_IPSR() || __get_PRIMASK())))
    {
        return {NotReady, source};
    }

    const auto start = HAL_GetTick();
    while (HAL_FDCAN_GetTxFifoFreeLevel(&can_) == HAL_FDCAN_TX_FIFO_FREE_LEVEL_0)
    {
        if (std::chrono::milliseconds{HAL_GetTick() - start} >= timeout)
        {
            return {timeout == core::Duration::zero() ? Busy : Timeout, source};
        }
    }
    hal_fdcan_tx_header_t header{};
    header.b.identifier = frame.id.value;
    header.b.identifier_type = frame.id.is_extended ? HAL_FDCAN_ID_EXTENDED : HAL_FDCAN_ID_STANDARD;
    header.b.data_length = static_cast<hal_fdcan_data_length_code_t>(frame.size);
    header.b.frame_type = HAL_FDCAN_FRAME_DATA;
    header.b.frame_format = HAL_FDCAN_HEADER_FRAME_FORMAT_CAN;
    const hal_status_t status = HAL_FDCAN_ReqTransmitMsgFromFIFOQ(&can_, &header, frame.data);
    // detail 记录 HAL 返回码:HAL_ERROR / HAL_BUSY / HAL_TIMEOUT。
    return status == HAL_OK
               ? core::Ok
               : core::Status{PlatformError, source, static_cast<std::uint8_t>(status)};
}

bool Stm32Fdcan::receive(CanFrame &frame) noexcept
{
    if (!started_)
    {
        return false;
    }

    for (const auto fifo : {HAL_FDCAN_RX_FIFO_0, HAL_FDCAN_RX_FIFO_1})
    {
        std::uint32_t pending{};
        HAL_FDCAN_GetRxFifoFillLevel(&can_, fifo, &pending);
        while (pending-- > 0)
        {
            hal_fdcan_rx_header_t header{};
            std::array<std::uint8_t, 64> payload{};
            if (HAL_FDCAN_GetReceivedMessage(&can_, fifo, &header, payload.data()) != HAL_OK)
            {
                break;
            }
            if (header.b.frame_type == HAL_FDCAN_FRAME_DATA &&
                header.b.frame_format == HAL_FDCAN_HEADER_FRAME_FORMAT_CAN &&
                header.b.data_length <= sizeof(frame.data))
            {
                frame.id = {header.b.identifier, header.b.identifier_type == HAL_FDCAN_ID_EXTENDED};
                frame.size = static_cast<std::uint8_t>(header.b.data_length);
                std::copy_n(payload.begin(), frame.size, frame.data);
                return true;
            }
        }
    }
    return false;
}

bool Stm32Fdcan::is_bus_ok() const noexcept
{
    hal_fdcan_protocol_status_t status{};
    return started_ && HAL_FDCAN_GetProtocolStatus(&can_, &status) == HAL_OK &&
           status.bus_off == HAL_FDCAN_BUS_OFF_FLAG_RESET &&
           status.error_status == HAL_FDCAN_ERROR_ACTIVE;
}
}    // namespace unimux::csp::stm32
#endif
