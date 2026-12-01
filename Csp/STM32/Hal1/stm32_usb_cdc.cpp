#include "STM32/Hal1/stm32_usb_cdc.hpp"
#include "STM32/stm32_interrupt.hpp"
#include "STM32/Hal1/stm32_usb_cdc_hook.h"
#include <cstring>

namespace unimux::csp::stm32
{
namespace
{
constexpr std::size_t MAX_INSTANCES = 2U;

unimux::csp::stm32::Stm32UsbCdc *registry[MAX_INSTANCES]{};

// 发送缓冲的生命周期独立于 C++ 包装对象。销毁实例时，未完成的发送仍可使用该缓冲。
using unimux::csp::stm32::Stm32UsbCdc;
struct TxSlot
{
    USBD_HandleTypeDef *handle{nullptr};
    std::uint8_t bytes[Stm32UsbCdc::TX_CAPACITY]{};
};
alignas(32) TxSlot tx_slots[MAX_INSTANCES]{};

USBD_CDC_HandleTypeDef *cdc_state(const USBD_HandleTypeDef &handle) noexcept
{
    return static_cast<USBD_CDC_HandleTypeDef *>(handle.pClassData);
}

bool is_transmitting(const USBD_HandleTypeDef &handle) noexcept
{
    const auto *cdc = cdc_state(handle);
    return cdc != nullptr && cdc->TxState != 0U;
}
}    // namespace

Stm32UsbCdc::Stm32UsbCdc(USBD_HandleTypeDef &handle) noexcept
    : handle_{handle}
{
    const InterruptMask mask;
    if (find(&handle_) != nullptr)
    {
        return;
    }
    for (std::size_t index = 0U; index < MAX_INSTANCES; ++index)
    {
        const auto *previous = tx_slots[index].handle;
        if (registry[index] == nullptr &&
            (previous == nullptr || previous == &handle_ || !is_transmitting(*previous)))
        {
            registry[index] = this;
            tx_slots[index].handle = &handle_;
            slot_ = static_cast<std::uint8_t>(index);
            break;
        }
    }
}

Stm32UsbCdc::~Stm32UsbCdc() noexcept
{
    const InterruptMask mask;
    if (slot_ < MAX_INSTANCES)
    {
        registry[slot_] = nullptr;
        if (!is_transmitting(handle_))
        {
            tx_slots[slot_].handle = nullptr;
        }
    }
}

core::Status Stm32UsbCdc::write(core::ByteView data, core::Duration timeout) noexcept
{
    using core::Source;
    using core::StatusCode;
    if (data.empty() || data.size() > TX_CAPACITY || timeout < core::Duration::zero())
    {
        return {StatusCode::InvalidArgument, Source::Csp};
    }
    if (__get_IPSR() != 0U || __get_PRIMASK() != 0U || slot_ >= MAX_INSTANCES)
    {
        return {StatusCode::NotReady, Source::Csp};
    }

    const std::uint32_t start = HAL_GetTick();
    {
        const InterruptMask mask;
        if (handle_.dev_state != USBD_STATE_CONFIGURED || cdc_state(handle_) == nullptr)
        {
            return {StatusCode::NotReady, Source::Csp};
        }
        if (is_writing_ || is_transmitting(handle_))
        {
            return {StatusCode::Busy, Source::Csp};
        }

        auto &stage = tx_slots[slot_].bytes;
        std::memcpy(stage, data.data(), data.size());
        // detail 记录失败阶段:0x01 设置发送缓冲,0x02 启动发送。
        if (USBD_CDC_SetTxBuffer(&handle_, stage, static_cast<std::uint16_t>(data.size())) != USBD_OK)
        {
            return {StatusCode::PlatformError, Source::Csp, 0x01U};
        }
        if (USBD_CDC_TransmitPacket(&handle_) != USBD_OK)
        {
            return {StatusCode::PlatformError, Source::Csp, 0x02U};
        }
        is_writing_ = true;
    }

    for (;;)
    {
        const InterruptMask mask;
        core::Status result{};
        if (handle_.dev_state != USBD_STATE_CONFIGURED || cdc_state(handle_) == nullptr)
        {
            result = {StatusCode::NotReady, Source::Csp};
        }
        else if (is_transmitting(handle_))
        {
            const auto elapsed = std::chrono::milliseconds{HAL_GetTick() - start};
            if (elapsed < timeout)
            {
                continue;
            }
            result = {StatusCode::Timeout, Source::Csp};
        }
        is_writing_ = false;
        return result;
    }
}

std::size_t Stm32UsbCdc::read(std::uint8_t *data, std::size_t capacity) noexcept
{
    if (data == nullptr || capacity == 0U)
    {
        return 0U;
    }
    const InterruptMask mask;
    const core::RingView view = queue_.peek(data, capacity);
    queue_.consume_to(view.begin + static_cast<std::uint32_t>(view.size));
    return view.size;
}

core::RingView Stm32UsbCdc::peek(std::uint8_t *data, std::size_t capacity) const noexcept
{
    if (data == nullptr || capacity == 0U)
    {
        return core::RingView{};
    }
    const InterruptMask mask;
    return queue_.peek(data, capacity);
}

void Stm32UsbCdc::consume_to(std::uint32_t position) noexcept
{
    const InterruptMask mask;
    queue_.consume_to(position);
}

std::size_t Stm32UsbCdc::available() const noexcept
{
    const InterruptMask mask;
    return queue_.size();
}

void Stm32UsbCdc::on_receive(const std::uint8_t *data, std::size_t size) noexcept
{
    if (data == nullptr || size == 0U)
    {
        return;
    }
    const InterruptMask mask;
    for (std::size_t index = 0U; index < size; ++index)
    {
        (void)queue_.push(data[index]);
    }
}

Stm32UsbCdc *Stm32UsbCdc::find(USBD_HandleTypeDef *handle) noexcept
{
    for (auto *instance : registry)
    {
        if (instance != nullptr && &instance->handle_ == handle)
        {
            return instance;
        }
    }
    return nullptr;
}

void Stm32UsbCdc::dispatch_receive(USBD_HandleTypeDef *handle, const std::uint8_t *data,
                                   std::size_t size) noexcept
{
    Stm32UsbCdc *instance = find(handle);
    if (instance != nullptr)
    {
        instance->on_receive(data, size);
    }
}
}    // namespace unimux::csp::stm32

extern "C" void ThmlibUsbCdc_Receive(USBD_HandleTypeDef *handle, const uint8_t *data,
                                     uint32_t size)
{
    unimux::csp::stm32::Stm32UsbCdc::dispatch_receive(
        handle, data, static_cast<std::size_t>(size));
}
