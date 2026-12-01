#pragma once
#include <cstdint>

namespace unimux::csp::stm32
{
// 短暂关闭全部中断,用于保护与中断共享的索引或总线状态。
// 只允许包住几条指令,不能嵌套长操作。
class InterruptMask
{
public:
    InterruptMask() noexcept
        : primask_{__get_PRIMASK()}
    {
        __disable_irq();
    }
    ~InterruptMask() noexcept
    {
        __set_PRIMASK(primask_);
    }

    InterruptMask(const InterruptMask &) = delete;
    InterruptMask &operator=(const InterruptMask &) = delete;

private:
    std::uint32_t primask_;
};
}    // namespace unimux::csp::stm32
