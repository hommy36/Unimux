/**
================================================================================

          ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
          ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
          ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
          ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
          ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
           ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
last update: 2026-11-28
================================================================================
 * @brief 提供公共 EXTI 端口接口。
================================================================================
 */
#pragma once
#include "unimux/core/callback.hpp"
#include "unimux/pal/ports/gpio.hpp"
#include "unimux/core/status.hpp"
#include <cstdint>

namespace unimux::pal
{
/**
 * @brief 外部中断触发边沿
 */
enum class Edge : std::uint8_t
{
    Rising,     // 上升沿
    Falling,    // 下降沿
    Both        // 双边沿
};

/**
 * @brief 外部中断回调函数
 * @note in_isr 由后端现场判定;签名带 noexcept,异常穿过中断边界没有兜底。
 */
using EXTICallback = core::Callback<void(bool in_isr) noexcept>;

/**
 * @brief 外部中断接口
 */
class EXTIPort
{
public:
    virtual ~EXTIPort() = default;

    /**
     * @brief 绑定引脚中断,并把引脚配置为带中断的输入
     * @param pin 引脚
     * @param edge 触发边沿
     * @param pull 引脚上拉下拉模式
     * @param callback 回调函数
     * @return core::Status 状态
     */
    [[nodiscard]] virtual core::Status attach(Pin pin, Edge edge, PinPull pull,
                                              EXTICallback callback) noexcept = 0;

    /**
     * @brief 解除绑定并恢复引脚状态
     * @param pin 引脚
     * @return core::Status 状态
     */
    [[nodiscard]] virtual core::Status detach(Pin pin) noexcept = 0;
};
}    // namespace unimux::pal
