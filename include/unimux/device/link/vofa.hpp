// ================================================================================
//
//           ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ███╗  ██╗   ██╗  ██╗  ██╗
//           ██║   ██║  ████╗  ██║  ██║  ████╗ ████║  ██║   ██║  ╚██╗██╔╝
//           ██║   ██║  ██╔██╗ ██║  ██║  ██╔████╔██║  ██║   ██║   ╚███╔╝
//           ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╔╝██║  ██║   ██║   ██╔██╗
//           ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚═╝ ██║  ╚██████╔╝  ██╔╝ ██╗
//            ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝     ╚═╝   ╚═════╝   ╚═╝  ╚═╝
//
// ================================================================================
/**
 * @file vofa.hpp
 * @brief 提供 VOFA+ 上位机通信的 JustFloat 帧与原始文本发送。
 * @date 2026-12-06
 * @details JustFloat 是 VOFA+ 的二进制波形协议:若干 float 之后接 4 字节帧尾
 *          00 00 80 7F,上位机据此切分通道。文本通道用于打印调试信息。
 * @note 两种发送都是非阻塞的:入队即返回,字节由串口端口异步搬走。
 */
#pragma once
#include "unimux/pal/ports/uart.hpp"
#include "unimux/core/status.hpp"
#include <cstddef>
#include <cstdint>

namespace unimux::device
{
/**
 * @brief VOFA+ 上位机通信
 */
class VOFA
{
public:
    static constexpr std::size_t MAX_CHANNELS = 16U;    ///< 单个 JustFloat 帧的通道上限

    /**
     * @brief 绑定串口端口
     * @param uart 承载数据的串口端口,生命周期须覆盖本对象
     */
    explicit VOFA(pal::UARTPort &uart) noexcept;

    /// 不可拷贝:内部持有串口引用
    VOFA(const VOFA &) = delete;
    VOFA &operator=(const VOFA &) = delete;

    /**
     * @brief 发送一帧 JustFloat 波形数据
     * @param values 各通道的值
     * @param count 通道数,不得超过 MAX_CHANNELS
     * @return 成功返回 Ok;参数非法返回 InvalidArgument;发送失败原样返回端口状态
     * @note 帧格式为 count 个 float 加 4 字节帧尾 00 00 80 7F。
     */
    [[nodiscard]] core::Status send(const float *values, std::size_t count) noexcept;

    /**
     * @brief 原样发送一段文本
     * @param text 文本内容
     * @param size 字节数
     * @return 成功返回 Ok;发送失败返回端口状态
     * @note 不追加换行,调用方自己带。
     */
    [[nodiscard]] core::Status send_text(const char *text, std::size_t size) noexcept;

private:
    pal::UARTPort &uart_;    ///< 承载数据的串口端口
};
}    // namespace unimux::device
