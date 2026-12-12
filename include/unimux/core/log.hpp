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
 * @file log.hpp
 * @brief 提供编译期等级门控的日志出口。
 * @date 2026-12-06
 */
#pragma once
#include "unimux/core/callback.hpp"

#include <cstdint>
#include <string_view>

// 编译期日志等级门控。
//
// UNIMUX_LOG_LEVEL 是不带类型的整数常量,取值与 core::LogLevel 的底层值一致:
//   0 = None,1 = Error,2 = Warn,3 = Info,4 = Debug,5 = Trace。
// 构建系统用 -DUNIMUX_LOG_LEVEL=<n> 覆盖默认值;默认 3(Info)。
//
// 等级为 0 时 UNIMUX_LOG 整条被编译期去掉,log_write 也不提供定义:
// 调用点不生成代码,链接产物里不会出现这个符号。
#if !defined(UNIMUX_LOG_LEVEL)
/// 编译期日志等级门控，默认 3（Info）；构建系统用 -DUNIMUX_LOG_LEVEL=N 覆盖
#define UNIMUX_LOG_LEVEL 3
#endif

namespace unimux::core
{
/**
 * @brief 日志等级
 * @note 取值与 UNIMUX_LOG_LEVEL 的整数常量一致
 */
enum class LogLevel : std::uint8_t
{
    None = 0,   ///< 不输出任何日志
    Error = 1,   ///< 错误
    Warn = 2,   ///< 警告
    Info = 3,   ///< 信息
    Debug = 4,   ///< 调试
    Trace = 5,   ///< 跟踪
};

/// 日志出口。目标不要求 noexcept：框架本身零异常，sink 抛异常会直接终止
using LogSink = Callback<void(LogLevel, const char *module, std::string_view text)>;

/**
 * @brief 绑定日志出口；传空回调即解绑
 * @note 固件用它接 UART / USB CDC / VOFA / RTT
 * @param sink 日志出口
 */
void set_log_sink(LogSink sink) noexcept;

/**
 * @brief 写一条日志；没有绑定 sink 时什么都不做
 * @note 只在 UNIMUX_LOG_LEVEL > 0 时提供定义；应用不要绕过 UNIMUX_LOG 直接调用它
 * @param level 日志等级
 * @param module 模块名
 * @param text 日志正文
 */
void log_write(LogLevel level, const char *module, std::string_view text) noexcept;
}    // namespace unimux::core

/**
 * @brief 写一条日志；level 必须是编译期常量
 * @note 等级门控靠 if constexpr 在编译期裁掉整条语句；不引入 printf / fmt，
 *       格式化通常要堆分配或大栈缓冲，这里只传字面量
 */
#define UNIMUX_LOG(level, module, text)                                                         \
    do                                                                                          \
    {                                                                                           \
        if constexpr (static_cast<int>(level) > 0 && static_cast<int>(level) <= UNIMUX_LOG_LEVEL) \
        {                                                                                       \
            ::unimux::core::log_write(level, module, text);                                     \
        }                                                                                       \
    } while (0)
