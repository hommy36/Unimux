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
 * @file status.hpp
 * @brief 提供统一的状态码支持。
 * @date 2026-11-27（最近更新）
 * @details 状态码、来源、详情三元组构成统一的错误通道。只关心成败的接口返回 Status，
 *          需要同时返回值的接口用 Result<T>。详细说明见 `docs/core/status.md`。
 */
#pragma once
#include <cstdint>

namespace unimux::core
{
/**
 * @brief 表示操作结果的状态码
 */
enum class StatusCode : std::uint8_t
{
    Ok = 0,             ///< 成功
    InvalidArgument,    ///< 无效参数
    OutOfRange,         ///< 超出范围
    NotInitialized,     ///< 未初始化
    NotReady,           ///< 未就绪
    InvalidContext,     ///< 不允许在当前上下文执行
    Busy,               ///< 繁忙
    Timeout,            ///< 超时
    PlatformError,      ///< 硬件/底层相关错误
    ChecksumError,      ///< 校验错误
    Overflow,           ///< 溢出
    Unsupported,        ///< 不支持的设备/功能
    Unknown,            ///< 未知错误
};

/**
 * @brief 状态来源 (谁发现的错误),与库结构一致
 */
enum class Source : std::uint8_t
{
    None = 0,     ///< 无来源
    Core,         ///< 来自Core库
    Algorithm,    ///< 来自Algorithm库
    Pal,          ///< 来自Pal库
    Device,       ///< 来自Device库
    Module,       ///< 来自Module库
    System,       ///< 来自System库
    App,          ///< 来自应用层
};

/**
 * @brief 状态结构体
 */
struct [[nodiscard]] Status
{
    StatusCode code{StatusCode::Ok};    ///< 状态码
    Source source{Source::None};        ///< 状态来源
    std::uint16_t detail{0};            ///< 状态详情

    /**
     * @brief 检查是否成功
     * @return true 成功 false 失败
     */
    constexpr bool is_ok() const noexcept
    {
        return code == StatusCode::Ok;
    }
    /**
     * @brief 转换为 bool 类型,成功为 true,失败为 false
     * @return true 成功 false 失败
     */
    constexpr explicit operator bool() const noexcept
    {
        return is_ok();
    }
    /**
     * @brief 允许 Status 之间的比较操作
     * @return true 状态码相同 false 状态码不同
     */
    friend constexpr bool operator==(const Status &, const Status &) noexcept = default;
};

inline constexpr Status Ok{};   ///< 成功状态的 Status 常量
}    // namespace unimux::core
