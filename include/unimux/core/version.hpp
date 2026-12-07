// ================================================================================
//
//           ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ██╗  ██╗   ██╗
//           ██║   ██║  ████╗  ██║  ██║  ████╗  ██║  ╚██╗██╔╝
//           ██║   ██║  ██╔██╗ ██║  ██║  ██╔██╗ ██║   ╚███╔╝ 
//           ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╗██║   ██╔██╗ 
//           ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚████║  ██╔╝ ╚██╗
//            ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝  ╚═══╝  ╚═╝   ╚═╝ 
//
// ================================================================================

/**
 * @file version.hpp
 * @brief 提供框架版本号与 API 版本护栏。
 * @date 2026-12-06（最近更新）
 * @note 本文件是版本号的唯一真相源:CMake 只读不写,不在 build 目录生成头文件。
 *       chips_hal/verify 这类直接吃源码树的工程不需要额外生成步骤,IDE 索引也不会断。
 * @note UNIMUX_API_VERSION 在破坏性变更(端口签名、命名空间、include 路径、语义约定)时递增。
 *       使用方可在自己的构建里定义 UNIMUX_EXPECTED_API_VERSION 做护栏,不匹配即编译失败。
 */

/**
 * @namespace unimux::core
 * @brief 各层共享的值类型和错误通道，不含 IO、任务、设备知识和时间来源。
 * @details 只依赖标准库与自身头文件；Pal / Device / Module / System 都建立在它之上。
 */
#pragma once

/// 主版本号
#define UNIMUX_VERSION_MAJOR 0
/// 次版本号
#define UNIMUX_VERSION_MINOR 1
/// 修订号
#define UNIMUX_VERSION_PATCH 0

/// API 版本号，破坏性变更时递增
#define UNIMUX_API_VERSION 20261209

#if defined(UNIMUX_EXPECTED_API_VERSION) && (UNIMUX_EXPECTED_API_VERSION != UNIMUX_API_VERSION)
#error "Unimux API 版本与本工程预期不一致，请查看 docs/migration/ 下的迁移说明"
#endif

namespace unimux::core
{
inline constexpr int version_major = UNIMUX_VERSION_MAJOR;   ///< 主版本号
inline constexpr int version_minor = UNIMUX_VERSION_MINOR;   ///< 次版本号
inline constexpr int version_patch = UNIMUX_VERSION_PATCH;   ///< 修订号
inline constexpr long api_version = UNIMUX_API_VERSION;      ///< API 版本，破坏性变更时递增
}    // namespace unimux::core
