/**
================================================================================

          ██╗   ██╗  ███╗   ██╗  ██╗  ███╗   ██╗  ██╗   ██╗
          ██║   ██║  ████╗  ██║  ██║  ████╗  ██║  ╚██╗██╔╝
          ██║   ██║  ██╔██╗ ██║  ██║  ██╔██╗ ██║   ╚███╔╝ 
          ██║   ██║  ██║╚██╗██║  ██║  ██║╚██╗██║   ██╔██╗ 
          ╚██████╔╝  ██║ ╚████║  ██║  ██║ ╚████║  ██╔╝ ╚██╗
           ╚═════╝   ╚═╝  ╚═══╝  ╚═╝  ╚═╝  ╚═══╝  ╚═╝   ╚═╝ 
last update: 2026-12-06
================================================================================
 * @brief 提供框架版本号与 API 版本护栏。
 * @note 本文件是版本号的唯一真相源:CMake 只读不写,不在 build 目录生成头文件。
 *       chips_hal/verify 这类直接吃源码树的工程不需要额外生成步骤,IDE 索引也不会断。
 * @note UNIMUX_API_VERSION 在破坏性变更(端口签名、命名空间、include 路径、语义约定)时递增。
 *       使用方可在自己的构建里定义 UNIMUX_EXPECTED_API_VERSION 做护栏,不匹配即编译失败。
================================================================================
 */
#pragma once

#define UNIMUX_VERSION_MAJOR 0
#define UNIMUX_VERSION_MINOR 1
#define UNIMUX_VERSION_PATCH 0

// 破坏性变更（端口签名、命名空间、include 路径、语义约定）时递增
#define UNIMUX_API_VERSION 20261208

#if defined(UNIMUX_EXPECTED_API_VERSION) && (UNIMUX_EXPECTED_API_VERSION != UNIMUX_API_VERSION)
#error "Unimux API 版本与本工程预期不一致，请查看 docs/migration/ 下的迁移说明"
#endif

namespace unimux::core
{
inline constexpr int version_major = UNIMUX_VERSION_MAJOR;
inline constexpr int version_minor = UNIMUX_VERSION_MINOR;
inline constexpr int version_patch = UNIMUX_VERSION_PATCH;
inline constexpr long api_version = UNIMUX_API_VERSION;
}    // namespace unimux::core
