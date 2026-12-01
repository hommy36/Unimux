#pragma once

// 平台选择入口:应用只包含这个头,不直接包含任何后端头。
// 移植时只改构建宏,应用代码不变。
#if defined(UNIMX_HAL2)
#include "Platform/Stm32/platform_hal2.hpp"
#elif defined(UNIMX_HAL1)
#include "Platform/Stm32/platform_hal1.hpp"
#else
#error "未选择平台:定义 UNIMX_HAL1 或 UNIMX_HAL2"
#endif
