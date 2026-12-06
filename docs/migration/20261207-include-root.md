# 20261207：include 根收敛到 `include/unimux/`

`UNIMUX_API_VERSION` 从 `20261206` 递增到 `20261207`。这是一次破坏性变更：库内所有 include 路径都变了。

## 变更内容

- 头文件从 `Core/`、`Pal/`、`Device/`、`Module/`、`System/`、`Algorithm/` 移到 `include/unimux/<层>/`，目录名全小写、文件名保持原样。
- 源文件移到 `src/<层>/`（`src/` 这层已在后续提交中移除，层目录直接位于仓库根目录）。
- 旧 C 算法（`Algorithm/Inc`、`Algorithm/Src`、`Algorithm/AHRS`）与两个研究工具（`Tests/AHRS`、`Tests/Probe`）及其 `arm_math` 桩移到 `legacy/`，不再处于任何 include 根下。`legacy/` 本身不构成任何 target，消费方无法依赖，已在后续提交中从仓库移除。
- 每个 target 的 include 目录从四个（`Core/`、`Algorithm/`、`System/`、`Pal/`、`Device/`、`Module/`）收敛成一个：`include/`。

## 迁移

| 旧写法 | 新写法 |
|---|---|
| `#include "status.hpp"` | `#include "unimux/core/status.hpp"` |
| `#include "time.hpp"` | `#include "unimux/core/time.hpp"` |
| `#include "callback.hpp"` | `#include "unimux/core/callback.hpp"` |
| `#include "assert.hpp"` | `#include "unimux/core/assert.hpp"` |
| `#include "Ports/can.hpp"` | `#include "unimux/pal/ports/can.hpp"` |
| `#include "Platform/platform.hpp"` | `#include "unimux/pal/platform/platform.hpp"` |
| `#include "Platform/STM32/Hal1/stm32_hal.hpp"` | `#include "unimux/pal/platform/stm32/hal1/stm32_hal.hpp"` |
| `#include "Sensor/Motion/bmi088.hpp"` | `#include "unimux/device/sensor/motion/bmi088.hpp"` |
| `#include "Actuator/Motor/dji_motor.hpp"` | `#include "unimux/device/actuator/motor/dji_motor.hpp"` |
| `#include "Math/math.hpp"` | `#include "unimux/algorithm/math/math.hpp"` |
| `#include "Controller/pid.hpp"` | `#include "unimux/algorithm/controller/pid.hpp"` |
| `#include "OS/os.hpp"` | `#include "unimux/system/os/os.hpp"` |
| `#include "Health/health_service.hpp"` | `#include "unimux/system/health/health_service.hpp"` |

外部头（HAL、CMSIS、FreeRTOS、ST USB 栈）不受影响，仍按原名包含。

## 消费方怎么改

- 用 target 消费（推荐）：`target_link_libraries(app PRIVATE unimux::core unimux::device)`，include 根自动获得，无需手写。
- 直接吃源码树：把 `-I` 从各层目录改成单一的 `include/`。
- 在自己的构建里定义 `UNIMUX_EXPECTED_API_VERSION` 做护栏，不匹配时编译期 `#error` 并指向本目录。
