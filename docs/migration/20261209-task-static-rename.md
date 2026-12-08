# 20261209：静态任务改名 `StaticTask`，新增契约外的动态 `Task`（不递增 API 版本）

本轮不递增 `UNIMUX_API_VERSION`，仍为 `20261209`：库当前没有外部调用方，
改名只影响库内与测试。外部工程接入前请先读一遍本文件。

## 变更内容

| 旧写法 | 新写法 |
|---|---|
| `unimux::system::Task`（静态，栈与控制块由调用方提供） | `unimux::system::StaticTask` |
| —— | `unimux::system::Task`（动态，栈与控制块由后端从堆里分配，契约外） |

- `os.hpp` 里的静态任务类改名 `StaticTask`，构造、成员与语义一律不变。
- 新增 [include/unimux/system/os/task.hpp](../../include/unimux/system/os/task.hpp) 里的动态 `Task`：
  独立头、独立 CMake target；`os.hpp` 本轮的改动只有静态类改名，动态任务没有动它的契约，库内也不使用它。
  用法与限制见 [task.md](../system/task.md)。

## 不改名的

`TaskFunction`、`TaskMonitor`、`RuntimeTaskConfig`、`Runtime::add_task()`、
`Runtime::task_count()`、`Runtime::MAX_TASKS`、`Runtime::task_storage_`、
`TaskState`、`max_task_priority()` 都不动：`Runtime` 这一族名字已经和“登记期任务”绑在一起，
跟着改名会把破坏面翻倍，而且和动态任务没有任何关系。

## 迁移

- 库内与测试：把 `system::Task` 换成 `system::StaticTask`，构造与调用不变。
- 自己实现 OS 后端的话：`StaticTask::start()` / `trampoline()` / `is_started()` 的签名不变，只改类名。
- 要用动态任务：另外链接 `unimux::system_freertos_dyn` 或 `unimux::system_host_dyn`，
  并 `#include "unimux/system/os/task.hpp"`。不链接这两个 target 就不需要任何改动。
- 两个 dyn target 都不在 `install(EXPORT)` 里，`find_package(unimux)` 拿不到；
  需要时用 `add_subdirectory`，或者在固件工程里直接链 target。

## 语义变化

静态路径的行为逐条不变：创建时静态分配、入口返回后自删并清空句柄、`start()` 只成功一次。
动态路径是新增的，不改动任何既有行为。

## 库内改动范围

- 改名涉及 `os.hpp`、`runtime.hpp`、`system/os/freertos/rtos.cpp`、
  `system/os/host/host_os.cpp`、`host_os.hpp` 注释、`Tests/Board/stm32_board_link.cpp`、
  `Tests/Runtime/runtime_tests.cpp` 与 `docs/system/runtime.md`。
- 新增 `include/unimux/system/os/task.hpp`、`system/os/freertos/task.cpp`、
  `system/os/host/task.cpp` 与 `docs/system/task.md`。
- `CMakeLists.txt` 新增 `unimux_system_freertos_dyn` 与 `unimux_system_host_dyn`；
  `Tests/CMakeLists.txt` 的 `unimux_runtime_tests` 多链一个 `unimux_system_host_dyn`。

## 验证状态

- 主机构建与 `ctest` 9/9 通过；`unimux_runtime_tests` 覆盖动态任务的启动拒绝、
  重复启动、注入的 `PlatformError`、协作式停止与重复 `join()`。
- FreeRTOS 侧 `system/os/freertos/task.cpp` 与改名后的 `system/os/freertos/rtos.cpp`
  用 `arm-none-eabi-g++ -fsyntax-only -Wall -Wextra -Werror`（h7 配置：ARM_CM4F 端口、
  Cortex-M7）编译通过，只编不链；堆不足、栈深度换算与 `join()` 之后立刻析构仍需板上实测。
- `Tests/Board/stm32_board_link.cpp` 只在应用打开 `UNIMUX_BOARD_LINK_CHECK` 时编译，
  本轮没有编过它，改的只是一个类型名。
- `docs/api/` 是 doxygen 生成物，本轮没有重新生成，里面仍是旧类名；
  `docs/system/README.md` 里新加的 `@subpage md_docs_2system_2task` 按现有生成物的命名规律写，
  没有重新跑 doxygen 验证。
