# 20261209：陀螺带宽常量改名，带上采样率（不递增 API 版本）

`BMI088GyroBandwidth` 的八个常量全部改名，名字里同时写出滤波带宽与采样率（ODR）。
`UNIMUX_API_VERSION` 仍为 `20261209`：库当前没有外部调用方，改名只影响库内与文档。
外部工程接入前请先读一遍本文件。

## 变更内容

| 旧写法 | 新写法 |
|---|---|
| `BMI088GyroBandwidth::BW532` | `BMI088GyroBandwidth::BW532_ODR2000Hz` |
| `BMI088GyroBandwidth::BW230` | `BMI088GyroBandwidth::BW230_ODR2000Hz` |
| `BMI088GyroBandwidth::BW116` | `BMI088GyroBandwidth::BW116_ODR1000Hz` |
| `BMI088GyroBandwidth::BW47` | `BMI088GyroBandwidth::BW47_ODR400Hz` |
| `BMI088GyroBandwidth::BW23` | `BMI088GyroBandwidth::BW23_ODR200Hz` |
| `BMI088GyroBandwidth::BW12` | `BMI088GyroBandwidth::BW12_ODR100Hz` |
| `BMI088GyroBandwidth::BW64` | `BMI088GyroBandwidth::BW64_ODR200Hz` |
| `BMI088GyroBandwidth::BW32` | `BMI088GyroBandwidth::BW32_ODR100Hz` |

采样率取自 Bosch 手册 BST-BMI088-DS000-19 的 5.5.6 节（寄存器 `GYRO_BANDWIDTH`，0x10 的低 4 位）：
陀螺的滤波带宽与输出数据率由同一个字段决定，不能分开设置，所以名字里两者都写。

## 不改名的

枚举类型 `BMI088GyroBandwidth`、配置字段 `BMI088Config::gyro_bandwidth`、八个寄存器值（0x00–0x07）、
`BMI088AccelODR` 的 `Hz12_5`…`Hz1600` 都不动。字段名跟着改会把破坏面扩大到所有装配代码，
而类型名和数值本身没有歧义。

## 迁移

把配置里的旧常量换成对应的新常量即可，写进寄存器的字节完全不变：

```cpp
BMI088Config config{};
config.gyro_bandwidth = BMI088GyroBandwidth::BW116_ODR1000Hz;    // 原来写 BW116
```

默认档从 `BW532` 变成 `BW532_ODR2000Hz`，仍然是 0x00：采样 2000 Hz，带宽 532 Hz。

## 语义变化

没有。`device/sensor/motion/bmi088.cpp` 一个字都没改：写寄存器仍然是
`GYRO_BANDWIDTH_MUST_SET | static_cast<std::uint8_t>(config_.gyro_bandwidth)`，
枚举值与寄存器值的对应关系不变。

## 库内改动范围

- `include/unimux/device/sensor/motion/bmi088.hpp`：枚举常量改名，枚举注释改成「带宽与输出数据率」，
  每个常量的尾注释写明带宽与采样率，`BMI088Config` 的默认值改名并把这一段尾注释重新对齐。
- `docs/device/bmi088.md`：接口片段补默认档，文末新增「陀螺带宽档位与采样率」一节
  （档位表，以及采样率与 `gyro_rate_hz` 的关系）。
- 新增本文件。
- `device/sensor/motion/bmi088.cpp` 与 `Tests/` 都没有引用旧常量，不需要改。

## 验证状态

- 主机构建无警告，`ctest` 9/9 通过；`unimux_device_tests` 347 项、`unimux_runtime_tests` 147 项、
  `unimux_module_tests` 62273 项全部通过。
- `docs/api/` 是 doxygen 生成物，本轮没有重新生成，里面仍是旧常量名。
- 档位表只做了手册核对，没有上板实测：实际数据率请按 `docs/device/bmi088.md` 的验证清单用帧计数核对。
