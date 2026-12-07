@page algorithm Algorithm 概览

纯计算层：输入数值，输出数值，不读时钟、不访问设备、不做内存分配。命名空间 `unimux::algorithm`，只依赖 `unimux::core`。

## 当前文件

| 文件 | 内容 | 详细说明 |
|---|---|---|
| `include/unimux/algorithm/math/math.hpp` | 角度归约、限幅、插值、死区、容差常量 | [math.md](math.md) |
| `include/unimux/algorithm/math/vec3.hpp` | 三维向量 | [vec3.md](vec3.md) |
| `include/unimux/algorithm/math/quaternion.hpp` | 四元数、欧拉角互转 | [quaternion.md](quaternion.md) |
| `include/unimux/algorithm/math/matrix.hpp` | 定长矩阵、行列式、逆、LU/Cholesky 求解 | [matrix.md](matrix.md) |
| `include/unimux/algorithm/checksum/checksum.hpp` | 累加和、异或校验、奇偶校验位、CRC-8 / CRC-16 | [checksum.md](checksum.md) |
| `include/unimux/algorithm/signal/filter/biquad.hpp` | 通用二阶节，DF-II Transposed | [biquad.md](biquad.md) |
| `include/unimux/algorithm/signal/filter/low_pass.hpp` | 一阶、巴特沃斯二阶、切比雪夫二阶低通 | [low_pass.md](low_pass.md) |
| `include/unimux/algorithm/signal/filter/high_pass.hpp` | 一阶、巴特沃斯二阶高通 | [high_pass.md](high_pass.md) |
| `include/unimux/algorithm/signal/filter/band_pass.hpp` | 一阶与二阶带通 | [band_pass.md](band_pass.md) |
| `include/unimux/algorithm/signal/filter/notch.hpp` | 二阶陷波 | [notch.md](notch.md) |
| `include/unimux/algorithm/signal/accel_gate.hpp` | 加速度模长门控,12° 等效倾角 + 迟滞 | [accel_gate.md](accel_gate.md) |
| `include/unimux/algorithm/controller/pid.hpp` | 位置式 PID | [pid.md](pid.md) |
| `include/unimux/algorithm/planner/motion.hpp` | 一维运动状态、约束、求解状态、分段恒 jerk 内核、限变化率 | [motion.md](motion.md) |
| `include/unimux/algorithm/planner/trapezoidal.hpp` | 加速度受限点到点,支持初速与刹停 | [trapezoidal.md](trapezoidal.md) |
| `include/unimux/algorithm/planner/s_curve.hpp` | 七段有界 jerk 轨迹与刹停 | [s_curve.md](s_curve.md) |
| `include/unimux/algorithm/planner/quintic.hpp` | 五次多项式边界插值 | [quintic.md](quintic.md) |
| `include/unimux/algorithm/planner/online.hpp` | 轨迹播放与在线重规划 | [online.md](online.md) |
| `include/unimux/algorithm/statistics/full.hpp` | Welford 全历史统计 | [full.md](full.md) |
| `include/unimux/algorithm/statistics/fade.hpp` | 指数遗忘统计 | [fade.md](fade.md) |
| `include/unimux/algorithm/statistics/window.hpp` | 固定长度滑窗统计 | [window.md](window.md) |
| `include/unimux/algorithm/estimation/filter/kalman.hpp` | 线性 Kalman,Joseph 形式 | [kalman.md](kalman.md) |
| `include/unimux/algorithm/estimation/filter/attitude_eskf.hpp` | 姿态 ESKF,6 维误差,Z 零偏可关 | [attitude_eskf.md](attitude_eskf.md) |
| `include/unimux/algorithm/estimation/filter/vqf.hpp` | VQF 姿态滤波器,6D/9D,含零偏与磁干扰处理 | [vqf.md](vqf.md) |
| `include/unimux/algorithm/estimation/observer/mahony.hpp` | Mahony 姿态观测器,6/9 轴 | [mahony.md](mahony.md) |

## 后续模块

阶段 2 范围内没有待实现文件。旧 `AHRS/QuaternionEKF` 的四元数状态 EKF 不再移植：它只估计 `[q, bx, by]`，功能被 `attitude_eskf` 覆盖，而误差状态加 Joseph 形式数值更稳。旧实现随旧 `thm` target 一起保留作参考，在 Device/Module 阶段退场。

## 数值约定

- 内部一律用 `float`。`Rad`、`Rpm` 这类单位类型只出现在设备接口的边界，进算法前转成裸数值。
- 角度用弧度，归一化到 `(-π, π]`。
- 姿态约定右手系，欧拉角顺序 `Rz(yaw) * Ry(pitch) * Rx(roll)`，与旧实现一致。
- 数值失败返回 NaN，不返回 `Result`。调用方在边界用 `is_finite()` 检查一次。轨迹生成是例外：返回 `PlanStatus`，因为一个 NaN 无法区分参数错误和物理上不可行。
- 容差分成三个常量，各有明确用途，见 [math.md](math.md)。

## 使用约束

- 算法接收输入、参数和显式 `dt`，不调用 `now()`。
- 不在算法里做配置校验以外的错误上报，也不写日志。
- 需要失败原因、来源、重试策略的地方属于 Module 或 Device，不属于这一层。

## 验证

```
cmake -S Unimux/Tests -B build/tests
cmake --build build/tests --config Debug
ctest --test-dir build/tests -C Debug --output-on-failure
```

Algorithm 目前 1545 项检查，覆盖标量函数边界、向量运算、四元数往返、万向节锁、矩阵乘法、转置与单位阵别名、各尺寸求逆（含量级参差、极端缩放和非有限输入）、LU 与 Cholesky 求解、极端数值、一阶与二阶滤波器的阶跃、频响、大基线衰减和低频稳定性、低频直流增益与恒定输入残差、参数重配与中间溢出保护、二阶带通的 -3 dB 边界、加速度门控的模长判据与迟滞、PID 的限幅与抗饱和、限变化率与分段恒 jerk 内核、梯形/五次/S 曲线的边界、退化分支与失败保持、在线重规划的直达与刹停策略、三种在线统计的均值方差与滑窗极值、Kalman 的预测校正与奇异拒绝、姿态 ESKF 的倾斜收敛、陀螺积分、磁航向修正与 Z 零偏开关、VQF 的陀螺积分、六轴/九轴收敛、静止检测、非法输入拒绝与复位、CRC 与奇偶校验。同一份测试可用 `arm-none-eabi-g++` 交叉编译。

## 文档索引

@subpage md_docs_2algorithm_2accel__gate

@subpage md_docs_2algorithm_2attitude__eskf

@subpage md_docs_2algorithm_2band__pass

@subpage md_docs_2algorithm_2biquad

@subpage md_docs_2algorithm_2checksum

@subpage md_docs_2algorithm_2fade

@subpage md_docs_2algorithm_2full

@subpage md_docs_2algorithm_2high__pass

@subpage md_docs_2algorithm_2kalman

@subpage md_docs_2algorithm_2low__pass

@subpage md_docs_2algorithm_2mahony

@subpage md_docs_2algorithm_2math

@subpage md_docs_2algorithm_2matrix

@subpage md_docs_2algorithm_2motion

@subpage md_docs_2algorithm_2notch

@subpage md_docs_2algorithm_2online

@subpage md_docs_2algorithm_2pid

@subpage md_docs_2algorithm_2quaternion

@subpage md_docs_2algorithm_2quintic

@subpage md_docs_2algorithm_2s__curve

@subpage md_docs_2algorithm_2trapezoidal

@subpage md_docs_2algorithm_2vec3

@subpage md_docs_2algorithm_2vqf

@subpage md_docs_2algorithm_2window
