# attitude.hpp

姿态模块。把 IMU 观测变成可直接消费的姿态量,不选设备、不读寄存器、不建任务、不做门控策略。

## 1. 接口

```cpp
struct AttitudeParams
{
    // 三个通道各自的采样率,对应 VQF 的三个积分步长。
    // 填传感器实际 ODR;采集频率必须 >= 最快通道 ODR,否则会丢样本。
    float gyro_rate_hz{1000.0f};
    float accel_rate_hz{1000.0f};
    float mag_rate_hz{0.0f};      // 0 = 没有磁力计,只跑 6D
    algorithm::VQFParams vqf{};
    core::Duration online_timeout{std::chrono::milliseconds{20}};
};

struct AttitudeState
{
    algorithm::Quaternion quaternion;      // 机体系到导航系
    algorithm::EulerZYX euler;             // 同一姿态的 ZYX 欧拉角
    std::array<core::Radps, 3> gyro_bias;  // VQF 在线零偏估计
    core::TimePoint timestamp;             // 最后一次成功更新的样本时间
    bool is_valid;
    bool is_9d;                            // 偏航是否由磁力计修正过
};

class Attitude
{
public:
    explicit Attitude(const AttitudeParams &params = {});

    [[nodiscard]] core::Status update(const device::MotionSample &sample) noexcept;
    void expire(core::TimePoint now) noexcept;
    const AttitudeState &state() const noexcept;
    void reset() noexcept;
};
```

| 成员 | 说明 |
|---|---|
| `update(sample)` | 消费一帧。样本 `is_valid == false` 返回 `InvalidArgument`；本拍 `fresh` 里没有陀螺返回 `NotReady`（拿旧数据重复积分会让角度虚增）；滤波器拒绝输入返回 `OutOfRange` |
| `expire(now)` | 每拍都要调;超过 `online_timeout` 没更新时把输出置为失效 |
| `state()` | 当前姿态。失效后姿态保留,`is_valid` 置 false |
| `reset()` | 姿态与滤波器状态一起回到初始值 |

模块不持有 IMU 引用。采样由项目的采集任务完成(用 `System/Communication`
的队列把样本从采集任务交到控制任务),姿态模块只消费样本,
因此可以脱离具体芯片和任务拓扑单独测试。

`MotionCollector` 的样本只要读到过任一通道就 `is_valid == true`,所以「这一拍没有新陀螺」
走的是 `NotReady` 而不是 `InvalidArgument`;`InvalidArgument` 只留给来源本身出错
(驱动读失败、从未读到数据)。

## 2. 为什么默认 VQF

双摩擦轮以略不同的转速旋转时,两路 ~100 Hz 振动在 IMU 上叠加。Mahony 和 ESKF
先把加速度按**实测模长**归一化再做叉积或残差,除模长这一步是非线性的,两个高频
分量在这里混频,差频(如 0.3 Hz)会变成肉眼可见的倾角漂移。

VQF 的顺序相反:先把加速度转到惯性系做低通,再归一化。高频分量在归一化之前就
被压掉,不产生差频。

`Tests/Module/module_tests.cpp` 的 `test_vibration` 用 100.7 / 101.0 Hz 双音
(各 0.15 g)跑 70 s,0.3 Hz 处俯仰幅度:

| 后端 | 幅度 |
|---|---|
| Mahony | 0.0464° |
| ESKF | 0.0469° |
| VQF | 0.000017° |

这个数字只说明机制,不是精度基准。ESKF 仍保留在 Algorithm,需要磁航向或显式
零偏建模时可以直接用;若选用它,应在装配层自己做固定模长归一化,不要用实测模长。

## 3. 代价与限制

- **倾角收敛慢**。`tauAcc = 3 s` 时,上电后要十几秒才稳定。需要快速起机的场合
  把 `vqf.tauAcc` 调小,代价是振动抑制变弱。
- **偏航会漂**。输出是 6D 姿态(陀螺 + 加速度),没有磁力计。横滚/俯仰有重力观测,
  偏航只靠陀螺积分。需要无漂移偏航时在装配层叠加其他航向源。
- **采样率必须与 IMU 一致**。VQF 的滤波系数在构造时按 `sample_rate_hz` 算一次,
  运行中改频率不会生效。

## 4. 使用示例

```cpp
unimux::module::Attitude attitude{};

// 控制任务里:先把本拍收到的样本按顺序喂完,再判超时
unimux::device::MotionSample sample;
while (samples.pop(sample))
{
    if (!attitude.update(sample).is_ok())
    {
        // 样本无效返回 InvalidArgument,滤波器拒绝输入返回 OutOfRange
    }
}
attitude.expire(now);

if (attitude.state().is_valid)
{
    const float pitch = attitude.state().euler.pitch_rad;
}
```

没有新样本时 `update` 不调用,时间基由 VQF 的固定采样周期保证;
`expire` 负责把断流判成失效,不要用“最后一帧还在”代替在线判断。
