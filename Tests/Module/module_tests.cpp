// Module 层验证。三部分:
//   1) 假时钟上的姿态单步行为:样本推进、超时失效、复位。
//   2) 双摩擦轮双音振动下的假姿态对比:同一个加速度序列分别喂给 Mahony、ESKF、VQF,
//      量 0.3 Hz 差频处的俯仰幅度。这条是选 VQF 的依据,不是精度基准。
//   3) 执行器的速度环/位置环与失效路径。
#include "unimux/module/actuator/actuator.hpp"
#include "unimux/module/attitude/attitude.hpp"
#include "unimux/algorithm/estimation/filter/attitude_eskf.hpp"
#include "unimux/algorithm/estimation/observer/mahony.hpp"
#include "test_check.hpp"

#include <cmath>
#include <cstddef>
#include <cstdio>
#include <vector>

using namespace unimux;
using algorithm::AttitudeESKF;
using algorithm::AttitudeESKFParams;
using algorithm::Mahony;
using algorithm::Quaternion;
using algorithm::VQF;
using algorithm::Vec3;
using algorithm::quat_to_euler;

namespace
{
constexpr double PI_D = 3.14159265358979323846;

bool near(float a, float b, float tolerance = 1e-5f)
{
    return std::fabs(a - b) < tolerance;
}

// 构造一帧有效样本,时间戳由调用方给。
device::MotionSample make_sample(core::TimePoint now, float gyro_z = 0.0f,
                              float accel_z = 9.80665f)
{
    device::MotionSample sample;
    sample.accel[2] = core::Mps2{accel_z};
    sample.gyro[2] = core::Radps{gyro_z};
    sample.timestamp = now;
    sample.is_valid = true;
    return sample;
}

// 单频点实信号幅度:去均值后做单 bin DFT,再乘 2/N 还原正弦峰值。
// 窗口长度取整周期,泄漏可以忽略。
float tone_amplitude(const std::vector<float> &signal, float fs, float freq)
{
    double mean = 0.0;
    for (float value : signal)
    {
        mean += double(value);
    }
    mean /= double(signal.size());

    double re = 0.0;
    double im = 0.0;
    for (std::size_t n = 0; n < signal.size(); ++n)
    {
        const double phase =
            2.0 * PI_D * double(freq) * double(n) / double(fs);
        const double value = double(signal[n]) - mean;
        re += value * std::cos(phase);
        im -= value * std::sin(phase);
    }
    return float(2.0 * std::sqrt(re * re + im * im) / double(signal.size()));
}

struct VibrationResult
{
    float mahony_rad{0.0f};
    float eskf_rad{0.0f};
    float vqf_rad{0.0f};
};

// 两路摩擦轮振动:各自 0.15 g,方向不同且都带竖直分量。
// 频率 100.7 / 101.0 Hz,差频 0.3 Hz。无真实转动,真值姿态恒为单位四元数。
VibrationResult run_dual_tone()
{
    constexpr float FS = 800.0f;
    constexpr float DT = 1.0f / FS;
    constexpr float F1 = 100.7f;
    constexpr float F2 = 101.0f;
    constexpr float G = 9.80665f;
    constexpr float AMP = 1.5f;    // m/s²
    constexpr float SKIP_S = 10.0f;
    constexpr float TOTAL_S = 70.0f;

    const Vec3 axis1 = Vec3{1.0f, 0.0f, 0.3f}.normalized();
    const Vec3 axis2 = Vec3{0.0f, 1.0f, 0.3f}.normalized();

    Mahony mahony{};
    AttitudeESKF eskf{AttitudeESKFParams{}, Quaternion{}};
    VQF vqf{DT};

    const int total = int(TOTAL_S * FS);
    const int skip = int(SKIP_S * FS);
    const int kept = total - skip;

    std::vector<float> mahony_pitch;
    std::vector<float> eskf_pitch;
    std::vector<float> vqf_pitch;
    mahony_pitch.reserve(std::size_t(kept));
    eskf_pitch.reserve(std::size_t(kept));
    vqf_pitch.reserve(std::size_t(kept));

    for (int i = 0; i < total; ++i)
    {
        const float t = float(i) * DT;
        const float s1 = std::sin(2.0f * float(PI_D) * F1 * t);
        const float s2 = std::sin(2.0f * float(PI_D) * F2 * t);
        const Vec3 accel = Vec3{0.0f, 0.0f, G} + axis1 * (AMP * s1) + axis2 * (AMP * s2);
        const Vec3 gyro{};

        mahony.update(gyro, accel, DT);
        eskf.predict(gyro, DT);
        eskf.correct_accel(accel);
        vqf.update_gyro(gyro);
        vqf.update_accel(accel);

        if (i < skip)
        {
            continue;
        }
        mahony_pitch.push_back(quat_to_euler(mahony.q_).pitch_rad);
        eskf_pitch.push_back(quat_to_euler(eskf.q_).pitch_rad);
        vqf_pitch.push_back(quat_to_euler(vqf.quat_6d()).pitch_rad);
    }

    constexpr float DIFF_HZ = F2 - F1;
    VibrationResult result;
    result.mahony_rad = tone_amplitude(mahony_pitch, FS, DIFF_HZ);
    result.eskf_rad = tone_amplitude(eskf_pitch, FS, DIFF_HZ);
    result.vqf_rad = tone_amplitude(vqf_pitch, FS, DIFF_HZ);
    return result;
}
}    // namespace

// ---------- 单步行为 ----------

void test_step()
{
    TEST_SECTION("attitude/step");

    module::Attitude attitude;
    CHECK(!attitude.state().is_valid);

    // 陀螺绕 z 轴 1 rad/s 积分 1 s,偏航应接近 1 rad
    core::TimePoint now{};
    bool all_ok = true;
    for (int i = 0; i < 1000; ++i)
    {
        now += std::chrono::microseconds(1000);
        all_ok = attitude.update(make_sample(now, 1.0f)).is_ok() && all_ok;
    }
    CHECK(all_ok);

    CHECK(attitude.state().is_valid);
    CHECK(near(attitude.state().euler.yaw_rad, 1.0f, 1e-3f));
    CHECK(near(attitude.state().euler.roll_rad, 0.0f, 1e-3f));
    CHECK(near(attitude.state().euler.pitch_rad, 0.0f, 1e-3f));

    // 超时窗口内没有新样本:仍然有效
    attitude.expire(now + std::chrono::milliseconds{10});
    CHECK(attitude.state().is_valid);

    // 超过 online_timeout:保持姿态,但有效性关闭
    attitude.expire(now + std::chrono::milliseconds{100});
    CHECK(!attitude.state().is_valid);
    CHECK(near(attitude.state().euler.yaw_rad, 1.0f, 1e-3f));

    // 样本有效但这一拍没有新陀螺:不推进滤波器,报 NotReady 而不是来源出错
    device::MotionSample no_gyro = make_sample(now, 1.0f);
    no_gyro.fresh = device::MotionChannels::Accel;
    CHECK_EQ(attitude.update(no_gyro).code, core::StatusCode::NotReady);
    CHECK(near(attitude.state().euler.yaw_rad, 1.0f, 1e-3f));

    // 无效样本不推进滤波器
    device::MotionSample invalid{};
    CHECK_EQ(attitude.update(invalid).code, core::StatusCode::InvalidArgument);

    // 复位:姿态与有效性一起清掉
    attitude.reset();
    CHECK(!attitude.state().is_valid);
    CHECK(near(attitude.state().quaternion.w, 1.0f));
}

// ---------- 磁力计:9D 语义与航向修正 ----------

void test_attitude_magnetometer()
{
    TEST_SECTION("attitude/magnetometer");
    using device::MotionChannels;

    // 配了 mag_rate_hz,但没真的收到磁力计:输出必须诚实说「这是 6D」
    {
        module::AttitudeParams params;
        params.mag_rate_hz = 100.0f;
        module::Attitude attitude{params};
        core::TimePoint now{};
        for (int i = 0; i < 100; ++i)
        {
            now += std::chrono::microseconds{1000};
            CHECK(attitude.update(make_sample(now, 0.0f)).is_ok());
        }
        CHECK(!attitude.state().is_9d);
    }

    // mag_rate_hz = 0 时,即使样本里有 mag 通道也不参与修正
    {
        module::Attitude attitude;    // mag_rate_hz 默认 0
        core::TimePoint now{};
        for (int i = 0; i < 100; ++i)
        {
            now += std::chrono::microseconds{1000};
            device::MotionSample sample = make_sample(now, 0.0f);
            sample.mag[0] = core::uT{20.0f};
            sample.fresh = sample.fresh | MotionChannels::Mag;
            CHECK(attitude.update(sample).is_ok());
        }
        CHECK(!attitude.state().is_9d);
    }

    // 本拍没有新陀螺:不推进,返回 NotReady(避免用旧数据重复积分)
    {
        module::Attitude attitude;
        const core::TimePoint now{core::ms{100}};
        device::MotionSample sample = make_sample(now, 0.0f);
        sample.fresh = MotionChannels::Accel;
        CHECK_EQ(attitude.update(sample).code, core::StatusCode::NotReady);
    }

    // 航向修正:持续陀螺偏置下,磁力计应当压住偏航漂移。
    // 只比较「漂移量」,不断言绝对航向——VQF 的 9D 是把磁航向锚在
    // 首次收到磁场时的那个朝向上,不是锚到绝对北,所以绝对角是后端约定的事。
    struct Drift
    {
        float first;
        float last;
    };
    auto run = [](bool with_mag)
    {
        module::AttitudeParams params;
        params.vqf.tauMag = 0.5f;    // 默认 9 s 太慢,测试里压短
        params.mag_rate_hz = with_mag ? 100.0f : 0.0f;
        module::Attitude attitude{params};

        core::TimePoint now{};
        // 阶段 1:1 s 建立基线。陀螺有 0.2 rad/s 的恒定偏置(滤波器不知道)。
        for (int i = 0; i < 1000; ++i)
        {
            now += std::chrono::microseconds{1000};
            device::MotionSample sample = make_sample(now, 0.2f);
            if (with_mag)
            {
                sample.mag[0] = core::uT{20.0f};
                sample.fresh = sample.fresh | MotionChannels::Mag;
            }
            CHECK(attitude.update(sample).is_ok());
        }
        const float first = attitude.state().euler.yaw_rad;

        // 阶段 2:同样的偏置再跑 5 s
        for (int i = 0; i < 5000; ++i)
        {
            now += std::chrono::microseconds{1000};
            device::MotionSample sample = make_sample(now, 0.2f);
            if (with_mag)
            {
                sample.mag[0] = core::uT{20.0f};
                sample.fresh = sample.fresh | MotionChannels::Mag;
            }
            CHECK(attitude.update(sample).is_ok());
        }
        return Drift{first, attitude.state().euler.yaw_rad};
    };

    const Drift plain = run(false);
    const Drift with_mag = run(true);
    const float drift_6d = std::fabs(plain.last - plain.first);
    const float drift_9d = std::fabs(with_mag.last - with_mag.first);
    std::printf("  yaw drift over 5 s @0.2 rad/s bias: 6D %.4f rad, 9D %.4f rad\n",
                static_cast<double>(drift_6d), static_cast<double>(drift_9d));

    // 6D 没有航向观测,偏置原样积分:0.2 rad/s × 5 s = 1.0 rad
    CHECK(near(drift_6d, 1.0f, 0.1f));
    // 9D 被磁力计压住,漂移应显著更小
    CHECK(drift_9d < drift_6d * 0.5f);
}

// ---------- 倾角收敛 ----------

// 静止倾斜 20°,横滚应为 0。验证 VQF 后端的倾角确实在跟重力,不是恒等输出。
void test_tilt()
{
    TEST_SECTION("attitude/tilt");

    module::Attitude attitude;

    constexpr float G = 9.80665f;
    constexpr float PITCH = 20.0f * float(PI_D) / 180.0f;
    constexpr int STEPS = 40000;    // 40 s,tauAcc = 3 s 足够收敛

    core::TimePoint now{};
    for (int i = 0; i < STEPS; ++i)
    {
        now += std::chrono::microseconds(1000);
        device::MotionSample sample = make_sample(now);
        sample.accel[0] = core::Mps2{-G * std::sin(PITCH)};
        sample.accel[2] = core::Mps2{G * std::cos(PITCH)};
        CHECK(attitude.update(sample).is_ok());
    }

    CHECK(attitude.state().is_valid);
    CHECK(near(attitude.state().euler.pitch_rad, PITCH, 0.01f));
    CHECK(near(attitude.state().euler.roll_rad, 0.0f, 0.01f));
}

// ---------- 振动假姿态 ----------

void test_vibration()
{
    TEST_SECTION("attitude/vibration");

    const VibrationResult result = run_dual_tone();
    constexpr float RAD2DEG = float(180.0 / PI_D);

    std::printf("  0.3 Hz pitch: mahony %.6f deg, eskf %.6f deg, vqf %.6f deg\n",
                double(result.mahony_rad * RAD2DEG), double(result.eskf_rad * RAD2DEG),
                double(result.vqf_rad * RAD2DEG));

    // 真值是无转动,任何非零俯仰都是假姿态
    CHECK(result.mahony_rad > 0.0f);
    CHECK(result.vqf_rad < result.mahony_rad);
    CHECK(result.vqf_rad < result.eskf_rad);
    // VQF 先在惯性系低通再归一化,差频应被压到 Mahony 的一个量级以下
    CHECK(result.vqf_rad < 0.1f * result.mahony_rad);
}

// ---------- 执行器 ----------

// version 默认 0,即装配层没填版本,Actuator 不做重复帧检查。
device::MotorFeedback make_feedback(float position_rad, float velocity_radps,
                                    core::TimePoint now, std::uint32_t version = 0U)
{
    device::MotorFeedback feedback;
    feedback.position = core::Rad{position_rad};
    feedback.velocity = core::Radps{velocity_radps};
    feedback.timestamp = now;
    feedback.version = version;
    feedback.is_valid = true;
    return feedback;
}

// 速度环:惯性 1 kg·m²,5 s 内应稳定到目标且不超过力矩上限。
void test_actuator_velocity()
{
    TEST_SECTION("actuator/velocity");

    module::ActuatorParams params;
    params.mode = module::ActuatorMode::Velocity;
    params.velocity_gains = {4.0f, 10.0f, 0.0f};
    params.torque_limit = core::Nm{5.0f};
    params.velocity_limit = core::Radps{50.0f};

    module::Actuator actuator{params};
    module::ActuatorTarget target{};
    target.velocity = core::Radps{10.0f};

    constexpr float DT = 0.001f;
    constexpr core::Duration STEP = core::ms{1};
    float velocity = 0.0f;
    float max_torque = 0.0f;
    bool all_ok = true;
    core::TimePoint now{};

    for (int i = 0; i < 5000; ++i)
    {
        now += std::chrono::microseconds(1000);
        all_ok = actuator.update(target, make_feedback(0.0f, velocity, now), now, STEP).is_ok() &&
                 all_ok;
        const float torque = actuator.command().torque.nm;
        max_torque = std::fmax(max_torque, std::fabs(torque));
        velocity += torque * DT;
    }

    CHECK(all_ok);
    CHECK(actuator.command().is_active);
    CHECK(near(velocity, 10.0f, 0.1f));
    CHECK(max_torque <= 5.0f + 1e-5f);
}

// 位置环:目标 8 rad,跨多圈,应稳定到 ±0.05 rad。
void test_actuator_position()
{
    TEST_SECTION("actuator/position");

    module::ActuatorParams params;
    params.mode = module::ActuatorMode::Position;
    params.position_gains = {1.0f, 0.0f, 0.0f};
    params.velocity_gains = {8.0f, 20.0f, 0.0f};
    params.torque_limit = core::Nm{10.0f};
    params.velocity_limit = core::Radps{10.0f};

    module::Actuator actuator{params};
    module::ActuatorTarget target{};
    target.position = core::Rad{8.0f};

    constexpr float DT = 0.001f;
    constexpr core::Duration STEP = core::ms{1};
    float position = 0.0f;
    float velocity = 0.0f;
    core::TimePoint now{};

    for (int i = 0; i < 10000; ++i)
    {
        now += std::chrono::microseconds(1000);
        const float single_turn = algorithm::wrap_pi(position);
        CHECK(actuator.update(target, make_feedback(single_turn, velocity, now), now, STEP).is_ok());
        velocity += actuator.command().torque.nm * DT;
        position += velocity * DT;
    }

    CHECK(actuator.command().is_active);
    CHECK(near(actuator.position_multi_turn().rad, 8.0f, 0.1f));
    CHECK(near(position, 8.0f, 0.1f));
}

// Torque 与 MIT:只校验 output 语义,不闭环。这两个模式原先零覆盖,
// 而 MIT 是唯一把五个字段全部填满的路径,也是 set_mit 的入参来源。
void test_actuator_torque_and_mit()
{
    TEST_SECTION("actuator/torque+mit");

    const core::TimePoint now{std::chrono::milliseconds{100}};

    // Torque:只填 torque,超出上限被夹住
    {
        module::ActuatorParams params;
        params.mode = module::ActuatorMode::Torque;
        params.torque_limit = core::Nm{5.0f};
        module::Actuator actuator{params};

        module::ActuatorTarget target;
        target.torque = core::Nm{3.0f};
        CHECK(actuator.update(target, make_feedback(0.0f, 0.0f, now), now, core::ms{1}).is_ok());
        CHECK(actuator.command().is_active);
        CHECK(near(actuator.command().torque.nm, 3.0f));
        // 其余字段不参与该模式,保持默认
        CHECK(near(actuator.command().position.rad, 0.0f));
        CHECK(near(actuator.command().velocity.radps, 0.0f));

        // 超限:力矩被夹到上限,位置/速度仍不填
        target.torque = core::Nm{-40.0f};
        CHECK(actuator.update(target, make_feedback(0.0f, 0.0f, now), now, core::ms{1}).is_ok());
        CHECK(near(actuator.command().torque.nm, -5.0f));
    }

    // MIT:五个字段全部透传,torque 同样受 torque_limit 夹持
    {
        module::ActuatorParams params;
        params.mode = module::ActuatorMode::MIT;
        params.torque_limit = core::Nm{5.0f};
        module::Actuator actuator{params};

        module::ActuatorTarget target;
        target.position = core::Rad{0.4f};
        target.velocity = core::Radps{1.5f};
        target.torque = core::Nm{-40.0f};    // 超限,应被夹到 -5
        target.kp = 30.0f;
        target.kd = 1.0f;
        CHECK(actuator.update(target, make_feedback(0.0f, 0.0f, now), now, core::ms{1}).is_ok());

        const auto &cmd = actuator.command();
        CHECK(cmd.is_active);
        CHECK(near(cmd.position.rad, 0.4f));
        CHECK(near(cmd.velocity.radps, 1.5f));
        CHECK(near(cmd.torque.nm, -5.0f));
        CHECK(near(cmd.kp, 30.0f));
        CHECK(near(cmd.kd, 1.0f));
    }
}

// 单圈展开与失效路径。
void test_actuator_guards()
{
    TEST_SECTION("actuator/guards");

    module::ActuatorParams params;
    params.mode = module::ActuatorMode::Coast;
    module::Actuator actuator{params};
    module::ActuatorTarget target{};

    core::TimePoint now{std::chrono::milliseconds{100}};

    // 6.0 → 6.28 → 0.2,最后一步跨零点,多圈应继续增加
    CHECK(actuator.update(target, make_feedback(6.0f, 0.0f, now), now, core::ms{1}).is_ok());
    CHECK(near(actuator.position_multi_turn().rad, 6.0f));
    CHECK(!actuator.command().is_active);

    now += std::chrono::milliseconds{1};
    CHECK(actuator.update(target, make_feedback(6.28f, 0.0f, now), now, core::ms{1}).is_ok());
    now += std::chrono::milliseconds{1};
    CHECK(actuator.update(target, make_feedback(0.2f, 0.0f, now), now, core::ms{1}).is_ok());
    CHECK(near(actuator.position_multi_turn().rad, 6.4832f, 1e-3f));

    // 反馈超时:不输出
    const core::TimePoint stale_now = now + std::chrono::milliseconds{200};
    CHECK_EQ(actuator.update(target, make_feedback(0.2f, 0.0f, now), stale_now, core::ms{1}).code,
             core::StatusCode::Timeout);
    CHECK(!actuator.command().is_active);

    // 无效反馈、非法 dt 同样不输出
    device::MotorFeedback invalid{};
    CHECK_EQ(actuator.update(target, invalid, now, core::ms{1}).code,
             core::StatusCode::NotReady);
    CHECK_EQ(actuator.update(target, make_feedback(0.2f, 0.0f, now), now, core::Duration::zero()).code,
             core::StatusCode::InvalidArgument);

    // 复位后多圈位置重新从上电位置开始
    actuator.reset();
    CHECK(near(actuator.position_multi_turn().rad, 0.0f));
}

// 重复帧:控制周期短于反馈周期时同一帧会连续喂进来两次,
// 再算一遍等于让积分项按同一段 dt 累加两次。
void test_actuator_repeat_frame()
{
    TEST_SECTION("actuator/repeat-frame");

    // kp = 0、ki = 1:输出就是积分值本身,每接受一拍加 1 x 10 x 0.001 = 0.01
    module::ActuatorParams params;
    params.mode = module::ActuatorMode::Velocity;
    params.velocity_gains = {0.0f, 1.0f, 0.0f};
    params.torque_limit = core::Nm{100.0f};
    module::Actuator actuator{params};
    module::ActuatorTarget target{};
    target.velocity = core::Radps{10.0f};

    const core::TimePoint now{std::chrono::milliseconds{100}};

    CHECK(actuator.update(target, make_feedback(0.0f, 0.0f, now, 7U), now, core::ms{1}).is_ok());
    CHECK(near(actuator.command().torque.nm, 0.01f));

    // 同一版本再来一次:拒掉,命令保持上一拍的值
    CHECK_EQ(actuator.update(target, make_feedback(0.0f, 0.0f, now, 7U), now, core::ms{1}).code,
             core::StatusCode::NotReady);
    CHECK(actuator.command().is_active);
    CHECK(near(actuator.command().torque.nm, 0.01f));

    // 版本推进:正常算,积分只累加了两次
    CHECK(actuator.update(target, make_feedback(0.0f, 0.0f, now, 8U), now, core::ms{1}).is_ok());
    CHECK(near(actuator.command().torque.nm, 0.02f));

    // 超时的这一拍不消耗这一帧,同时会重置 PID 积分防止恢复猛冲:
    // 同一版本在有效期内按新帧处理,积分从 0 重新累加为 0.01
    const core::TimePoint late = now + std::chrono::milliseconds{200};
    CHECK_EQ(actuator.update(target, make_feedback(0.0f, 0.0f, now, 9U), late, core::ms{1}).code,
             core::StatusCode::Timeout);
    CHECK(actuator.update(target, make_feedback(0.0f, 0.0f, now, 9U), now, core::ms{1}).is_ok());
    CHECK(near(actuator.command().torque.nm, 0.01f));

    // version 为 0 表示装配层没填版本,不做重复帧检查
    CHECK(actuator.update(target, make_feedback(0.0f, 0.0f, now), now, core::ms{1}).is_ok());
    CHECK(actuator.update(target, make_feedback(0.0f, 0.0f, now), now, core::ms{1}).is_ok());
    CHECK(near(actuator.command().torque.nm, 0.03f));

    // reset 后版本记录一并清空,同一版本可以重新用
    actuator.reset();
    CHECK(actuator.update(target, make_feedback(0.0f, 0.0f, now, 9U), now, core::ms{1}).is_ok());
    CHECK(near(actuator.command().torque.nm, 0.01f));
}

void test_actuator_reduction_and_mit_nan()
{
    TEST_SECTION("actuator/reduction+mit_nan");

    const core::TimePoint now{std::chrono::milliseconds{100}};

    // 位置减速比换算: 转子侧单圈角按 reduction_ratio 折算到输出轴(如 DJI 电机速度/力矩已是输出轴,位置为转子单圈角)
    {
        module::ActuatorParams params;
        params.mode = module::ActuatorMode::Position;
        params.position_gains = {1.0f, 0.0f, 0.0f};
        params.velocity_gains = {2.0f, 0.0f, 0.0f};
        params.torque_limit = core::Nm{10.0f};
        params.velocity_limit = core::Radps{20.0f};
        params.reduction_ratio = 19.0f;
        module::Actuator actuator{params};

        module::ActuatorTarget target{};
        target.position = core::Rad{1.0f};
        CHECK(actuator.update(target, make_feedback(1.9f, 0.0f, now), now, core::ms{1}).is_ok());
        CHECK(near(actuator.position_multi_turn().rad, 0.1f, 1e-4f));
        // 转子再前进 1.9 rad => 输出轴累加 0.1 rad => 0.2 rad
        CHECK(actuator.update(target, make_feedback(3.8f, 0.0f, now + core::ms{1}),
                              now + core::ms{1}, core::ms{1})
                  .is_ok());
        CHECK(near(actuator.position_multi_turn().rad, 0.2f, 1e-4f));
    }

    // MIT 模式下任意字段为 NaN 均必须拒绝
    {
        module::ActuatorParams params;
        params.mode = module::ActuatorMode::MIT;
        params.torque_limit = core::Nm{10.0f};
        params.velocity_limit = core::Radps{20.0f};
        module::Actuator actuator{params};

        const float nan = std::numeric_limits<float>::quiet_NaN();
        module::ActuatorTarget t_pos{};
        t_pos.position = core::Rad{nan};
        CHECK_EQ(actuator.update(t_pos, make_feedback(0.0f, 0.0f, now), now, core::ms{1}).code,
                 core::StatusCode::OutOfRange);

        module::ActuatorTarget t_kp{};
        t_kp.kp = nan;
        CHECK_EQ(actuator.update(t_kp, make_feedback(0.0f, 0.0f, now), now, core::ms{1}).code,
                 core::StatusCode::OutOfRange);

        module::ActuatorTarget t_kd{};
        t_kd.kd = nan;
        CHECK_EQ(actuator.update(t_kd, make_feedback(0.0f, 0.0f, now), now, core::ms{1}).code,
                 core::StatusCode::OutOfRange);
    }

    // Continuous 位置反馈(如达妙 ±12.5 rad):不做 wrap_pi 展开,直接保留连续角
    {
        module::ActuatorParams params;
        params.mode = module::ActuatorMode::Position;
        params.position_gains = {1.0f, 0.0f, 0.0f};
        params.velocity_gains = {1.0f, 0.0f, 0.0f};
        params.position_kind = module::PositionFeedbackKind::Continuous;
        module::Actuator actuator{params};
        module::ActuatorTarget target{};
        target.position = core::Rad{10.0f};
        CHECK(actuator.update(target, make_feedback(0.0f, 0.0f, now, 1U), now, core::ms{1}).is_ok());
        CHECK(actuator.update(target, make_feedback(10.0f, 0.0f, now + core::ms{1}, 2U),
                              now + core::ms{1}, core::ms{1})
                  .is_ok());
        CHECK(near(actuator.position_multi_turn().rad, 10.0f, 1e-4f));
    }

    // Torque/MIT 模式:即使 feedback.version 未变化,紧急 0 Nm 停机指令也不得被拒
    {
        module::ActuatorParams params;
        params.mode = module::ActuatorMode::Torque;
        params.torque_limit = core::Nm{10.0f};
        module::Actuator actuator{params};
        module::ActuatorTarget target{};
        target.torque = core::Nm{5.0f};
        CHECK(actuator.update(target, make_feedback(0.0f, 0.0f, now, 1U), now, core::ms{1}).is_ok());
        CHECK(near(actuator.command().torque.nm, 5.0f));
        target.torque = core::Nm{0.0f};
        CHECK(actuator.update(target, make_feedback(0.0f, 0.0f, now, 1U), now, core::ms{1}).is_ok());
        CHECK(near(actuator.command().torque.nm, 0.0f));
    }

    // 超时后恢复上线:PID 积分应已在超时时清零,不会残留旧积分猛冲
    {
        module::ActuatorParams params;
        params.mode = module::ActuatorMode::Velocity;
        params.velocity_gains = {0.0f, 100.0f, 0.0f};
        params.torque_limit = core::Nm{10.0f};
        params.online_timeout = core::ms{10};
        module::Actuator actuator{params};
        module::ActuatorTarget target{};
        target.velocity = core::Radps{10.0f};
        CHECK(actuator.update(target, make_feedback(0.0f, 0.0f, now, 1U), now, core::ms{5}).is_ok());
        CHECK(near(actuator.command().torque.nm, 5.0f, 1e-4f));
        // 超时清零 PID
        CHECK_EQ(actuator.update(target, make_feedback(0.0f, 0.0f, now, 2U),
                                 now + core::ms{50}, core::ms{5})
                     .code,
                 core::StatusCode::Timeout);
        // 恢复上线后若目标与反馈一致,输出应为 0(而非残留的 5 N·m)
        target.velocity = core::Radps{0.0f};
        CHECK(actuator.update(target, make_feedback(0.0f, 0.0f, now + core::ms{60}, 3U),
                              now + core::ms{60}, core::ms{5})
                  .is_ok());
        CHECK(near(actuator.command().torque.nm, 0.0f, 1e-5f));
    }
}

int main()
{
    test_step();
    test_attitude_magnetometer();
    test_tilt();
    test_vibration();
    test_actuator_velocity();
    test_actuator_position();
    test_actuator_torque_and_mit();
    test_actuator_guards();
    test_actuator_repeat_frame();
    test_actuator_reduction_and_mit_nan();
    return thmtest::summary();
}
