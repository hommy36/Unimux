// AHRS 能力包装层与四个后端(VQF / QuaternionEKF / 6D ESKF / Mahony)的主机端测试(通过时打印 "AHRS tests passed")
#include "AHRS.h"

#include <cmath>
#include <cstdint>
#include <cstdio>

namespace
{
int failure_count = 0;

bool near(float lhs, float rhs, float tolerance)
{
    return std::fabs(lhs - rhs) <= tolerance;
}

void expect(bool condition, const char *message)
{
    if (!condition)
    {
        std::printf("FAIL: %s\n", message);
        failure_count++;
    }
}

// 200 Hz,与 VQF_Test.cpp 取同一组参数,便于对照
constexpr float SAMPLE_TS_S = 0.005f;
constexpr float GRAVITY_MPS2 = 9.80665f;
constexpr uint32_t WARMUP_STEPS = 200U;     // warmup_s = 1.0 s

AHRS_VQF_Config_S make_config()
{
    AHRS_VQF_Config_S cfg = {};
    cfg.initial_yaw = 0.0f;
    cfg.local_gravity_mps2 = GRAVITY_MPS2;
    cfg.sample_period_s = SAMPLE_TS_S;
    cfg.motion_bias_est_enabled = true;
    cfg.rest_bias_est_enabled = true;
    cfg.tau_acc = 3.0f;
    cfg.bias_clip = 2.0f;
    cfg.rest_min_t = 1.5f;
    cfg.rest_filter_tau = 0.5f;
    cfg.rest_th_gyr = 2.0f;
    cfg.rest_th_acc = 0.5f;
    cfg.gate_enabled = true;
    cfg.gate_limit_angle_rad = 12.0f * 0.017453292519943295f;
    cfg.gate_trust_streak_s = 0.3f;
    return cfg;
}

// QuaternionEKF 后端:量测噪声用配置常量的默认档
AHRS_QuaternionEKF_Config_S make_qekf_config()
{
    AHRS_QuaternionEKF_Config_S cfg = AHRS_QUATERNION_EKF_CFG;
    return cfg;
}

// 6D ESKF 后端:单位轴映射、零偏全 0,噪声参数与探针里那套对齐
AHRS_6D_ESKF_Config_S make_6d_eskf_config()
{
    AHRS_6D_ESKF_Config_S cfg = {};
    cfg.initial_yaw = 0.0f;
    cfg.axis_map[0] = 1;
    cfg.axis_map[1] = 2;
    cfg.axis_map[2] = 3;
    cfg.local_gravity_mps2 = GRAVITY_MPS2;
    cfg.sample_period_s = SAMPLE_TS_S;
    cfg.gyro_noise_density = 0.0005f;
    cfg.gyro_bias_random_walk = 8.0e-6f;
    cfg.accel_direction_noise_std_rad = 1.0f * 0.01745329252f;
    cfg.tilt_std_rad = 2.0f * 0.01745329252f;
    cfg.yaw_std_rad = 1.0f * 0.01745329252f;
    cfg.gyro_bias_std_rads = 0.001f;
    cfg.gate_enabled = true;
    cfg.gate_limit_angle_rad = 12.0f * 0.017453292519943295f;
    cfg.gate_trust_streak_s = 0.3f;
    cfg.max_dt = 0.02f;
    return cfg;
}

// Mahony 后端:增益取默认档,轴映射单位、零偏全 0,重力对齐测试输入
AHRS_Mahony_Config_S make_mahony_config()
{
    AHRS_Mahony_Config_S cfg = AHRS_MAHONY_CFG;
    cfg.initial_yaw = 0.0f;
    cfg.axis_map[0] = 1;
    cfg.axis_map[1] = 2;
    cfg.axis_map[2] = 3;
    cfg.local_gravity_mps2 = GRAVITY_MPS2;
    cfg.kp = 0.5f;
    cfg.ki = 0.05f;
    cfg.gate_enabled = true;
    cfg.gate_limit_angle_rad = 12.0f * 0.017453292519943295f;
    cfg.gate_trust_streak_s = 0.3f;
    cfg.max_dt = 0.02f;
    return cfg;
}

// 静止:姿态不漂、模长守恒、稳定期到点后 is_ready 置位
void test_rest_and_ready()
{
    AHRS_VQF ahrs(make_config());
    expect(ahrs.init(), "静止:init 成功");
    expect(!ahrs.is_ready(), "静止:稳定期未满时 is_ready 为假");

    const float gyro[3] = {0.0f, 0.0f, 0.0f};
    const float accel[3] = {0.0f, 0.0f, GRAVITY_MPS2};

    bool all_ok = true;
    for (uint32_t i = 0; i < WARMUP_STEPS; i++)
        all_ok = ahrs.update(gyro, accel, SAMPLE_TS_S) && all_ok;
    expect(all_ok, "静止:200 帧 update 全部成功");
    expect(ahrs.is_ready(), "静止:稳定期满后 is_ready 置位");
    expect(ahrs.get_status() == AHRS_Status::Ok, "静止:状态为 Ok");

    float quat[4] = {};
    ahrs.get_quaternion(quat);
    const float norm = std::sqrt(quat[0] * quat[0] + quat[1] * quat[1] +
                                 quat[2] * quat[2] + quat[3] * quat[3]);
    expect(std::fabs(quat[0]) > 0.999f, "静止:四元数接近单位");
    expect(near(norm, 1.0f, 1.0e-3f), "静止:四元数模长守恒");
    expect(near(ahrs.get_yaw(), 0.0f, 1.0e-3f), "静止:yaw 为 0");
}

// 定速旋转:绕 z 1 rad/s 转 1.5 s,yaw 与解析解一致
void test_constant_yaw_rate()
{
    AHRS_VQF ahrs(make_config());
    ahrs.init();

    const float accel[3] = {0.0f, 0.0f, GRAVITY_MPS2};
    float gyro[3] = {0.0f, 0.0f, 0.0f};
    for (uint32_t i = 0; i < WARMUP_STEPS; i++)
        ahrs.update(gyro, accel, SAMPLE_TS_S);

    gyro[2] = 1.0f;
    const uint32_t steps = 300U;                             // 1.5 s → 1.5 rad
    for (uint32_t i = 0; i < steps; i++)
        ahrs.update(gyro, accel, SAMPLE_TS_S);

    expect(near(ahrs.get_yaw(), 1.0f * SAMPLE_TS_S * static_cast<float>(steps), 0.02f),
           "定速旋转:yaw 积分与解析解一致");
}

// 倾斜:体系重力方向给出的横滚角被解出来
void test_tilt_roll()
{
    const float roll = 0.3f;
    AHRS_VQF ahrs(make_config());
    ahrs.init();

    const float gyro[3] = {0.0f, 0.0f, 0.0f};
    const float accel[3] = {0.0f, GRAVITY_MPS2 * std::sin(roll), GRAVITY_MPS2 * std::cos(roll)};
    for (uint32_t i = 0; i < 2000U; i++)                     // 10 s 让倾角修正收敛
        ahrs.update(gyro, accel, SAMPLE_TS_S);

    expect(near(ahrs.get_roll(), roll, 0.02f), "倾斜:roll 收敛到体系重力给出的角度");
    expect(near(ahrs.get_pitch(), 0.0f, 0.02f), "倾斜:pitch 保持 0");
}

// 门控:超过门限的横向加速度被拒,姿态不被拉偏
void test_gate_rejects_linear_accel()
{
    AHRS_VQF ahrs(make_config());
    ahrs.init();

    const float gyro[3] = {0.0f, 0.0f, 0.0f};
    const float rest_accel[3] = {0.0f, 0.0f, GRAVITY_MPS2};
    for (uint32_t i = 0; i < WARMUP_STEPS; i++)
        ahrs.update(gyro, rest_accel, SAMPLE_TS_S);

    // 3 m/s² 横向 ≈ 等效 17°,超过 12° 门限
    const float pushed_accel[3] = {3.0f, 0.0f, GRAVITY_MPS2};
    for (uint32_t i = 0; i < 1000U; i++)                     // 5 s
        ahrs.update(gyro, pushed_accel, SAMPLE_TS_S);

    // 若这 5 s 的加速度被采信,姿态会朝 atan(3/g) ≈ 0.297 rad 走(roll/pitch 哪个动取决于轴约定)
    expect(std::fabs(ahrs.get_roll()) < 0.05f && std::fabs(ahrs.get_pitch()) < 0.05f,
           "门控:横向加速度被拒,roll/pitch 都不被拉偏");
    expect(ahrs.get_gate_reject_ratio() > 0.5f, "门控:累计拒绝比例超过一半");
}

// set_yaw:偏航偏置生效、不影响 roll/pitch、后续保持
void test_set_yaw()
{
    AHRS_VQF ahrs(make_config());
    ahrs.init();

    const float gyro[3] = {0.0f, 0.0f, 0.0f};
    const float accel[3] = {0.0f, 0.0f, GRAVITY_MPS2};
    for (uint32_t i = 0; i < WARMUP_STEPS; i++)
        ahrs.update(gyro, accel, SAMPLE_TS_S);

    ahrs.set_yaw(0.7f);
    expect(near(ahrs.get_yaw(), 0.7f, 1.0e-3f), "set_yaw:偏航偏置立即生效");
    expect(near(ahrs.get_roll(), 0.0f, 1.0e-3f), "set_yaw:不影响 roll");
    expect(near(ahrs.get_pitch(), 0.0f, 1.0e-3f), "set_yaw:不影响 pitch");

    for (uint32_t i = 0; i < WARMUP_STEPS; i++)
        ahrs.update(gyro, accel, SAMPLE_TS_S);
    expect(near(ahrs.get_yaw(), 0.7f, 1.0e-3f), "set_yaw:后续保持偏置");
}

// 非法输入:空指针 / NaN / Inf / dt 越界都要被拒,状态码要能区分
void test_invalid_input()
{
    AHRS_VQF ahrs(make_config());

    const float gyro[3] = {0.0f, 0.0f, 0.0f};
    const float accel[3] = {0.0f, 0.0f, GRAVITY_MPS2};

    expect(!ahrs.update(gyro, accel, SAMPLE_TS_S), "非法输入:init 之前 update 被拒");
    expect(ahrs.init(), "非法输入:init 成功");

    expect(!ahrs.update(nullptr, accel, SAMPLE_TS_S), "非法输入:gyro 为空被拒");
    expect(ahrs.get_status() == AHRS_Status::ArgumentError, "非法输入:空指针报 ArgumentError");

    const float nan_gyro[3] = {0.0f, NAN, 0.0f};
    expect(!ahrs.update(nan_gyro, accel, SAMPLE_TS_S), "非法输入:gyro 含 NaN 被拒");
    expect(ahrs.get_status() == AHRS_Status::NanInf, "非法输入:NaN 报 NanInf");

    const float inf_accel[3] = {0.0f, 0.0f, INFINITY};
    expect(!ahrs.update(gyro, inf_accel, SAMPLE_TS_S), "非法输入:accel 含 Inf 被拒");
    expect(ahrs.get_status() == AHRS_Status::NanInf, "非法输入:Inf 报 NanInf");

    expect(!ahrs.update(gyro, accel, 0.0f), "非法输入:dt = 0 被拒");
    expect(!ahrs.update(gyro, accel, 0.1f), "非法输入:dt 超过 max_dt 被拒");
    expect(ahrs.get_status() == AHRS_Status::ArgumentError, "非法输入:dt 越界报 ArgumentError");
}

// 非法配置:init 必须拒绝,而不是带病运行。
// 注意:构造期不能把非法参数喂进 VQF —— 它的构造/改参路径带 assert(例如 setTauAcc 要求 tau > 0),
// 提前喂会直接终止进程,本用例就是压这条。
void test_invalid_config()
{
    AHRS_VQF_Config_S cfg = make_config();
    cfg.sample_period_s = 0.0f;
    AHRS_VQF no_period(cfg);
    expect(!no_period.init(), "非法配置:sample_period_s = 0 时 init 被拒");

    cfg = make_config();
    cfg.gate_limit_angle_rad = 0.0f;
    AHRS_VQF no_gate_limit(cfg);
    expect(!no_gate_limit.init(), "非法配置:门控门限为 0 时 init 被拒");

    cfg = make_config();
    cfg.tau_acc = -1.0f;                    // 非法值不能进 VQF 的 assert
    AHRS_VQF bad_tau(cfg);
    expect(!bad_tau.init(), "非法配置:tau_acc 为负时 init 被拒且不终止进程");

    cfg = make_config();
    cfg.motion_bias_est_enabled = true;
    cfg.bias_clip = 0.0f;
    AHRS_VQF bad_clip(cfg);
    expect(!bad_clip.init(), "非法配置:bias_clip 为 0 时 init 被拒");
}

// 静止零偏:恒定 0.01 rad/s 被 VQF 的静止零偏估计吃掉,yaw 不无限漂
void test_rest_bias_estimation()
{
    AHRS_VQF ahrs(make_config());
    ahrs.init();

    const float gyro[3] = {0.0f, 0.0f, 0.01f};
    const float accel[3] = {0.0f, 0.0f, GRAVITY_MPS2};
    for (uint32_t i = 0; i < 20000U; i++)                    // 100 s
        ahrs.update(gyro, accel, SAMPLE_TS_S);

    float bias[3] = {};
    ahrs.get_bias_estimate(bias);
    expect(near(bias[2], 0.01f, 0.002f), "静止零偏:z 轴估计收敛到 0.01 rad/s");
    expect(std::fabs(bias[0]) < 0.002f && std::fabs(bias[1]) < 0.002f, "静止零偏:其它轴保持接近 0");
    expect(std::fabs(ahrs.get_yaw()) < 0.1f, "静止零偏:yaw 漂移被压住(不修会是 1 rad)");
}

// 包装层:按配置类型静态分流;交集方法走 visit,独有诊断走 as<T>()
void test_wrapper_dispatch()
{
    AHRS vqf_ahrs(make_config());
    expect(vqf_ahrs.as<AHRS_VQF>() != nullptr, "包装层:VQF 配置构造出 AHRS_VQF");
    expect(vqf_ahrs.as<AHRS_QuaternionEKF>() == nullptr, "包装层:此时不含 QEKF 实现");

    AHRS_QuaternionEKF_Config_S qekf_cfg = AHRS_QUATERNION_EKF_CFG;
    AHRS qekf_ahrs(qekf_cfg);
    expect(qekf_ahrs.as<AHRS_QuaternionEKF>() != nullptr, "包装层:QEKF 配置构造出 AHRS_QuaternionEKF");
    expect(qekf_ahrs.as<AHRS_VQF>() == nullptr, "包装层:此时不含 VQF 实现");

    // QEKF 那路的基本通路也要能跑(它靠重力对准,若干帧静止后才 ready)
    expect(qekf_ahrs.init(), "包装层:QEKF 路 init 成功");
    const float gyro[3] = {0.0f, 0.0f, 0.0f};
    const float accel[3] = {0.0f, 0.0f, qekf_cfg.gravity};
    for (uint32_t i = 0; i < 200U; i++)
        qekf_ahrs.update(gyro, accel, 0.001f);
    expect(qekf_ahrs.is_ready(), "包装层:QEKF 路重力对准后 is_ready");
    expect(near(qekf_ahrs.get_yaw(), 0.0f, 1.0e-3f), "包装层:QEKF 路 yaw 接近 0");

    // 6D ESKF 那路:构造分流、重力对准、状态
    AHRS_6D_ESKF_Config_S eskf_cfg = make_6d_eskf_config();
    AHRS eskf_ahrs(eskf_cfg);
    expect(eskf_ahrs.as<AHRS_6D_ESKF>() != nullptr, "包装层:6D ESKF 配置构造出 AHRS_6D_ESKF");
    expect(eskf_ahrs.as<AHRS_VQF>() == nullptr && eskf_ahrs.as<AHRS_QuaternionEKF>() == nullptr,
           "包装层:此时不含另外两个实现");
    expect(eskf_ahrs.init(), "包装层:6D ESKF 路 init 成功");

    const float eskf_accel[3] = {0.0f, 0.0f, eskf_cfg.local_gravity_mps2};
    for (uint32_t i = 0U; i < WARMUP_STEPS; i++)
        eskf_ahrs.update(gyro, eskf_accel, SAMPLE_TS_S);
    expect(eskf_ahrs.get_status() == AHRS_Status::Ok, "包装层:6D ESKF 路状态为 Ok");
    expect(eskf_ahrs.is_ready(), "包装层:6D ESKF 路对准后 is_ready");
    expect(near(eskf_ahrs.get_roll(), 0.0f, 0.01f) && near(eskf_ahrs.get_pitch(), 0.0f, 0.01f),
           "包装层:6D ESKF 路水平静置时 roll/pitch 接近 0");

    // Mahony 那路(warmup 按时间累加,给它 2 s 余量)
    AHRS_Mahony_Config_S mahony_cfg = make_mahony_config();
    AHRS mahony_ahrs(mahony_cfg);
    expect(mahony_ahrs.as<AHRS_Mahony>() != nullptr, "包装层:Mahony 配置构造出 AHRS_Mahony");
    expect(mahony_ahrs.as<AHRS_VQF>() == nullptr && mahony_ahrs.as<AHRS_6D_ESKF>() == nullptr &&
           mahony_ahrs.as<AHRS_QuaternionEKF>() == nullptr, "包装层:此时不含另外三个实现");
    expect(mahony_ahrs.init(), "包装层:Mahony 路 init 成功");

    const float mahony_accel[3] = {0.0f, 0.0f, mahony_cfg.local_gravity_mps2};
    for (uint32_t i = 0U; i < (WARMUP_STEPS * 2U); i++)
        mahony_ahrs.update(gyro, mahony_accel, SAMPLE_TS_S);
    expect(mahony_ahrs.get_status() == AHRS_Status::Ok, "包装层:Mahony 路状态为 Ok");
    expect(mahony_ahrs.is_ready(), "包装层:Mahony 路对准后 is_ready");
    expect(near(mahony_ahrs.get_roll(), 0.0f, 0.01f) && near(mahony_ahrs.get_pitch(), 0.0f, 0.01f),
           "包装层:Mahony 路水平静置时 roll/pitch 接近 0");
}

// 门控:3 m/s² 横向(等效 17° > 12°)被拒,Mahony 的姿态不被拉偏
void test_mahony_gate_rejects_linear_accel()
{
    AHRS_Mahony ahrs(make_mahony_config());
    ahrs.init();

    const float gyro[3] = {0.0f, 0.0f, 0.0f};
    const float rest_accel[3] = {0.0f, 0.0f, GRAVITY_MPS2};
    for (uint32_t i = 0; i < WARMUP_STEPS; i++)
        ahrs.update(gyro, rest_accel, SAMPLE_TS_S);

    const float pushed_accel[3] = {3.0f, 0.0f, GRAVITY_MPS2};
    for (uint32_t i = 0; i < 1000U; i++)                     // 5 s
        ahrs.update(gyro, pushed_accel, SAMPLE_TS_S);

    expect(std::fabs(ahrs.get_roll()) < 0.05f && std::fabs(ahrs.get_pitch()) < 0.05f,
           "Mahony 门控:横向加速度被拒,roll/pitch 都不被拉偏");
    expect(ahrs.get_gate_reject_ratio() > 0.5f, "Mahony 门控:累计拒绝比例超过一半");
}

// 门控:3 m/s² 横向(等效 17° > 12°)被拒,roll 不被拉偏。
// QEKF 换门后应与 VQF 那条一致 —— 这条同时压"门控口径已统一"。
void test_qekf_gate_rejects_linear_accel()
{
    AHRS_QuaternionEKF ahrs(make_qekf_config());
    ahrs.init();

    const float gyro[3] = {0.0f, 0.0f, 0.0f};
    const float rest_accel[3] = {0.0f, 0.0f, GRAVITY_MPS2};
    for (uint32_t i = 0; i < WARMUP_STEPS; i++)
        ahrs.update(gyro, rest_accel, SAMPLE_TS_S);

    const float pushed_accel[3] = {3.0f, 0.0f, GRAVITY_MPS2};
    for (uint32_t i = 0; i < 1000U; i++)                     // 5 s
        ahrs.update(gyro, pushed_accel, SAMPLE_TS_S);

    expect(std::fabs(ahrs.get_roll()) < 0.05f && std::fabs(ahrs.get_pitch()) < 0.05f,
           "QEKF 门控:横向加速度被拒,roll/pitch 都不被拉偏");
    expect(ahrs.get_gate_reject_ratio() > 0.5f, "QEKF 门控:累计拒绝比例超过一半");
}

// 门控:同一套判据在 6D ESKF 上也要挡住 3 m/s² 横向
void test_6d_eskf_gate_rejects_linear_accel()
{
    AHRS_6D_ESKF ahrs(make_6d_eskf_config());
    ahrs.init();

    const float gyro[3] = {0.0f, 0.0f, 0.0f};
    const float rest_accel[3] = {0.0f, 0.0f, GRAVITY_MPS2};
    for (uint32_t i = 0; i < WARMUP_STEPS; i++)
        ahrs.update(gyro, rest_accel, SAMPLE_TS_S);

    const float pushed_accel[3] = {3.0f, 0.0f, GRAVITY_MPS2};
    for (uint32_t i = 0; i < 1000U; i++)
        ahrs.update(gyro, pushed_accel, SAMPLE_TS_S);

    expect(std::fabs(ahrs.get_roll()) < 0.05f && std::fabs(ahrs.get_pitch()) < 0.05f,
           "6D ESKF 门控:横向加速度被拒,roll/pitch 都不被拉偏");
    expect(ahrs.get_gate_reject_ratio() > 0.5f, "6D ESKF 门控:累计拒绝比例超过一半");
}

// 门控开关:关掉之后同一份输入不再被拦(拒收 0),roll 被拉向 atan(3/g) ≈ 0.297 rad —— 对照
void test_gate_switch_disables_gating()
{
    AHRS_6D_ESKF_Config_S cfg = make_6d_eskf_config();
    cfg.gate_enabled = false;
    AHRS_6D_ESKF ahrs(cfg);
    ahrs.init();

    const float gyro[3] = {0.0f, 0.0f, 0.0f};
    const float rest_accel[3] = {0.0f, 0.0f, GRAVITY_MPS2};
    for (uint32_t i = 0; i < WARMUP_STEPS; i++)
        ahrs.update(gyro, rest_accel, SAMPLE_TS_S);

    const float pushed_accel[3] = {3.0f, 0.0f, GRAVITY_MPS2};
    for (uint32_t i = 0; i < 4000U; i++)                     // 20 s 让修正收敛过去
        ahrs.update(gyro, pushed_accel, SAMPLE_TS_S);

    expect(ahrs.get_gate_reject_ratio() == 0.0f, "门控开关:关掉后不该有任何拒收");
    // 沿 +X 推 3 m/s² 的等效倾斜体现在 pitch 上(roll/pitch 哪个动取决于轴约定,两个都查)
    expect(std::fabs(ahrs.get_roll()) > 0.1f || std::fabs(ahrs.get_pitch()) > 0.1f,
           "门控开关:关掉后横向加速度把姿态拉偏(对照)");
}
}

int main()
{
    test_rest_and_ready();
    test_constant_yaw_rate();
    test_tilt_roll();
    test_gate_rejects_linear_accel();
    test_set_yaw();
    test_invalid_input();
    test_invalid_config();
    test_rest_bias_estimation();
    test_wrapper_dispatch();
    test_qekf_gate_rejects_linear_accel();
    test_6d_eskf_gate_rejects_linear_accel();
    test_mahony_gate_rejects_linear_accel();
    test_gate_switch_disables_gating();

    if (failure_count == 0)
    {
        std::printf("AHRS tests passed\n");
        return 0;
    }

    std::printf("AHRS tests failed: %d\n", failure_count);
    return 1;
}
